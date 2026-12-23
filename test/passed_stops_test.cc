#include "gtest/gtest.h"

#include <chrono>
#include <filesystem>
#include <optional>
#include <string>
#include <vector>

#include "date/date.h"

#ifdef NO_DATA
#undef NO_DATA
#endif
#include "gtfsrt/gtfs-realtime.pb.h"

#include "utl/init_from.h"
#include "utl/to_vec.h"

#include "nigiri/rt/create_rt_timetable.h"
#include "nigiri/rt/frun.h"
#include "nigiri/rt/gtfsrt_update.h"
#include "nigiri/rt/rt_timetable.h"
#include "nigiri/timetable.h"

#include "motis/config.h"
#include "motis/data.h"
#include "motis/endpoints/gtfsrt.h"
#include "motis/endpoints/stop_times.h"
#include "motis/endpoints/trip.h"
#include "motis/import.h"
#include "motis/rt/passed_stops.h"
#include "motis/tag_lookup.h"
#include "motis/timetable/time_conv.h"

namespace n = nigiri;
using namespace motis;
using namespace date;
using namespace std::chrono_literals;

namespace {

// T1 is a day trip, N1 a night trip crossing midnight UTC (the day rollover of
// the realtime timetable).
constexpr auto kGtfs = R"(
# agency.txt
agency_id,agency_name,agency_url,agency_timezone
test,Test,https://example.test,UTC

# stops.txt
stop_id,stop_name,stop_lat,stop_lon
s1,S1,50.00,19.90
s2,S2,50.01,19.91
s3,S3,50.02,19.92
s4,S4,50.03,19.93

# routes.txt
route_id,agency_id,route_short_name,route_type
R1,test,1,3

# trips.txt
route_id,service_id,trip_id
R1,S1,T1
R1,S1,N1

# stop_times.txt
trip_id,arrival_time,departure_time,stop_id,stop_sequence
T1,10:00:00,10:00:00,s1,1
T1,10:05:00,10:05:00,s2,2
T1,10:10:00,10:10:00,s3,3
T1,10:15:00,10:15:00,s4,4
N1,23:50:00,23:50:00,s1,1
N1,23:55:00,23:55:00,s2,2
N1,24:00:00,24:00:00,s3,3
N1,24:10:00,24:10:00,s4,4

# calendar_dates.txt
service_id,date,exception_type
S1,20190501,1
)";

// A block of two trips: s1 -> s2 -> s3, then back.
constexpr auto kBlockGtfs = R"(
# agency.txt
agency_id,agency_name,agency_url,agency_timezone
test,Test,https://example.test,UTC

# stops.txt
stop_id,stop_name,stop_lat,stop_lon
s1,S1,50.00,19.90
s2,S2,50.01,19.91
s3,S3,50.02,19.92

# routes.txt
route_id,agency_id,route_short_name,route_type
R1,test,1,3

# trips.txt
route_id,service_id,trip_id,block_id
R1,S1,OUT,B
R1,S1,BACK,B

# stop_times.txt
trip_id,arrival_time,departure_time,stop_id,stop_sequence
OUT,10:00:00,10:00:00,s1,1
OUT,10:10:00,10:10:00,s2,2
OUT,10:20:00,10:20:00,s3,3
BACK,10:22:00,10:22:00,s3,1
BACK,10:30:00,10:30:00,s2,2
BACK,10:40:00,10:40:00,s1,3

# calendar_dates.txt
service_id,date,exception_type
S1,20190501,1
)";

constexpr auto kDay = date::sys_days{2019_y / May / 1};
constexpr auto kT1 = "20190501_10:00_test_T1";

std::int64_t at(date::sys_seconds const t) {
  return t.time_since_epoch().count();
}

struct stop_update {
  std::optional<unsigned> seq_{};
  std::optional<std::string> stop_id_{};
  std::optional<std::int32_t> delay_{};  // arrival and departure
  std::optional<date::sys_seconds> time_{};  // arrival only, like ZTP trams
};

transit_realtime::FeedMessage feed(std::string const& trip_id,
                                   std::string const& start_time,
                                   std::vector<stop_update> const& updates,
                                   date::sys_seconds const timestamp) {
  auto msg = transit_realtime::FeedMessage{};
  msg.mutable_header()->set_gtfs_realtime_version("2.0");
  msg.mutable_header()->set_incrementality(
      transit_realtime::FeedHeader_Incrementality_FULL_DATASET);
  msg.mutable_header()->set_timestamp(
      static_cast<std::uint64_t>(at(timestamp)));
  if (updates.empty()) {
    return msg;
  }
  auto* const entity = msg.add_entity();
  entity->set_id(trip_id);
  auto* const tu = entity->mutable_trip_update();
  tu->mutable_trip()->set_trip_id(trip_id);
  tu->mutable_trip()->set_start_date("20190501");
  tu->mutable_trip()->set_start_time(start_time);
  for (auto const& u : updates) {
    auto* const stu = tu->add_stop_time_update();
    if (u.seq_.has_value()) {
      stu->set_stop_sequence(*u.seq_);
    }
    if (u.stop_id_.has_value()) {
      stu->set_stop_id(*u.stop_id_);
    }
    if (u.delay_.has_value()) {
      stu->mutable_arrival()->set_delay(*u.delay_);
      stu->mutable_departure()->set_delay(*u.delay_);
    }
    if (u.time_.has_value()) {
      stu->mutable_arrival()->set_time(at(*u.time_));
    }
  }
  return msg;
}

// The same feed with every trip of `parts`, each run by its own vehicle.
transit_realtime::FeedMessage by_vehicles(
    std::vector<transit_realtime::FeedMessage> const& parts) {
  auto msg = parts.front();
  msg.clear_entity();
  for (auto const& part : parts) {
    auto* const entity = msg.add_entity();
    *entity = part.entity(0);
    entity->mutable_trip_update()->mutable_vehicle()->set_id(
        std::string{"vehicle-"}.append(entity->id()));
  }
  return msg;
}

struct cycle {
  date::sys_days today_;
  std::unique_ptr<n::rt_timetable> rtt_;
  passed_stop_store store_;
};

struct fixture {
  explicit fixture(std::string_view const path,
                   std::string const& gtfs = kGtfs) {
    auto ec = std::error_code{};
    std::filesystem::remove_all(path, ec);
    auto const c = config{
        .timetable_ = config::timetable{.first_day_ = "2019-05-01",
                                        .num_days_ = 3,
                                        .datasets_ = {{"test", {.path_ = gtfs}}}},
        .street_routing_ = false};
    import(c, path);
    d_.emplace(path, c);
  }

  // One realtime cycle: a fresh timetable from this cycle's feed, then the
  // passed-stop update against the previous cycle's published state.
  cycle run(date::sys_seconds const now,
            transit_realtime::FeedMessage const& msg,
            cycle const* previous,
            vehicle_prediction_diagnostics_store const* diagnostics = nullptr,
            std::span<vehicle_prediction_cycle_result const> candidates = {},
            std::span<selected_vehicle_prediction_trip const> overlays = {}) {
    auto const today = std::chrono::floor<date::days>(now);
    auto rtt = std::make_unique<n::rt_timetable>(
        n::rt::create_rt_timetable(*d_->tt_, today));
    n::rt::gtfsrt_update_msg(*d_->tt_, *rtt, n::source_idx_t{0}, "test", msg);
    auto const positions = trip_update_positions(n::source_idx_t{0}, msg);
    auto store = update_passed_stops(
        {.tt_ = *d_->tt_,
         .tags_ = *d_->tags_,
         .today_ = today,
         .now_seconds_ = at(now),
         .previous_ = previous == nullptr ? nullptr : &previous->store_,
         .previous_rtt_ = previous == nullptr ? nullptr : previous->rtt_.get(),
         .previous_diagnostics_ = diagnostics,
         .candidates_ = candidates,
         .overlays_ = overlays},
        *rtt, positions);
    return {today, std::move(rtt), std::move(store)};
  }

  n::transport transport(cycle const& c, std::string const& trip_id) const {
    auto const [r, _] = d_->tags_->get_trip(*d_->tt_, c.rtt_.get(), trip_id);
    return r.t_;
  }

  // Effective time of an event in a cycle's timetable, as UTC "HH:MM".
  std::string time(cycle const& c,
                   std::string const& trip_id,
                   n::stop_idx_t const stop,
                   n::event_type const ev) const {
    auto const t = transport(c, trip_id);
    auto const rt = c.rtt_->resolve_rt(t);
    auto const time = rt == n::rt_transport_idx_t::invalid()
                          ? d_->tt_->event_time(t, stop, ev)
                          : c.rtt_->unix_event_time(rt, stop, ev);
    return date::format("%H:%M", time);
  }

  std::optional<data> d_;
};

constexpr auto kArr = n::event_type::kArr;
constexpr auto kDep = n::event_type::kDep;

}  // namespace

TEST(passed_stops, feed_omitting_passed_stops_keeps_their_delay) {
  auto f = fixture{"test/passed-stops-sticky"};

  // 10:04: the bus is 2 min late and the feed still describes every stop.
  auto const c1 = f.run(kDay + 10h + 4min,
                        feed("T1", "10:00:00",
                             {{.seq_ = 1U, .stop_id_ = "s1", .delay_ = 120}},
                             kDay + 10h + 4min),
                        nullptr);
  EXPECT_TRUE(c1.store_.events_.empty());
  EXPECT_EQ("10:07", f.time(c1, kT1, 1U, kArr));

  // 10:08: the bus passed s1 and s2; the feed now starts at s3, +3 min.
  auto const c2 = f.run(kDay + 10h + 8min,
                        feed("T1", "10:00:00",
                             {{.seq_ = 3U, .stop_id_ = "s3", .delay_ = 180}},
                             kDay + 10h + 8min),
                        &c1);
  auto const t = f.transport(c2, kT1);
  ASSERT_EQ(3U, c2.store_.events_.size());  // s1 dep, s2 arr, s2 dep
  EXPECT_EQ("10:02", f.time(c2, kT1, 0U, kDep));
  EXPECT_EQ("10:07", f.time(c2, kT1, 1U, kArr));
  EXPECT_EQ("10:07", f.time(c2, kT1, 1U, kDep));
  EXPECT_EQ("10:13", f.time(c2, kT1, 2U, kArr));
  ASSERT_NE(nullptr, c2.store_.find(t, 1U, kArr));
  EXPECT_EQ(vehicle_prediction_source::kProvider,
            c2.store_.find(t, 1U, kArr)->source_);
  EXPECT_EQ(nullptr, c2.store_.find(t, 2U, kArr));

  // Later cycles keep the frozen times even though the delay grows.
  auto const c3 = f.run(kDay + 10h + 11min,
                        feed("T1", "10:00:00",
                             {{.seq_ = 4U, .stop_id_ = "s4", .delay_ = 300}},
                             kDay + 10h + 11min),
                        &c2);
  EXPECT_EQ("10:02", f.time(c3, kT1, 0U, kDep));
  EXPECT_EQ("10:07", f.time(c3, kT1, 1U, kDep));
  EXPECT_EQ("10:11", f.time(c3, kT1, 2U, kArr));  // frozen at omission time
  EXPECT_EQ(c2.store_.find(t, 1U, kArr)->time_seconds_,
            c3.store_.find(t, 1U, kArr)->time_seconds_);

  // The trip leaves the feed: its stops are no longer passed-stop data.
  auto const c4 = f.run(kDay + 10h + 20min,
                        feed("T1", "10:00:00", {}, kDay + 10h + 20min), &c3);
  EXPECT_TRUE(c4.store_.events_.empty());
  EXPECT_TRUE(c4.store_.first_covered_.empty());
}

TEST(passed_stops, stops_passed_before_first_seen_stay_scheduled) {
  auto f = fixture{"test/passed-stops-first-seen"};
  // MOTIS first sees the trip when the feed already starts at s3.
  auto const c1 = f.run(kDay + 10h + 8min,
                        feed("T1", "10:00:00",
                             {{.seq_ = 3U, .stop_id_ = "s3", .delay_ = 180}},
                             kDay + 10h + 8min),
                        nullptr);
  auto const c2 = f.run(kDay + 10h + 9min,
                        feed("T1", "10:00:00",
                             {{.seq_ = 3U, .stop_id_ = "s3", .delay_ = 180}},
                             kDay + 10h + 9min),
                        &c1);
  EXPECT_TRUE(c2.store_.events_.empty());
  EXPECT_EQ("10:00", f.time(c2, kT1, 0U, kDep));
  EXPECT_EQ("10:05", f.time(c2, kT1, 1U, kArr));
}

TEST(passed_stops, caught_up_vehicle_keeps_chronology) {
  auto f = fixture{"test/passed-stops-caught-up"};
  // Predicted 5 min late at s2 ...
  auto const c1 = f.run(kDay + 10h + 4min,
                        feed("T1", "10:00:00",
                             {{.seq_ = 2U, .stop_id_ = "s2", .delay_ = 300}},
                             kDay + 10h + 4min),
                        nullptr);
  EXPECT_EQ("10:10", f.time(c1, kT1, 1U, kArr));
  // ... but at 10:12 it is already reported 3 min early for s3. The frozen
  // s2 events must not run later than s3.
  auto const c2 = f.run(kDay + 10h + 12min,
                        feed("T1", "10:00:00",
                             {{.seq_ = 3U, .stop_id_ = "s3", .delay_ = -180}},
                             kDay + 10h + 12min),
                        &c1);
  EXPECT_EQ("10:07", f.time(c2, kT1, 2U, kArr));
  EXPECT_EQ("10:07", f.time(c2, kT1, 1U, kArr));
  EXPECT_EQ("10:07", f.time(c2, kT1, 1U, kDep));
  EXPECT_EQ("10:00", f.time(c2, kT1, 0U, kDep));
  ASSERT_NE(nullptr, c2.store_.find(f.transport(c2, kT1), 1U, kArr));
}

TEST(passed_stops, stop_id_only_feed_with_absolute_times) {
  auto f = fixture{"test/passed-stops-stop-id"};
  // ZTP tram style: no stop_sequence, no delay, arrival time only.
  auto const c1 = f.run(
      kDay + 10h + 4min,
      feed("T1", "10:00:00",
           {{.stop_id_ = "s2", .time_ = kDay + 10h + 7min},
            {.stop_id_ = "s3", .time_ = kDay + 10h + 12min}},
           kDay + 10h + 4min),
      nullptr);
  auto const c2 = f.run(
      kDay + 10h + 9min,
      feed("T1", "10:00:00", {{.stop_id_ = "s3", .time_ = kDay + 10h + 13min}},
           kDay + 10h + 9min),
      &c1);
  auto const t = f.transport(c2, kT1);
  EXPECT_EQ(nullptr, c2.store_.find(t, 0U, kDep));  // not covered in c1
  ASSERT_NE(nullptr, c2.store_.find(t, 1U, kArr));
  EXPECT_EQ("10:07", f.time(c2, kT1, 1U, kArr));
  EXPECT_EQ("10:13", f.time(c2, kT1, 2U, kArr));
}

TEST(passed_stops, gps_selected_stop_freezes_observed_passage) {
  auto f = fixture{"test/passed-stops-gps"};
  auto const c1 = f.run(kDay + 10h + 4min,
                        feed("T1", "10:00:00",
                             {{.seq_ = 2U, .stop_id_ = "s2", .delay_ = 120}},
                             kDay + 10h + 4min),
                        nullptr);
  auto const t = f.transport(c1, kT1);
  auto const now = at(kDay + 10h + 9min);
  auto const scheduled_s2 = at(kDay + 10h + 5min);
  auto const diagnostics = [&](vehicle_prediction_source const effective) {
    auto entry = vehicle_prediction_diagnostic_entry{
        .transport_ = t,
        .static_stop_sequence_ = 2U,
        .event_type_ = vehicle_prediction_event_type::kArrival,
        .trip_id_ = kT1,
        .observed_at_seconds_ = now,
        .scheduled_timestamp_seconds_ = scheduled_s2,
        .gps_ = prediction_candidate_diagnostic{
            .source_ = vehicle_prediction_source::kGps,
            .predicted_timestamp_seconds_ = scheduled_s2 + 60},
        .effective_ = {.source_ = effective,
                       .predicted_timestamp_seconds_ = scheduled_s2 + 135}};
    return vehicle_prediction_diagnostics_store::build(true, {entry}, now);
  };
  auto candidate = vehicle_prediction_cycle_result{.feed_ = "test",
                                                   .trip_id_ = kT1};
  candidate.trip_stop_range_ = n::interval<n::stop_idx_t>{0U, 4U};
  candidate.batch_.transport_ = t;
  candidate.batch_.observed_passages_ = {
      {.static_stop_sequence_ = 2U,
       .observed_timestamp_seconds_ = at(kDay + 10h + 6min + 30s),
       .uncertainty_seconds_ = 20}};
  auto const candidates = std::vector{candidate};
  auto const next = feed("T1", "10:00:00",
                         {{.seq_ = 3U, .stop_id_ = "s3", .delay_ = 120}},
                         kDay + 10h + 9min);

  // Effective GPS: the observed passage wins over the last prediction.
  auto const gps_store = diagnostics(vehicle_prediction_source::kGps);
  auto const gps = f.run(kDay + 10h + 9min, next, &c1, gps_store.get(),
                         candidates);
  ASSERT_NE(nullptr, gps.store_.find(t, 1U, kArr));
  EXPECT_EQ(vehicle_prediction_source::kGps,
            gps.store_.find(t, 1U, kArr)->source_);
  EXPECT_EQ(at(kDay + 10h + 6min + 30s),
            gps.store_.find(t, 1U, kArr)->time_seconds_);
  EXPECT_EQ("10:06", f.time(gps, kT1, 1U, kArr));

  // Shadow: GPS was only recorded, so the shown provider prediction is
  // frozen. Its 10:07:15 arrival is kept no later than the departure, which
  // was shown at its timetable minute (10:07:00).
  auto const shadow_store = diagnostics(vehicle_prediction_source::kProvider);
  auto const shadow = f.run(kDay + 10h + 9min, next, &c1, shadow_store.get(),
                            candidates);
  ASSERT_NE(nullptr, shadow.store_.find(t, 1U, kArr));
  EXPECT_EQ(vehicle_prediction_source::kProvider,
            shadow.store_.find(t, 1U, kArr)->source_);
  EXPECT_EQ(at(kDay + 10h + 7min),
            shadow.store_.find(t, 1U, kArr)->time_seconds_);
  EXPECT_EQ("10:07", f.time(shadow, kT1, 1U, kArr));
}

TEST(passed_stops, freeze_keeps_shown_source_and_prefers_gps_passage) {
  auto f = fixture{"test/passed-stops-shown-source"};
  // On time at s2: nothing but the schedule was shown for it.
  auto const c1 = f.run(kDay + 10h + 4min,
                        feed("T1", "10:00:00",
                             {{.seq_ = 2U, .stop_id_ = "s2", .delay_ = 0}},
                             kDay + 10h + 4min),
                        nullptr);
  auto const t = f.transport(c1, kT1);
  auto const next = feed("T1", "10:00:00",
                         {{.seq_ = 3U, .stop_id_ = "s3", .delay_ = 60}},
                         kDay + 10h + 9min);
  auto const plain = f.run(kDay + 10h + 9min, next, &c1);
  ASSERT_NE(nullptr, plain.store_.find(t, 1U, kArr));
  EXPECT_EQ(vehicle_prediction_source::kSchedule,
            plain.store_.find(t, 1U, kArr)->source_);

  // GPS is selected for the vehicle this cycle (it has an overlay) and its
  // history observed the passage: a one-cycle schedule fallback at the stop
  // does not get frozen.
  auto candidate = vehicle_prediction_cycle_result{.feed_ = "test",
                                                   .trip_id_ = kT1};
  candidate.trip_stop_range_ = n::interval<n::stop_idx_t>{0U, 4U};
  candidate.batch_.transport_ = t;
  candidate.batch_.observed_passages_ = {
      {.static_stop_sequence_ = 2U,
       .observed_timestamp_seconds_ = at(kDay + 10h + 6min + 40s),
       .uncertainty_seconds_ = 15}};
  auto const candidates = std::vector{candidate};
  auto const overlays = std::vector{selected_vehicle_prediction_trip{
      .transport_ = t,
      .source_ = n::source_idx_t{0},
      .trip_stop_range_ = n::interval<n::stop_idx_t>{0U, 4U},
      .predictions_ = {{.static_stop_sequence_ = 3U,
                        .event_type_ = vehicle_prediction_event_type::kArrival,
                        .scheduled_timestamp_seconds_ = at(kDay + 10h + 10min),
                        .predicted_timestamp_seconds_ = at(kDay + 10h + 11min),
                        .delay_seconds_ = 60}}}};
  auto const gps =
      f.run(kDay + 10h + 9min, next, &c1, nullptr, candidates, overlays);
  ASSERT_NE(nullptr, gps.store_.find(t, 1U, kArr));
  EXPECT_EQ(vehicle_prediction_source::kGps,
            gps.store_.find(t, 1U, kArr)->source_);
  EXPECT_EQ(at(kDay + 10h + 6min + 40s),
            gps.store_.find(t, 1U, kArr)->time_seconds_);
}

TEST(passed_stops, passed_events_stay_before_gps_overlay) {
  auto f = fixture{"test/passed-stops-overlay"};
  auto const c1 = f.run(kDay + 10h + 4min,
                        feed("T1", "10:00:00",
                             {{.seq_ = 2U, .stop_id_ = "s2", .delay_ = 240}},
                             kDay + 10h + 4min),
                        nullptr);
  auto const t = f.transport(c1, kT1);
  // The provider still says s3 +4, the selected GPS overlay says s3 at 10:08.
  auto const overlays = std::vector{selected_vehicle_prediction_trip{
      .transport_ = t,
      .source_ = n::source_idx_t{0},
      .trip_stop_range_ = n::interval<n::stop_idx_t>{0U, 4U},
      .predictions_ = {{.static_stop_sequence_ = 3U,
                        .event_type_ = vehicle_prediction_event_type::kArrival,
                        .scheduled_timestamp_seconds_ = at(kDay + 10h + 10min),
                        .predicted_timestamp_seconds_ =
                            at(kDay + 10h + 8min + 20s),
                        .delay_seconds_ = -100}}}};
  // An overlay of another trip on the same transport with the same stop
  // sequence (a later trip of the block) does not bound this trip.
  auto other_trip = overlays.front();
  other_trip.trip_stop_range_ = n::interval<n::stop_idx_t>{4U, 8U};
  other_trip.predictions_.front().predicted_timestamp_seconds_ =
      at(kDay + 10h + 1min);
  auto const with_other = std::vector{overlays.front(), other_trip};
  auto const c2 = f.run(kDay + 10h + 10min,
                        feed("T1", "10:00:00",
                             {{.seq_ = 3U, .stop_id_ = "s3", .delay_ = 240}},
                             kDay + 10h + 10min),
                        &c1, nullptr, {}, with_other);
  EXPECT_EQ("10:14", f.time(c2, kT1, 2U, kArr));  // overlay not applied here
  EXPECT_EQ("10:08", f.time(c2, kT1, 1U, kDep));
  EXPECT_EQ("10:08", f.time(c2, kT1, 1U, kArr));
}

TEST(passed_stops, night_trip_keeps_passed_stops_across_day_rollover) {
  auto f = fixture{"test/passed-stops-rollover"};
  constexpr auto kN1 = "20190501_23:50_test_N1";
  auto const c1 = f.run(kDay + 23h + 54min,
                        feed("N1", "23:50:00",
                             {{.seq_ = 2U, .stop_id_ = "s2", .delay_ = 120}},
                             kDay + 23h + 54min),
                        nullptr);
  // First cycle after midnight UTC builds a timetable for the next day.
  auto const c2 = f.run(kDay + 24h + 1min,
                        feed("N1", "23:50:00",
                             {{.seq_ = 3U, .stop_id_ = "s3", .delay_ = 120}},
                             kDay + 24h + 1min),
                        &c1);
  ASSERT_NE(c1.today_, c2.today_);
  auto const t = f.transport(c2, kN1);
  ASSERT_NE(nullptr, c2.store_.find(t, 1U, kArr));
  EXPECT_EQ("23:57", f.time(c2, kN1, 1U, kArr));
  auto const c3 = f.run(kDay + 24h + 3min,
                        feed("N1", "23:50:00",
                             {{.seq_ = 3U, .stop_id_ = "s3", .delay_ = 120}},
                             kDay + 24h + 3min),
                        &c2);
  EXPECT_EQ("23:57", f.time(c3, kN1, 1U, kArr));
}

TEST(passed_stops, trip_response_marks_passed_stops) {
  auto f = fixture{"test/passed-stops-trip"};
  auto c1 = f.run(kDay + 10h + 4min,
                  feed("T1", "10:00:00",
                       {{.seq_ = 1U, .stop_id_ = "s1", .delay_ = 120}},
                       kDay + 10h + 4min),
                  nullptr);
  auto c2 = f.run(kDay + 10h + 8min,
                  feed("T1", "10:00:00",
                       {{.seq_ = 3U, .stop_id_ = "s3", .delay_ = 180}},
                       kDay + 10h + 8min),
                  &c1);
  // A frozen time with seconds is shown to the second.
  auto const t = f.transport(c2, kT1);
  c2.store_.events_.at({t, 1U, kDep}).time_seconds_ =
      at(kDay + 10h + 7min + 20s);
  auto& d = *f.d_;
  d.init_rtt(kDay);
  d.rt_->rtt_ = std::move(c2.rtt_);
  d.rt_->passed_stops_ =
      std::make_unique<passed_stop_store>(std::move(c2.store_));
  auto const trip_ep = utl::init_from<ep::trip>(d).value();

  auto const res = trip_ep("/api/v6/trip?tripId=20190501_10%3A00_test_T1");
  ASSERT_EQ(1U, res.legs_.size());
  auto const& leg = res.legs_.front();
  using status = api::PredictionStatusEnum;
  ASSERT_TRUE(leg.from_.departurePrediction_.has_value());
  EXPECT_EQ(status::PASSED, leg.from_.departurePrediction_->status_);
  EXPECT_EQ(api::PredictionSourceEnum::PROVIDER,
            leg.from_.departurePrediction_->source_);
  EXPECT_EQ(120, leg.from_.departurePrediction_->delaySeconds_);
  ASSERT_EQ(2U, leg.intermediateStops_->size());
  auto const& s2 = leg.intermediateStops_->at(0);
  EXPECT_EQ(status::PASSED, s2.arrivalPrediction_->status_);
  EXPECT_EQ(status::PASSED, s2.departurePrediction_->status_);
  EXPECT_EQ("2019-05-01T10:07:00Z", s2.arrivalPrediction_->time_);
  EXPECT_EQ("2019-05-01T10:07:20Z", s2.departurePrediction_->time_);
  EXPECT_EQ(140, s2.departurePrediction_->delaySeconds_);
  auto const& s3 = leg.intermediateStops_->at(1);
  EXPECT_FALSE(s3.arrivalPrediction_->status_.has_value());
  EXPECT_EQ(180, s3.arrivalPrediction_->delaySeconds_);
  EXPECT_FALSE(leg.to_.arrivalPrediction_->status_.has_value());
  ASSERT_TRUE(res.startPrediction_.has_value());
  EXPECT_EQ(status::PASSED, res.startPrediction_->status_);
}

TEST(passed_stops, malformed_entity_does_not_stop_other_trips) {
  auto f = fixture{"test/passed-stops-bad-entity"};
  // A route-only descriptor without the start date and time nigiri needs to
  // resolve it: nigiri skips it when applying the feed, and so must the
  // passed-stop update, without affecting the healthy entity next to it.
  auto const with_bad_entity = [](transit_realtime::FeedMessage msg) {
    auto* const bad = msg.add_entity();
    bad->set_id("unsupported-route-only");
    bad->mutable_trip_update()->mutable_trip()->set_route_id("R1");
    bad->mutable_trip_update()->add_stop_time_update()->set_stop_sequence(1U);
    return msg;
  };
  auto const c1 = f.run(
      kDay + 10h + 4min,
      with_bad_entity(feed("T1", "10:00:00", {{.seq_ = 2U, .delay_ = 120}},
                           kDay + 10h + 4min)),
      nullptr);
  auto const c2 = f.run(
      kDay + 10h + 8min,
      with_bad_entity(feed("T1", "10:00:00", {{.seq_ = 3U, .delay_ = 180}},
                           kDay + 10h + 8min)),
      &c1);
  auto const t = f.transport(c2, kT1);
  ASSERT_NE(nullptr, c2.store_.find(t, 1U, kArr));
  EXPECT_EQ("10:07", f.time(c2, kT1, 1U, kArr));
}

TEST(passed_stops, stoptimes_marks_passed_events_of_realtime_runs) {
  // The stop time iterator hands out realtime runs without the static
  // transport; the passed-stop lookup must use the resolved one.
  auto f = fixture{"test/passed-stops-stoptimes"};
  auto c1 = f.run(
      kDay + 10h + 4min,
      feed("T1", "10:00:00", {{.seq_ = 2U, .delay_ = 120}}, kDay + 10h + 4min),
      nullptr);
  auto const t = f.transport(c1, kT1);
  auto entries = std::vector<vehicle_prediction_diagnostic_entry>{
      {.transport_ = t,
       .static_stop_sequence_ = 2U,
       .event_type_ = vehicle_prediction_event_type::kDeparture,
       .trip_id_ = kT1,
       .observed_at_seconds_ = at(kDay + 10h + 4min),
       .scheduled_timestamp_seconds_ = at(kDay + 10h + 5min),
       .effective_ = {
           .source_ = vehicle_prediction_source::kProvider,
           .predicted_timestamp_seconds_ = at(kDay + 10h + 7min + 50s)}}};
  auto const prev = vehicle_prediction_diagnostics_store::build(
      true, entries, at(kDay + 10h + 4min));
  auto c2 = f.run(
      kDay + 10h + 9min,
      feed("T1", "10:00:00", {{.seq_ = 3U, .delay_ = 180}}, kDay + 10h + 9min),
      &c1, prev.get());
  auto& d = *f.d_;
  d.init_rtt(kDay);
  d.rt_->rtt_ = std::move(c2.rtt_);
  d.rt_->passed_stops_ =
      std::make_unique<passed_stop_store>(std::move(c2.store_));
  ASSERT_NE(nullptr, d.rt_->passed_stops_->find(t, 1U, kDep));
  EXPECT_EQ(at(kDay + 10h + 7min + 50s),
            d.rt_->passed_stops_->find(t, 1U, kDep)->time_seconds_);
  auto const ep = utl::init_from<ep::stop_times>(d).value();
  auto const before =
      ep("/api/v6/stoptimes?stopId=test_s2&time=2019-05-01T10:07:00Z&n=1");
  ASSERT_EQ(1U, before.stopTimes_.size());
  EXPECT_EQ(kT1, before.stopTimes_[0].tripId_);
  EXPECT_EQ(api::PredictionStatusEnum::PASSED,
            before.stopTimes_[0].selectedPrediction_->status_);
  EXPECT_EQ("2019-05-01T10:07:50Z",
            before.stopTimes_[0].selectedPrediction_->time_);
  auto const after =
      ep("/api/v6/stoptimes?stopId=test_s2&time=2019-05-01T10:07:30Z&n=1");
  ASSERT_EQ(1U, after.stopTimes_.size());
  EXPECT_EQ(kT1, after.stopTimes_[0].tripId_);
}

TEST(passed_stops, repeated_stop_id_keeps_passed_visits) {
  // T1 becomes s1 -> s2 -> s1 -> s4: a stop_id-only update for the second s1
  // must not be taken for the first visit and drop the frozen ones.
  auto gtfs = std::string{kGtfs};
  auto const old = std::string{"T1,10:10:00,10:10:00,s3,3"};
  gtfs.replace(gtfs.find(old), old.size(), "T1,10:10:00,10:10:00,s1,3");
  auto f = fixture{"test/passed-stops-loop", gtfs};
  auto c1 = f.run(
      kDay + 10h + 1min,
      feed("T1", "10:00:00", {{.stop_id_ = "s1", .time_ = kDay + 10h + 2min}},
           kDay + 10h + 1min),
      nullptr);
  auto c2 = f.run(
      kDay + 10h + 4min,
      feed("T1", "10:00:00", {{.stop_id_ = "s2", .time_ = kDay + 10h + 7min}},
           kDay + 10h + 4min),
      &c1);
  auto c3 = f.run(
      kDay + 10h + 9min,
      feed("T1", "10:00:00", {{.stop_id_ = "s1", .time_ = kDay + 10h + 12min}},
           kDay + 10h + 9min),
      &c2);
  auto const t = f.transport(c3, kT1);
  ASSERT_NE(nullptr, c2.store_.find(t, 0U, kDep));
  EXPECT_NE(nullptr, c3.store_.find(t, 0U, kDep));
  EXPECT_NE(nullptr, c3.store_.find(t, 1U, kArr));
  EXPECT_EQ("10:02", f.time(c3, kT1, 0U, kDep));
  EXPECT_EQ("10:07", f.time(c3, kT1, 1U, kArr));
}

TEST(passed_stops, clamped_passed_time_does_not_move_back_later) {
  // Clamped to 10:07 when the bus was reported 3 min early at s3; a later
  // cycle with a growing delay at s3 must not move the passed s2 back.
  auto f = fixture{"test/passed-stops-clamp-persists"};
  auto c1 = f.run(
      kDay + 10h + 4min,
      feed("T1", "10:00:00", {{.seq_ = 2U, .delay_ = 300}}, kDay + 10h + 4min),
      nullptr);
  auto c2 = f.run(kDay + 10h + 12min,
                  feed("T1", "10:00:00", {{.seq_ = 3U, .delay_ = -180}},
                       kDay + 10h + 12min),
                  &c1);
  auto c3 = f.run(
      kDay + 10h + 13min,
      feed("T1", "10:00:00", {{.seq_ = 3U, .delay_ = 300}}, kDay + 10h + 13min),
      &c2);
  EXPECT_EQ("10:07", f.time(c2, kT1, 1U, kArr));
  EXPECT_EQ(f.time(c2, kT1, 1U, kArr), f.time(c3, kT1, 1U, kArr));
  auto const t = f.transport(c3, kT1);
  ASSERT_NE(nullptr, c3.store_.find(t, 1U, kArr));
  EXPECT_EQ(at(kDay + 10h + 7min), c3.store_.find(t, 1U, kArr)->time_seconds_);
}

TEST(passed_stops, frozen_seconds_keep_chronology_with_next_event) {
  // s2 was predicted 10:07:50, but the bus reaches s3 at 10:07:20 (shown
  // as 10:07:00 from the minute timetable): the passed s2 must not be
  // rendered after s3.
  auto f = fixture{"test/passed-stops-seconds-chronology"};
  auto c1 = f.run(
      kDay + 10h + 4min,
      feed("T1", "10:00:00", {{.seq_ = 2U, .delay_ = 120}}, kDay + 10h + 4min),
      nullptr);
  auto const t = f.transport(c1, kT1);
  auto entries = std::vector<vehicle_prediction_diagnostic_entry>{};
  for (auto const ev : {vehicle_prediction_event_type::kArrival,
                        vehicle_prediction_event_type::kDeparture}) {
    entries.push_back(
        {.transport_ = t,
         .static_stop_sequence_ = 2U,
         .event_type_ = ev,
         .trip_id_ = kT1,
         .observed_at_seconds_ = at(kDay + 10h + 4min),
         .scheduled_timestamp_seconds_ = at(kDay + 10h + 5min),
         .effective_ = {
             .source_ = vehicle_prediction_source::kProvider,
             .predicted_timestamp_seconds_ = at(kDay + 10h + 7min + 50s)}});
  }
  auto const prev = vehicle_prediction_diagnostics_store::build(
      true, entries, at(kDay + 10h + 4min));
  auto c2 = f.run(
      kDay + 10h + 9min,
      feed("T1", "10:00:00", {{.seq_ = 3U, .time_ = kDay + 10h + 7min + 20s}},
           kDay + 10h + 9min),
      &c1, prev.get());
  auto& d = *f.d_;
  d.init_rtt(kDay);
  d.rt_->rtt_ = std::move(c2.rtt_);
  d.rt_->passed_stops_ =
      std::make_unique<passed_stop_store>(std::move(c2.store_));
  auto const trip_ep = utl::init_from<ep::trip>(d).value();
  auto const res = trip_ep("/api/v6/trip?tripId=20190501_10%3A00_test_T1");
  auto const& stops = *res.legs_.front().intermediateStops_;
  EXPECT_LE(stops[0].departurePrediction_->time_,
            stops[1].arrivalPrediction_->time_);
  EXPECT_EQ("2019-05-01T10:07:00Z", stops[0].arrivalPrediction_->time_);
  EXPECT_EQ("2019-05-01T10:07:00Z", stops[0].departurePrediction_->time_);
  EXPECT_EQ(api::PredictionStatusEnum::PASSED,
            stops[0].departurePrediction_->status_);
}

TEST(passed_stops, stand_in_vehicle_leaves_late_vehicle_of_block_alone) {
  // OUT runs 15 min late, so another vehicle runs BACK on time: it passes its
  // first stops while OUT is still on its way to the terminal.
  constexpr auto kOut = "20190501_10:00_test_OUT";
  constexpr auto kBack = "20190501_10:22_test_BACK";
  auto f = fixture{"test/passed-stops-block-vehicles", kBlockGtfs};
  auto const c1_now = kDay + 10h + 21min;
  auto const c1 = f.run(
      c1_now,
      by_vehicles(
          {feed("OUT", "10:00:00", {{.seq_ = 2U, .delay_ = 900}}, c1_now),
           feed("BACK", "10:22:00", {{.seq_ = 1U, .delay_ = 0}}, c1_now)}),
      nullptr);
  auto const c2_now = kDay + 10h + 31min;
  auto c2 = f.run(
      c2_now,
      by_vehicles(
          {feed("OUT", "10:00:00", {{.seq_ = 3U, .delay_ = 900}}, c2_now),
           feed("BACK", "10:22:00", {{.seq_ = 3U, .delay_ = 60}}, c2_now)}),
      &c1);

  auto const trip_time = [&](std::string const& trip_id,
                             n::stop_idx_t const stop, n::event_type const ev) {
    auto const [r, _] =
        f.d_->tags_->get_trip(*f.d_->tt_, c2.rtt_.get(), trip_id);
    auto const fr = n::rt::frun{*f.d_->tt_, c2.rtt_.get(), r};
    return date::format("%H:%M", fr[stop].time(ev));
  };
  ASSERT_EQ(f.transport(c2, kOut), f.transport(c2, kBack));
  EXPECT_EQ("10:25", trip_time(kOut, 1U, kArr));
  EXPECT_EQ("10:25", trip_time(kOut, 1U, kDep));
  EXPECT_EQ("10:35", trip_time(kOut, 2U, kArr));
  EXPECT_EQ("10:22", trip_time(kBack, 0U, kDep));
  EXPECT_EQ("10:30", trip_time(kBack, 1U, kArr));
  EXPECT_EQ("10:41", trip_time(kBack, 2U, kArr));

  auto& d = *f.d_;
  d.init_rtt(kDay);
  d.rt_->rtt_ = std::move(c2.rtt_);
  d.rt_->passed_stops_ =
      std::make_unique<passed_stop_store>(std::move(c2.store_));

  // The response covers what the trip's vehicle runs, not the whole block.
  auto const trip_ep = utl::init_from<ep::trip>(d).value();
  auto const out = trip_ep(
      "/api/v6/trip?tripId=20190501_10%3A00_test_OUT"
      "&joinInterlinedLegs=false");
  ASSERT_EQ(1U, out.legs_.size());
  EXPECT_EQ(kOut, out.legs_.front().tripId_);
  EXPECT_EQ("2019-05-01T10:35:00Z", out.endPrediction_->time_);
  auto const back = trip_ep(
      "/api/v6/trip?tripId=20190501_10%3A22_test_BACK"
      "&joinInterlinedLegs=false");
  ASSERT_EQ(1U, back.legs_.size());
  EXPECT_EQ(kBack, back.legs_.front().tripId_);
  EXPECT_EQ("2019-05-01T10:22:00Z", back.startPrediction_->time_);
  EXPECT_EQ("2019-05-01T10:41:00Z", back.endPrediction_->time_);

  // Each vehicle has one event at the terminal they share.
  auto const stop_times_ep = utl::init_from<ep::stop_times>(d).value();
  auto const departures = stop_times_ep(
      "/api/v6/stoptimes?stopId=test_s3&time=2019-05-01T10:00:00Z&n=5");
  ASSERT_EQ(1U, departures.stopTimes_.size());
  EXPECT_EQ(kBack, departures.stopTimes_.front().tripId_);
  EXPECT_EQ("2019-05-01T10:22:00Z",
            departures.stopTimes_.front().selectedPrediction_->time_);
  auto const arrivals = stop_times_ep(
      "/api/v6/stoptimes?stopId=test_s3&time=2019-05-01T10:00:00Z&n=5"
      "&arriveBy=true&direction=LATER");
  ASSERT_EQ(1U, arrivals.stopTimes_.size());
  EXPECT_EQ(kOut, arrivals.stopTimes_.front().tripId_);
  EXPECT_FALSE(arrivals.stopTimes_.front().place_.departure_.has_value());
  EXPECT_FALSE(departures.stopTimes_.front().place_.arrival_.has_value());
  EXPECT_EQ("2019-05-01T10:35:00Z",
            arrivals.stopTimes_.front().selectedPrediction_->time_);

  auto const first = stop_times_ep(
      "/api/v6/stoptimes?stopId=test_s1&time=2019-05-01T09:55:00Z&n=1"
      "&fetchStops=true");
  ASSERT_EQ(1U, first.stopTimes_.size());
  ASSERT_EQ(kOut, first.stopTimes_.front().tripId_);
  auto const& next_stops = first.stopTimes_.front().nextStops_.value();
  EXPECT_EQ("test_s3", next_stops.back().stopId_);
  EXPECT_FALSE(next_stops.back().departure_.has_value());

  auto const stop_ids = [](std::vector<api::Place> const& stops) {
    return utl::to_vec(stops, [](api::Place const& p) { return *p.stopId_; });
  };
  auto const back_departure = stop_times_ep(
      "/api/v6/stoptimes?stopId=test_s3&time=2019-05-01T10:00:00Z&n=1"
      "&fetchStops=true");
  ASSERT_EQ(1U, back_departure.stopTimes_.size());
  EXPECT_EQ((std::vector<std::string>{"test_s2", "test_s1"}),
            stop_ids(back_departure.stopTimes_.front().nextStops_.value()));
  auto const back_arrival = stop_times_ep(
      "/api/v6/stoptimes?stopId=test_s1&time=2019-05-01T10:00:00Z&n=1"
      "&arriveBy=true&direction=LATER&fetchStops=true");
  ASSERT_EQ(1U, back_arrival.stopTimes_.size());
  EXPECT_EQ((std::vector<std::string>{"test_s3", "test_s2"}),
            stop_ids(back_arrival.stopTimes_.front().previousStops_.value()));

  auto const res = utl::init_from<ep::gtfsrt>(d).value()(
      net::route_request{net::web_server::http_req_t{}}, false);
  auto exported = transit_realtime::FeedMessage{};
  ASSERT_TRUE(exported.ParseFromString(
      std::get<net::web_server::string_res_t>(res).body()));
  ASSERT_EQ(2, exported.entity_size());
  auto const& out_tu = exported.entity(0).trip_update();
  auto const& back_tu = exported.entity(1).trip_update();
  EXPECT_FALSE(out_tu.stop_time_update().rbegin()->has_departure());
  EXPECT_FALSE(back_tu.stop_time_update().begin()->has_arrival());
}

namespace {

// T1 as a feed with stop_ids only reports it (ZTP Kraków).
transit_realtime::FeedMessage by_vehicle(
    std::string const& vehicle,
    std::vector<std::pair<std::string, date::sys_seconds>> const& arrivals,
    date::sys_seconds const now) {
  auto msg = feed("T1", "10:00:00",
                  utl::to_vec(arrivals,
                              [](auto const& a) {
                                return stop_update{.stop_id_ = a.first,
                                                   .time_ = a.second};
                              }),
                  now);
  msg.mutable_entity(0)->mutable_trip_update()->mutable_vehicle()->set_id(
      vehicle);
  return msg;
}

}  // namespace

// Kraków line 300 on 2026-12-23: another bus was put on the 20:23 departure
// near its last stop at 18:40. When its own bus was back, the trip still
// showed as departed at 18:40.
TEST(passed_stops, other_vehicle_starts_from_its_own_position) {
  auto f = fixture{"test/passed_stops_other_vehicle"};
  auto const c1 = f.run(kDay + 9h,
                        by_vehicle("own",
                                   {{"s1", kDay + 10h},
                                    {"s2", kDay + 10h + 5min},
                                    {"s3", kDay + 10h + 10min},
                                    {"s4", kDay + 10h + 15min}},
                                   kDay + 9h),
                        nullptr);
  auto const c2 = f.run(
      kDay + 9h + 1min,
      by_vehicle("other", {{"s4", kDay + 9h + 2min}}, kDay + 9h + 1min), &c1);
  // The other bus did not pass the stops its predecessor was still to reach.
  EXPECT_TRUE(c2.store_.events_.empty());

  auto const c3 = f.run(kDay + 9h + 2min,
                        by_vehicle("own",
                                   {{"s1", kDay + 10h},
                                    {"s2", kDay + 10h + 5min},
                                    {"s3", kDay + 10h + 10min},
                                    {"s4", kDay + 10h + 15min}},
                                   kDay + 9h + 2min),
                        &c2);
  EXPECT_EQ("10:00", f.time(c3, kT1, 0U, kDep));
  EXPECT_EQ("10:05", f.time(c3, kT1, 1U, kArr));
  EXPECT_EQ("10:15", f.time(c3, kT1, 3U, kArr));
  EXPECT_TRUE(c3.store_.events_.empty());
}

// A stand-in behind the vehicle it replaces, already close to its next stop.
TEST(passed_stops, stand_in_behind_the_replaced_vehicle) {
  auto f = fixture{"test/passed_stops_stand_in_behind"};
  auto const c1 = f.run(kDay + 10h + 4min,
                        by_vehicle("own",
                                   {{"s2", kDay + 10h + 5min},
                                    {"s3", kDay + 10h + 10min},
                                    {"s4", kDay + 10h + 15min}},
                                   kDay + 10h + 4min),
                        nullptr);
  auto const c2 = f.run(
      kDay + 10h + 11min,
      by_vehicle("own", {{"s4", kDay + 10h + 15min}}, kDay + 10h + 11min), &c1);
  auto const c3 =
      f.run(kDay + 10h + 12min,
            by_vehicle("stand-in",
                       {{"s3", kDay + 10h + 13min}, {"s4", kDay + 10h + 18min}},
                       kDay + 10h + 12min),
            &c2);
  EXPECT_EQ("10:05", f.time(c3, kT1, 1U, kArr));
  EXPECT_EQ("10:13", f.time(c3, kT1, 2U, kArr));
  EXPECT_EQ("10:18", f.time(c3, kT1, 3U, kArr));
}

// The feed puts a vehicle at the end of its later trip and takes that back:
// it cannot have passed a stop it is still to reach much later.
TEST(passed_stops, same_vehicle_returns_to_a_stop_far_ahead) {
  auto f = fixture{"test/passed_stops_same_vehicle_returns"};
  auto const whole_trip =
      std::vector<std::pair<std::string, date::sys_seconds>>{
          {"s1", kDay + 10h},
          {"s2", kDay + 10h + 5min},
          {"s3", kDay + 10h + 10min},
          {"s4", kDay + 10h + 15min}};
  auto const c1 =
      f.run(kDay + 9h + 30min, by_vehicle("bus", whole_trip, kDay + 9h + 30min),
            nullptr);
  auto const c2 = f.run(
      kDay + 9h + 31min,
      by_vehicle("bus", {{"s4", kDay + 9h + 32min}}, kDay + 9h + 31min), &c1);
  auto const c3 = f.run(kDay + 9h + 32min,
                        by_vehicle("bus", whole_trip, kDay + 9h + 32min), &c2);
  // One update may be noise.
  EXPECT_EQ("09:31", f.time(c3, kT1, 0U, kDep));

  auto const c4 = f.run(kDay + 9h + 33min,
                        by_vehicle("bus", whole_trip, kDay + 9h + 33min), &c3);
  EXPECT_EQ("10:00", f.time(c4, kT1, 0U, kDep));
  EXPECT_EQ("10:15", f.time(c4, kT1, 3U, kArr));
  EXPECT_TRUE(c4.store_.events_.empty());
}

// A bus reported at the end of its trip starts the trip again: it is about to
// reach the first stop, but far from the last one it was said to have passed.
TEST(passed_stops, same_vehicle_runs_the_trip_again) {
  auto f = fixture{"test/passed_stops_same_vehicle_again"};
  auto const c1 = f.run(kDay + 10h + 11min,
                        by_vehicle("bus",
                                   {{"s3", kDay + 10h + 12min},
                                    {"s4", kDay + 10h + 15min}},
                                   kDay + 10h + 11min),
                        nullptr);
  auto const c2 = f.run(
      kDay + 10h + 13min,
      by_vehicle("bus", {{"s4", kDay + 10h + 15min}}, kDay + 10h + 13min), &c1);
  auto const c3 = f.run(kDay + 10h + 20min,
                        by_vehicle("bus",
                                   {{"s2", kDay + 10h + 21min},
                                    {"s3", kDay + 10h + 26min},
                                    {"s4", kDay + 10h + 31min}},
                                   kDay + 10h + 20min),
                        &c2);
  auto const c4 = f.run(kDay + 10h + 21min,
                        by_vehicle("bus",
                                   {{"s2", kDay + 10h + 21min},
                                    {"s3", kDay + 10h + 26min},
                                    {"s4", kDay + 10h + 31min}},
                                   kDay + 10h + 21min),
                        &c3);
  EXPECT_EQ("10:21", f.time(c4, kT1, 1U, kArr));
  EXPECT_EQ("10:26", f.time(c4, kT1, 2U, kArr));
  EXPECT_EQ("10:31", f.time(c4, kT1, 3U, kArr));
}

// One update puts the vehicle several minutes back: passed stops stay passed.
TEST(passed_stops, single_update_does_not_move_vehicle_back) {
  auto f = fixture{"test/passed_stops_single_update"};
  auto const at_s3 = [](date::sys_seconds const now) {
    return by_vehicle(
        "bus", {{"s3", kDay + 10h + 11min}, {"s4", kDay + 10h + 16min}}, now);
  };
  auto const at_s4 = [](date::sys_seconds const now) {
    return by_vehicle("bus", {{"s4", kDay + 10h + 16min}}, now);
  };
  auto const c1 = f.run(kDay + 10h + 10min, at_s3(kDay + 10h + 10min), nullptr);
  auto const c2 = f.run(kDay + 10h + 12min, at_s4(kDay + 10h + 12min), &c1);
  EXPECT_EQ("10:11", f.time(c2, kT1, 2U, kArr));

  auto const c3 = f.run(kDay + 10h + 12min + 20s,
                        by_vehicle("bus",
                                   {{"s2", kDay + 10h + 13min},
                                    {"s3", kDay + 10h + 18min},
                                    {"s4", kDay + 10h + 23min}},
                                   kDay + 10h + 12min + 20s),
                        &c2);
  EXPECT_EQ("10:11", f.time(c3, kT1, 2U, kArr));
  auto const c4 =
      f.run(kDay + 10h + 12min + 40s, at_s4(kDay + 10h + 12min + 40s), &c3);
  EXPECT_EQ("10:11", f.time(c4, kT1, 2U, kArr));
  EXPECT_TRUE(c4.store_.behind_since_.empty());
}

// A report from the future, read again in later cycles, does not confirm
// itself.
TEST(passed_stops, repeated_report_does_not_move_vehicle_back) {
  auto f = fixture{"test/passed_stops_repeated_report"};
  auto const c1 = f.run(kDay + 10h + 11min,
                        by_vehicle("bus",
                                   {{"s3", kDay + 10h + 11min},
                                    {"s4", kDay + 10h + 16min}},
                                   kDay + 10h + 11min),
                        nullptr);
  auto const c2 = f.run(
      kDay + 10h + 12min,
      by_vehicle("bus", {{"s4", kDay + 10h + 16min}}, kDay + 10h + 12min), &c1);
  auto const noisy = by_vehicle("bus",
                                {{"s2", kDay + 10h + 20min},
                                 {"s3", kDay + 10h + 25min},
                                 {"s4", kDay + 10h + 30min}},
                                kDay + 10h + 14min);
  auto const c3 = f.run(kDay + 10h + 12min + 20s, noisy, &c2);
  auto const c4 = f.run(kDay + 10h + 13min, noisy, &c3);
  auto const c5 = f.run(kDay + 10h + 13min + 40s, noisy, &c4);
  EXPECT_EQ("10:11", f.time(c5, kT1, 2U, kArr));
}

// Nor does it with the help of an older report that arrives late.
TEST(passed_stops, older_report_does_not_confirm_a_repeated_one) {
  auto f = fixture{"test/passed_stops_older_report"};
  auto const back = [](date::sys_seconds const now) {
    return by_vehicle("bus",
                      {{"s2", kDay + 10h + 20min},
                       {"s3", kDay + 10h + 25min},
                       {"s4", kDay + 10h + 30min}},
                      now);
  };
  auto const c1 = f.run(kDay + 10h + 11min,
                        by_vehicle("bus",
                                   {{"s3", kDay + 10h + 11min},
                                    {"s4", kDay + 10h + 16min}},
                                   kDay + 10h + 11min),
                        nullptr);
  auto const c2 = f.run(
      kDay + 10h + 12min,
      by_vehicle("bus", {{"s4", kDay + 10h + 16min}}, kDay + 10h + 12min), &c1);
  auto const c3 = f.run(kDay + 10h + 13min, back(kDay + 10h + 13min), &c2);
  auto const c4 =
      f.run(kDay + 10h + 13min + 20s, back(kDay + 10h + 12min), &c3);
  auto const c5 =
      f.run(kDay + 10h + 13min + 40s, back(kDay + 10h + 13min), &c4);
  EXPECT_EQ("10:11", f.time(c5, kT1, 2U, kArr));

  auto const c6 = f.run(kDay + 10h + 14min, back(kDay + 10h + 14min), &c5);
  EXPECT_EQ("10:25", f.time(c6, kT1, 2U, kArr));
}

// Reports sent before the one that had the vehicle further on say nothing new,
// however far apart they are.
TEST(passed_stops, stale_reports_do_not_move_vehicle_back) {
  auto f = fixture{"test/passed_stops_stale_reports"};
  auto const back = [](date::sys_seconds const sent) {
    return by_vehicle("bus",
                      {{"s2", kDay + 10h + 20min},
                       {"s3", kDay + 10h + 25min},
                       {"s4", kDay + 10h + 30min}},
                      sent);
  };
  auto const c1 = f.run(kDay + 10h + 11min,
                        by_vehicle("bus",
                                   {{"s3", kDay + 10h + 11min},
                                    {"s4", kDay + 10h + 16min}},
                                   kDay + 10h + 11min),
                        nullptr);
  auto const c2 = f.run(
      kDay + 10h + 12min,
      by_vehicle("bus", {{"s4", kDay + 10h + 16min}}, kDay + 10h + 12min), &c1);
  auto const c3 =
      f.run(kDay + 10h + 12min + 10s, back(kDay + 10h + 11min + 10s), &c2);
  auto const c4 =
      f.run(kDay + 10h + 12min + 20s, back(kDay + 10h + 11min + 45s), &c3);
  EXPECT_EQ("10:11", f.time(c4, kT1, 2U, kArr));

  // The wait starts with the first newer report.
  auto const c5 =
      f.run(kDay + 10h + 12min + 30s, back(kDay + 10h + 12min + 25s), &c4);
  EXPECT_EQ("10:11", f.time(c5, kT1, 2U, kArr));
  auto const c6 =
      f.run(kDay + 10h + 13min, back(kDay + 10h + 12min + 55s), &c5);
  EXPECT_EQ("10:25", f.time(c6, kT1, 2U, kArr));
}

// Clocks differ and reports arrive again or out of order: the reports' own times
// decide which one is newer.
TEST(passed_stops, move_back_follows_the_order_of_the_reports) {
  auto f = fixture{"test/passed_stops_report_order"};
  auto const t = kDay + 10h + 12min;
  auto const at_s4 = [](date::sys_seconds const sent) {
    return by_vehicle("bus", {{"s4", kDay + 10h + 16min}}, sent);
  };
  auto const back = [](date::sys_seconds const sent) {
    return by_vehicle("bus",
                      {{"s2", kDay + 10h + 20min},
                       {"s3", kDay + 10h + 25min},
                       {"s4", kDay + 10h + 30min}},
                      sent);
  };
  auto const c1 = f.run(t - 1min,
                        by_vehicle("bus",
                                   {{"s3", kDay + 10h + 11min},
                                    {"s4", kDay + 10h + 16min}},
                                   t - 1min),
                        nullptr);

  // Both are older than the report from a clock that runs ahead.
  auto const ahead = f.run(t, at_s4(t + 1min), &c1);
  auto const older = f.run(t + 15s, back(t + 15s), &ahead);
  auto const older2 = f.run(t + 45s, back(t + 45s), &older);
  EXPECT_EQ("10:11", f.time(older2, kT1, 2U, kArr));

  // The report from before the wait, read again, does not end it.
  auto const c2 = f.run(t, at_s4(t), &c1);
  auto const c3 = f.run(t + 20s, back(t + 20s), &c2);
  auto const c4 = f.run(t + 40s, at_s4(t), &c3);
  EXPECT_EQ("10:11", f.time(c4, kT1, 2U, kArr));
  auto const c5 = f.run(t + 55s, back(t + 55s), &c4);
  EXPECT_EQ("10:25", f.time(c5, kT1, 2U, kArr));

  // A time far in the future is wrong and does not hold up later reports.
  auto const w3 = f.run(t + 20s, back(t + 18min), &c2);
  auto const w4 = f.run(t + 40s, back(t + 40s), &w3);
  EXPECT_EQ("10:11", f.time(w4, kT1, 2U, kArr));
  auto const w5 = f.run(t + 75s, back(t + 75s), &w4);
  EXPECT_EQ("10:25", f.time(w5, kT1, 2U, kArr));
  auto const x2 = f.run(t, at_s4(t + 18min), &c1);
  auto const x3 = f.run(t + 20s, back(t + 20s), &x2);
  auto const x4 = f.run(t + 55s, back(t + 55s), &x3);
  EXPECT_EQ("10:25", f.time(x4, kT1, 2U, kArr));
}

// Without a timestamp, a report read again looks the same as a new one.
TEST(passed_stops, report_without_timestamp_does_not_move_vehicle_back) {
  auto f = fixture{"test/passed_stops_no_timestamp"};
  auto const back = [](std::optional<date::sys_seconds> const sent) {
    auto msg = by_vehicle("bus",
                          {{"s2", kDay + 10h + 20min},
                           {"s3", kDay + 10h + 25min},
                           {"s4", kDay + 10h + 30min}},
                          sent.value_or(kDay));
    if (!sent.has_value()) {
      msg.mutable_header()->clear_timestamp();
      msg.mutable_entity(0)->mutable_trip_update()->clear_timestamp();
    }
    return msg;
  };
  auto const c1 = f.run(kDay + 10h + 11min,
                        by_vehicle("bus",
                                   {{"s3", kDay + 10h + 11min},
                                    {"s4", kDay + 10h + 16min}},
                                   kDay + 10h + 11min),
                        nullptr);
  auto const c2 = f.run(
      kDay + 10h + 12min,
      by_vehicle("bus", {{"s4", kDay + 10h + 16min}}, kDay + 10h + 12min), &c1);
  auto const c3 = f.run(kDay + 10h + 13min, back(std::nullopt), &c2);
  auto const c4 = f.run(kDay + 10h + 14min, back(std::nullopt), &c3);
  EXPECT_EQ("10:11", f.time(c4, kT1, 2U, kArr));

  // Nor does it end a wait that reports with a timestamp began.
  auto const c5 = f.run(kDay + 10h + 15min, back(kDay + 10h + 15min), &c4);
  auto const c6 = f.run(kDay + 10h + 16min, back(std::nullopt), &c5);
  EXPECT_EQ("10:11", f.time(c6, kT1, 2U, kArr));
  auto const c7 = f.run(kDay + 10h + 17min, back(kDay + 10h + 17min), &c6);
  EXPECT_EQ("10:25", f.time(c7, kT1, 2U, kArr));
}

// Feeds with a stop_sequence have the same noise: an earlier stop, by sequence
// or by a stop_id nigiri prefers to the sequence, has to be confirmed, too.
TEST(passed_stops, sequence_does_not_move_vehicle_back_at_once) {
  auto f = fixture{"test/passed_stops_sequence_back"};
  for (auto const sequence : {2U, 4U}) {
    auto const back = [&](date::sys_seconds const now) {
      return feed("T1", "10:00:00",
                  {{.seq_ = sequence, .stop_id_ = "s2", .delay_ = 900}}, now);
    };
    auto const c1 = f.run(kDay + 10h + 11min,
                          feed("T1", "10:00:00",
                               {{.seq_ = 3U, .stop_id_ = "s3", .delay_ = 60}},
                               kDay + 10h + 11min),
                          nullptr);
    auto const c2 = f.run(kDay + 10h + 12min,
                          feed("T1", "10:00:00",
                               {{.seq_ = 4U, .stop_id_ = "s4", .delay_ = 60}},
                               kDay + 10h + 12min),
                          &c1);
    auto const c3 =
        f.run(kDay + 10h + 12min + 20s, back(kDay + 10h + 12min + 20s), &c2);
    EXPECT_EQ("10:11", f.time(c3, kT1, 2U, kArr)) << sequence;

    auto const c4 = f.run(kDay + 10h + 13min, back(kDay + 10h + 13min), &c3);
    EXPECT_EQ("10:25", f.time(c4, kT1, 2U, kArr)) << sequence;
  }
}

// The position is the first stop nigiri applies: also one it only finds by its
// stop_id, and not an update for a stop that is not on the trip.
TEST(passed_stops, position_is_the_first_stop_nigiri_applies) {
  auto f = fixture{"test/passed_stops_matching"};
  auto const c1 = f.run(kDay + 10h + 4min,
                        feed("T1", "10:00:00",
                             {{.seq_ = 1U, .stop_id_ = "s1", .delay_ = 120}},
                             kDay + 10h + 4min),
                        nullptr);
  auto const at_s3 =
      std::vector<stop_update>{{.stop_id_ = "elsewhere", .delay_ = 0},
                               {.seq_ = 30U, .stop_id_ = "s3", .delay_ = 180}};
  auto const c2 = f.run(kDay + 10h + 8min,
                        feed("T1", "10:00:00", at_s3, kDay + 10h + 8min), &c1);
  EXPECT_EQ("10:07", f.time(c2, kT1, 1U, kArr));
  EXPECT_EQ("10:13", f.time(c2, kT1, 2U, kArr));

  // So it also supersedes an earlier update of the same cycle.
  auto both = feed("T1", "10:00:00",
                   {{.seq_ = 4U, .stop_id_ = "s4", .delay_ = 180}},
                   kDay + 10h + 8min);
  *both.add_entity() =
      feed("T1", "10:00:00", at_s3, kDay + 10h + 8min).entity(0);
  auto const c3 = f.run(kDay + 10h + 8min, both, &c1);
  EXPECT_EQ("10:13", f.time(c3, kT1, 2U, kArr));
  EXPECT_EQ(nullptr, c3.store_.find(f.transport(c3, kT1), 2U, kArr));
}

// A stop_id the trip visits twice says nothing next to an unknown sequence.
TEST(passed_stops, repeated_stop_id_needs_its_sequence) {
  auto gtfs = std::string{kGtfs};
  auto const old = std::string{"T1,10:10:00,10:10:00,s3,3"};
  gtfs.replace(gtfs.find(old), old.size(), "T1,10:10:00,10:10:00,s1,3");
  auto f = fixture{"test/passed-stops-loop-sequence", gtfs};
  auto const c1 =
      f.run(kDay + 10h + 1min,
            feed("T1", "10:00:00",
                 {{.seq_ = 30U, .stop_id_ = "s1", .delay_ = 60},
                  {.seq_ = 2U, .stop_id_ = "s2", .delay_ = 60}},
                 kDay + 10h + 1min),
            nullptr);
  ASSERT_EQ(1U, c1.store_.first_covered_.size());
  EXPECT_EQ(1U, c1.store_.first_covered_.begin()->second);
}

// Two updates for one trip in a cycle: the one before the last, which puts the
// vehicle back, does not count.
TEST(passed_stops, superseded_report_does_not_move_vehicle_back) {
  auto f = fixture{"test/passed_stops_superseded_report"};
  auto const at_s4 = [](date::sys_seconds const now) {
    return by_vehicle("", {{"s4", kDay + 10h + 16min}}, now);
  };
  auto const back = [](date::sys_seconds const now) {
    return by_vehicle("",
                      {{"s2", kDay + 10h + 20min},
                       {"s3", kDay + 10h + 25min},
                       {"s4", kDay + 10h + 30min}},
                      now);
  };
  auto const c1 = f.run(kDay + 10h + 11min,
                        by_vehicle("",
                                   {{"s3", kDay + 10h + 11min},
                                    {"s4", kDay + 10h + 16min}},
                                   kDay + 10h + 11min),
                        nullptr);
  auto const c2 = f.run(kDay + 10h + 12min, at_s4(kDay + 10h + 12min), &c1);

  auto both = back(kDay + 10h + 12min + 20s);
  auto last = at_s4(kDay + 10h + 12min + 20s);
  last.mutable_entity(0)->set_id("last");
  *both.add_entity() = last.entity(0);
  auto const c3 = f.run(kDay + 10h + 12min + 20s, both, &c2);
  EXPECT_TRUE(c3.store_.behind_since_.empty());

  auto const c4 = f.run(kDay + 10h + 13min, back(kDay + 10h + 13min), &c3);
  EXPECT_EQ("10:11", f.time(c4, kT1, 2U, kArr));
}

// An update without a vehicle does not hide that the next one is another.
TEST(passed_stops, stand_in_after_update_without_vehicle) {
  auto f = fixture{"test/passed_stops_vehicle_gap"};
  auto const at_s4 = std::vector<std::pair<std::string, date::sys_seconds>>{
      {"s4", kDay + 10h + 15min}};
  auto const c1 = f.run(kDay + 10h + 11min,
                        by_vehicle("own", at_s4, kDay + 10h + 11min), nullptr);
  auto unnamed = by_vehicle("own", at_s4, kDay + 10h + 12min);
  unnamed.mutable_entity(0)->mutable_trip_update()->clear_vehicle();
  auto const c2 = f.run(kDay + 10h + 12min, unnamed, &c1);
  auto const c3 =
      f.run(kDay + 10h + 13min,
            by_vehicle("stand-in",
                       {{"s3", kDay + 10h + 14min}, {"s4", kDay + 10h + 19min}},
                       kDay + 10h + 13min),
            &c2);
  EXPECT_EQ("10:14", f.time(c3, kT1, 2U, kArr));
  EXPECT_EQ("10:19", f.time(c3, kT1, 3U, kArr));
}

// A vehicle held at a stop was reported past it once: the stop is not passed as
// long as the feed keeps listing it, however soon it is to leave.
TEST(passed_stops, vehicle_held_at_a_stop_returns_to_it) {
  auto f = fixture{"test/passed_stops_held_at_stop"};
  auto const at_s2 = [](date::sys_seconds const now) {
    return by_vehicle("bus",
                      {{"s2", now + 20s},
                       {"s3", kDay + 10h + 15min},
                       {"s4", kDay + 10h + 20min}},
                      now);
  };
  auto const c1 = f.run(kDay + 10h + 6min, at_s2(kDay + 10h + 6min), nullptr);
  auto const c2 =
      f.run(kDay + 10h + 6min + 20s,
            by_vehicle("bus",
                       {{"s3", kDay + 10h + 12min}, {"s4", kDay + 10h + 17min}},
                       kDay + 10h + 6min + 20s),
            &c1);
  auto const c3 =
      f.run(kDay + 10h + 6min + 40s, at_s2(kDay + 10h + 6min + 40s), &c2);
  EXPECT_EQ("10:06", f.time(c3, kT1, 1U, kArr));
  auto const c4 = f.run(kDay + 10h + 9min, at_s2(kDay + 10h + 9min), &c3);
  EXPECT_EQ("10:09", f.time(c4, kT1, 1U, kArr));
  EXPECT_TRUE(c4.store_.events_.empty());
}

// GPS noise around a stop: the feed lists the stop just passed once more.
TEST(passed_stops, noisy_vehicle_does_not_move_back) {
  auto f = fixture{"test/passed_stops_noisy_vehicle"};
  auto const c1 = f.run(kDay + 10h + 6min,
                        by_vehicle("bus",
                                   {{"s2", kDay + 10h + 7min},
                                    {"s3", kDay + 10h + 12min},
                                    {"s4", kDay + 10h + 17min}},
                                   kDay + 10h + 6min),
                        nullptr);
  auto const c2 =
      f.run(kDay + 10h + 8min,
            by_vehicle("bus",
                       {{"s3", kDay + 10h + 12min}, {"s4", kDay + 10h + 17min}},
                       kDay + 10h + 8min),
            &c1);
  EXPECT_EQ("10:07", f.time(c2, kT1, 1U, kArr));
  auto const c3 = f.run(kDay + 10h + 9min,
                        by_vehicle("bus",
                                   {{"s2", kDay + 10h + 10min},
                                    {"s3", kDay + 10h + 13min},
                                    {"s4", kDay + 10h + 18min}},
                                   kDay + 10h + 9min),
                        &c2);
  EXPECT_EQ("10:07", f.time(c3, kT1, 1U, kArr));
  EXPECT_EQ("10:13", f.time(c3, kT1, 2U, kArr));
}
