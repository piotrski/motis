#include "motis/endpoints/stop_times.h"
#include "gtest/gtest.h"

#include <chrono>
#include <sstream>

#include "boost/asio/co_spawn.hpp"
#include "boost/asio/detached.hpp"
#include "boost/json.hpp"

#include "net/bad_request_exception.h"
#include "net/not_found_exception.h"

#ifdef NO_DATA
#undef NO_DATA
#endif
#include "gtfsrt/gtfs-realtime.pb.h"

#include "utl/init_from.h"

#include "nigiri/rt/frun.h"
#include "nigiri/rt/gtfsrt_update.h"

#include "motis-api/motis-api.h"
#include "motis/config.h"
#include "motis/data.h"
#include "motis/elevators/elevators.h"
#include "motis/elevators/parse_fasta.h"
#include "motis/endpoints/routing.h"
#include "motis/gbfs/update.h"
#include "motis/import.h"
#include "motis/tag_lookup.h"
#include "motis/timetable/time_conv.h"

#include "../util.h"

namespace json = boost::json;
using namespace std::string_view_literals;
using namespace motis;
using namespace date;
using namespace std::chrono_literals;
using namespace test;
namespace n = nigiri;

constexpr auto const kGTFS = R"(
# agency.txt
agency_id,agency_name,agency_url,agency_timezone
DB,Deutsche Bahn,https://deutschebahn.com,Europe/Berlin

# stops.txt
stop_id,stop_name,stop_lat,stop_lon,location_type,parent_station,platform_code
DA,DA Hbf,49.87260,8.63085,1,,
DA_3,DA Hbf,49.87355,8.63003,0,DA,3
DA_10,DA Hbf,49.87336,8.62926,0,DA,10
FFM,FFM Hbf,50.10701,8.66341,1,,
FFM_101,FFM Hbf,50.10739,8.66333,0,FFM,101
FFM_10,FFM Hbf,50.10593,8.66118,0,FFM,10
FFM_12,FFM Hbf,50.10658,8.66178,0,FFM,12
de:6412:10:6:1,FFM Hbf U-Bahn,50.107577,8.6638173,0,,U4
LANGEN,Langen,49.99359,8.65677,1,,1
FFM_HAUPT,FFM Hauptwache,50.11403,8.67835,1,,
FFM_HAUPT_U,Hauptwache U1/U2/U3/U8,50.11385,8.67912,0,FFM_HAUPT,
FFM_HAUPT_S,FFM Hauptwache S,50.11404,8.67824,0,FFM_HAUPT,

# routes.txt
route_id,agency_id,route_short_name,route_long_name,route_desc,route_type
S3,DB,S3,,,109
U4,DB,U4,,,402
ICE,DB,ICE,,,101

# trips.txt
route_id,service_id,trip_id,trip_headsign,block_id
S3,S1,S3,,block_1
U4,S1,U4,,block_1
ICE,S1,ICE,,

# stop_times.txt
trip_id,arrival_time,departure_time,stop_id,stop_sequence,pickup_type,drop_off_type
U4,01:05:00,01:05:00,de:6412:10:6:1,0,0,0
U4,01:15:00,01:15:00,FFM_101,1,0,0
S3,01:15:00,01:15:00,FFM_101,1,0,0
S3,01:20:00,01:20:00,FFM_10,2,0,0
ICE,00:35:00,00:35:00,DA_10,0,0,0
ICE,00:45:00,00:45:00,FFM_10,1,0,0

# calendar_dates.txt
service_id,date,exception_type
S1,20190501,1
)";

TEST(motis, stop_times) {
  auto ec = std::error_code{};
  std::filesystem::remove_all("test/data", ec);

  auto const c = config{.timetable_ = config::timetable{
                            .first_day_ = "2019-05-01",
                            .num_days_ = 2,
                            .datasets_ = {{"test", {.path_ = kGTFS}}}}};
  import(c, "test/data");
  auto d = data{"test/data", c};
  d.init_rtt(date::sys_days{2019_y / May / 1});

  auto const stats =
      n::rt::gtfsrt_update_msg(
          *d.tt_, *d.rt_->rtt_, n::source_idx_t{0}, "test",
          to_feed_msg({trip_update{
                           .trip_ = {.trip_id_ = "ICE",
                                     .start_time_ = {"00:35:00"},
                                     .date_ = {"20190501"}},
                           .stop_updates_ = {{.stop_id_ = "FFM_12",
                                              .seq_ = std::optional{1U},
                                              .ev_type_ = n::event_type::kArr,
                                              .delay_minutes_ = 10,
                                              .stop_assignment_ = "FFM_12"}}},
                       alert{
                           .header_ = "Yeah",
                           .description_ = "Yeah!!",
                           .entities_ = {{.trip_ =
                                              {
                                                  {.trip_id_ = "ICE",
                                                   .start_time_ = {"00:35:00"},
                                                   .date_ = {"20190501"}},
                                              },
                                          .stop_id_ = "DA"}}},
                       alert{.header_ = "Hello",
                             .description_ = "World",
                             .entities_ =
                                 {{.trip_ = {{.trip_id_ = "ICE",
                                              .start_time_ = {"00:35:00"},
                                              .date_ = {"20190501"}}}}}}},
                      date::sys_days{2019_y / May / 1} + 9h));
  EXPECT_EQ(1U, stats.total_entities_success_);
  EXPECT_EQ(2U, stats.alert_total_resolve_success_);

  auto const stop_times = utl::init_from<ep::stop_times>(d).value();
  EXPECT_EQ(d.rt_->rtt_.get(), stop_times.rt_->rtt_.get());

  {
    auto const res = stop_times(
        "/api/v5/stoptimes?stopId=test_FFM_10"
        "&time=2019-04-30T23:30:00.000Z"
        "&arriveBy=true"
        "&n=3"
        "&language=de"
        "&fetchStops=true");

    auto const format_time = [&](auto&& t, char const* fmt = "%F %H:%M") {
      return date::format(fmt, *t);
    };

    EXPECT_EQ("test_FFM_10", res.place_.stopId_);
    EXPECT_EQ(3, res.stopTimes_.size());

    auto const& ice = res.stopTimes_[0];
    EXPECT_EQ(api::ModeEnum::HIGHSPEED_RAIL, ice.mode_);
    EXPECT_EQ("20190501_00:35_test_ICE", ice.tripId_);
    ASSERT_TRUE(ice.tripFrom_.has_value());
    ASSERT_TRUE(ice.tripTo_.has_value());
    EXPECT_EQ("test_DA_10", ice.tripFrom_->stopId_);
    EXPECT_EQ("test_FFM_12", ice.tripTo_->stopId_);
    EXPECT_TRUE(ice.source_.has_value());
    EXPECT_EQ("ICE", ice.displayName_);
    EXPECT_EQ("FFM Hbf", ice.headsign_);
    EXPECT_EQ("test_ICE", ice.routeId_);
    EXPECT_EQ("2019-04-30 22:55", format_time(ice.place_.arrival_.value()));
    EXPECT_EQ("2019-04-30 22:45",
              format_time(ice.place_.scheduledArrival_.value()));
    EXPECT_EQ(true, ice.realTime_);
    EXPECT_EQ(1, ice.previousStops_->size());
    EXPECT_EQ(1, ice.place_.alerts_->size());

    auto const& sbahn = res.stopTimes_[2];
    EXPECT_EQ(
        api::ModeEnum::SUBWAY,
        sbahn.mode_);  // mode can't change with block_id so sticks from U4
    EXPECT_EQ("20190501_01:15_test_S3", sbahn.tripId_);
    ASSERT_TRUE(sbahn.tripFrom_.has_value());
    ASSERT_TRUE(sbahn.tripTo_.has_value());
    EXPECT_EQ("test_FFM_101", sbahn.tripFrom_->stopId_);
    EXPECT_EQ("test_FFM_10", sbahn.tripTo_->stopId_);
    EXPECT_EQ("S3", sbahn.displayName_);
    EXPECT_EQ("FFM Hbf", sbahn.headsign_);
    EXPECT_EQ("test_S3", sbahn.routeId_);
    EXPECT_EQ("2019-04-30 23:20", format_time(sbahn.place_.arrival_.value()));
    EXPECT_EQ("2019-04-30 23:20",
              format_time(sbahn.place_.scheduledArrival_.value()));
    EXPECT_EQ(false, sbahn.realTime_);
    EXPECT_EQ(2, sbahn.previousStops_->size());
    EXPECT_FALSE(res.predictionDebug_.has_value());
    for (auto const& stop_time : res.stopTimes_) {
      EXPECT_FALSE(stop_time.selectedPrediction_.has_value());
    }

    auto const compact = stop_times(
        "/api/v5/stoptimes?stopId=test_FFM_10"
        "&time=2019-04-30T23:30:00.000Z"
        "&arriveBy=true"
        "&n=3"
        "&language=de"
        "&fetchStops=true"
        "&compact=true");
    EXPECT_EQ(res.place_, compact.place_);
    EXPECT_EQ(res.previousPageCursor_, compact.previousPageCursor_);
    EXPECT_EQ(res.nextPageCursor_, compact.nextPageCursor_);
    ASSERT_EQ(res.stopTimes_.size(), compact.stopTimes_.size());
    for (auto i = 0U; i != res.stopTimes_.size(); ++i) {
      auto expected = res.stopTimes_[i];
      expected.tripFrom_.reset();
      expected.tripTo_.reset();
      expected.source_.reset();
      EXPECT_EQ(expected, compact.stopTimes_[i]);
    }
    auto const compact_json =
        json::value_from(compact.stopTimes_.front()).as_object();
    EXPECT_FALSE(compact_json.contains("tripFrom"));
    EXPECT_FALSE(compact_json.contains("tripTo"));
    EXPECT_FALSE(compact_json.contains("source"));
    auto const full_json = json::value_from(res.stopTimes_.front()).as_object();
    EXPECT_TRUE(full_json.contains("tripFrom"));
    EXPECT_TRUE(full_json.contains("tripTo"));
    EXPECT_TRUE(full_json.contains("source"));

    auto const [ice_run, _] =
        d.tags_->get_trip(*d.tt_, d.rt_->rtt_.get(), ice.tripId_);
    auto const ice_frun = n::rt::frun{*d.tt_, d.rt_->rtt_.get(), ice_run};
    auto const scheduled =
        std::chrono::duration_cast<std::chrono::seconds>(
            static_cast<std::chrono::sys_seconds>(*ice.place_.scheduledArrival_)
                .time_since_epoch())
            .count();
    d.rt_->vehicle_prediction_diagnostics_ =
        vehicle_prediction_diagnostics_store::build(
            true,
            {{.transport_ = ice_frun.t_,
              .static_stop_sequence_ = 1U,
              .trip_id_ = ice.tripId_,
              .observed_at_seconds_ = scheduled,
              .scheduled_timestamp_seconds_ = scheduled,
              .provider_ =
                  prediction_candidate_diagnostic{
                      .source_ = vehicle_prediction_source::kProvider,
                      .predicted_timestamp_seconds_ = scheduled + 600,
                      .delay_seconds_ = 600},
              .gps_ =
                  prediction_candidate_diagnostic{
                      .source_ = vehicle_prediction_source::kGps,
                      .predicted_timestamp_seconds_ = scheduled + 420,
                      .delay_seconds_ = 420,
                      .confidence_ = 0.8},
              .effective_ = {.source_ = vehicle_prediction_source::kProvider,
                             .predicted_timestamp_seconds_ = scheduled + 600,
                             .delay_seconds_ = 600},
              .selected_source_ = vehicle_prediction_source::kGps,
              .selection_reason_ = vehicle_prediction_selection_reason::
                  kProviderProgressInconsistent,
              .latest_vehicle_observation_timestamp_seconds_ = scheduled - 15,
              .context_ = vehicle_prediction_context::kIncomingBlockLeg}},
            scheduled);

    auto const debug_res = stop_times(
        "/api/v5/stoptimes?stopId=test_FFM_10"
        "&time=2019-04-30T23:30:00.000Z"
        "&arriveBy=true"
        "&n=3"
        "&includePredictionComparison=true");
    ASSERT_TRUE(debug_res.predictionDebug_.has_value());
    ASSERT_EQ(1U, debug_res.predictionDebug_->size());
    auto const& debug = debug_res.predictionDebug_->front();
    EXPECT_EQ(0, debug.stopTimeIndex_);
    EXPECT_EQ(ice.tripId_, debug.tripId_);
    EXPECT_EQ(420, debug.gps_->delaySeconds_);
    EXPECT_EQ(600, debug.effective_.delaySeconds_);
    EXPECT_EQ(api::PredictionSourceEnum::GPS, debug.selectedSource_);
    EXPECT_EQ(api::PredictionContextEnum::INCOMING_BLOCK_LEG, debug.context_);
    EXPECT_EQ(scheduled - 15, debug.latestVehicleObservationTime_);

    d.rt_->vehicle_prediction_diagnostics_->entries_.front().effective_ = {
        .source_ = vehicle_prediction_source::kGps,
        .predicted_timestamp_seconds_ = scheduled + 421,
        .delay_seconds_ = 421,
        .confidence_ = 0.8,
        .reference_timestamp_seconds_ = scheduled - 30};
    auto const v6 = stop_times(
        "/api/v6/stoptimes?stopId=test_FFM_10"
        "&time=2019-04-30T23:30:00.000Z"
        "&arriveBy=true&n=3");
    ASSERT_EQ(3U, v6.stopTimes_.size());
    ASSERT_TRUE(v6.stopTimes_.front().selectedPrediction_.has_value());
    EXPECT_EQ(api::PredictionSourceEnum::GPS,
              v6.stopTimes_.front().selectedPrediction_->source_);
    EXPECT_EQ(421, v6.stopTimes_.front().selectedPrediction_->delaySeconds_);
    EXPECT_TRUE(
        v6.stopTimes_.front().selectedPrediction_->time_.ends_with(":52:01Z"));
    EXPECT_FALSE(v6.nextPageCursor_.contains('|'));
    auto const v6_compact = stop_times(
        "/api/v6/stoptimes?stopId=test_FFM_10"
        "&time=2019-04-30T23:30:00.000Z"
        "&arriveBy=true&n=3&compact=true");
    ASSERT_EQ(v6.stopTimes_.size(), v6_compact.stopTimes_.size());
    for (auto i = 0U; i != v6.stopTimes_.size(); ++i) {
      auto expected = v6.stopTimes_[i];
      expected.tripFrom_.reset();
      expected.tripTo_.reset();
      expected.source_.reset();
      EXPECT_EQ(expected, v6_compact.stopTimes_[i]);
    }
    auto const v6_next = stop_times(fmt::format(
        "/api/v6/stoptimes?stopId=test_FFM_10&arriveBy=true&n=3&pageCursor={}",
        v6.nextPageCursor_));
    EXPECT_TRUE(std::ranges::none_of(v6_next.stopTimes_, [&](auto const& x) {
      return x.tripId_ == v6.stopTimes_.back().tripId_;
    }));
    EXPECT_THROW(
        stop_times(
            "/api/v6/stoptimes?stopId=test_FFM_10&n=1&pageCursor="
            "eyJ2IjoxLCJkIjoiTCIsInQiOi05MjIzMzcyMDM2ODU0Nzc1ODA4LCJpIjoieCJ9"),
        net::bad_request_exception);
    EXPECT_THROW(
        stop_times(
            "/api/v6/stoptimes?stopId=test_FFM_10&n=1&pageCursor="
            "eyJ2IjoxLCJkIjoiRSIsInQiOjkyMjMzNzIwMzY4NTQ3NzU4MDcsImkiOiJ4In0"),
        net::bad_request_exception);
    EXPECT_THROW(
        stop_times(
            "/api/v6/stoptimes?stopId=test_FFM_10&direction=LATER"
            "&time=2019-04-30T23:30:00.000Z&window=9223372036854775807"),
        net::bad_request_exception);

    d.rt_->vehicle_prediction_diagnostics_ =
        vehicle_prediction_diagnostics_store::build(
            true,
            {{.transport_ = ice_frun.t_,
              .static_stop_sequence_ = 1U,
              .trip_id_ = ice.tripId_,
              .observed_at_seconds_ = scheduled,
              .scheduled_timestamp_seconds_ = scheduled,
              .effective_ = {.source_ = vehicle_prediction_source::kSchedule,
                             .predicted_timestamp_seconds_ = scheduled,
                             .delay_seconds_ = 0},
              .gps_estimation_rejection_ =
                  vehicle_prediction_rejection_reason::kInsufficientHistory}},
            scheduled);

    auto const rejected_res = stop_times(
        "/api/v5/stoptimes?stopId=test_FFM_10"
        "&time=2019-04-30T23:30:00.000Z"
        "&arriveBy=true"
        "&n=3"
        "&includePredictionComparison=true");
    ASSERT_TRUE(rejected_res.predictionDebug_.has_value());
    ASSERT_EQ(1U, rejected_res.predictionDebug_->size());
    auto const& rejected_debug = rejected_res.predictionDebug_->front();
    EXPECT_FALSE(rejected_debug.gps_.has_value());
    EXPECT_EQ(api::GpsEstimationRejectionReasonEnum::INSUFFICIENT_HISTORY,
              rejected_debug.gpsEstimationRejection_);

    auto const provider_fallback = stop_times(
        "/api/v6/stoptimes?stopId=test_FFM_10"
        "&time=2019-04-30T23:30:00.000Z"
        "&arriveBy=true&n=3");
    ASSERT_TRUE(
        provider_fallback.stopTimes_.front().selectedPrediction_.has_value());
    auto const& selected =
        *provider_fallback.stopTimes_.front().selectedPrediction_;
    EXPECT_EQ(api::PredictionSourceEnum::PROVIDER, selected.source_);
    EXPECT_EQ(600, selected.delaySeconds_);
    EXPECT_TRUE(selected.time_.ends_with(":55:00Z"));

    auto const first_page = stop_times(
        "/api/v6/stoptimes?stopId=test_FFM_10"
        "&time=2019-04-30T22:54:00.000Z&arriveBy=true&direction=LATER&n=1");
    ASSERT_EQ(1U, first_page.stopTimes_.size());
    EXPECT_EQ(ice.tripId_, first_page.stopTimes_.front().tripId_);
    auto const second_page = stop_times(fmt::format(
        "/api/v6/stoptimes?stopId=test_FFM_10&arriveBy=true&n=1&pageCursor={}",
        first_page.nextPageCursor_));
    ASSERT_EQ(1U, second_page.stopTimes_.size());
    EXPECT_NE(ice.tripId_, second_page.stopTimes_.front().tripId_);

    auto const legacy_first_page = stop_times(
        "/api/v5/stoptimes?stopId=test_FFM_10"
        "&time=2019-04-30T22:54:00.000Z&arriveBy=true&direction=LATER&n=1");
    ASSERT_EQ(1U, legacy_first_page.stopTimes_.size());
    auto legacy_next_cursor = legacy_first_page.nextPageCursor_;
    legacy_next_cursor.replace(legacy_next_cursor.find('|'), 1U, "%7C");
    auto const legacy_second_page = stop_times(fmt::format(
        "/api/v5/stoptimes?stopId=test_FFM_10&arriveBy=true&n=1&pageCursor={}",
        legacy_next_cursor));
    ASSERT_EQ(1U, legacy_second_page.stopTimes_.size());
    EXPECT_NE(legacy_first_page.stopTimes_.front().tripId_,
              legacy_second_page.stopTimes_.front().tripId_);

    d.rt_->vehicle_prediction_diagnostics_ =
        vehicle_prediction_diagnostics_store::build(
            true,
            {{.transport_ = ice_frun.t_,
              .static_stop_sequence_ = 1U,
              .event_type_ = vehicle_prediction_event_type::kArrival,
              .trip_id_ = ice.tripId_,
              .observed_at_seconds_ = scheduled,
              .scheduled_timestamp_seconds_ = scheduled,
              .effective_ = {.source_ = vehicle_prediction_source::kGps,
                             .predicted_timestamp_seconds_ = scheduled + 625,
                             .delay_seconds_ = 625},
              .selected_source_ = vehicle_prediction_source::kGps,
              .selection_reason_ =
                  vehicle_prediction_selection_reason::kGpsOnly}},
            scheduled);
    auto const exact_boundary = stop_times(
        "/api/v6/stoptimes?stopId=test_FFM_10"
        "&time=2019-04-30T22:55:20.000Z&arriveBy=true&direction=LATER&n=1");
    ASSERT_EQ(1U, exact_boundary.stopTimes_.size());
    EXPECT_EQ(ice.tripId_, exact_boundary.stopTimes_.front().tripId_);

    auto const exact_window = stop_times(
        "/api/v6/stoptimes?stopId=test_FFM_10"
        "&time=2019-04-30T22:55:20.000Z&arriveBy=true&direction=LATER"
        "&window=30");
    ASSERT_EQ(1U, exact_window.stopTimes_.size());
    EXPECT_EQ(ice.tripId_, exact_window.stopTimes_.front().tripId_);

    auto const outside_exact_window = stop_times(
        "/api/v6/stoptimes?stopId=test_FFM_10"
        "&time=2019-04-30T22:55:00.000Z&arriveBy=true&direction=LATER"
        "&window=20");
    EXPECT_TRUE(std::ranges::none_of(outside_exact_window.stopTimes_,
                                     [&](auto const& stop_time) {
                                       return stop_time.tripId_ == ice.tripId_;
                                     }));
  }

  {
    // same test with alerts off
    auto const res2 = stop_times(
        "/api/v5/stoptimes?stopId=test_FFM_10"
        "&time=2019-04-30T23:30:00.000Z"
        "&arriveBy=true"
        "&n=3"
        "&language=de"
        "&fetchStops=true"
        "&withAlerts=false");
    EXPECT_EQ(3, res2.stopTimes_.size());
    for (auto const& stopTime : res2.stopTimes_) {
      EXPECT_FALSE(stopTime.place_.alerts_.has_value());
    }
  }

  {
    // center-only query, radius is required
    auto const res = stop_times(
        "/api/v5/stoptimes?center=50.10593,8.66118"
        "&radius=250"
        "&time=2019-04-30T23:30:00.000Z"
        "&arriveBy=true"
        "&n=3"
        "&language=de"
        "&fetchStops=true");

    EXPECT_EQ("center", res.place_.name_);
    EXPECT_FALSE(res.place_.stopId_.has_value());
    EXPECT_FALSE(res.stopTimes_.empty());
  }

  {
    // invalid stopId without center
    EXPECT_THROW(stop_times("/api/v5/stoptimes?stopId=test_SOMETHING_RANDOM"
                            "&time=2019-04-30T23:30:00.000Z"
                            "&arriveBy=true"
                            "&n=3"),
                 net::not_found_exception);
  }

  {
    // invalid stopId should fall back to center
    auto const res = stop_times(
        "/api/v5/stoptimes?stopId=test_SOMETHING_RANDOM"
        "&center=50.10593,8.66118"
        "&radius=250"
        "&time=2019-04-30T23:30:00.000Z"
        "&arriveBy=true"
        "&n=3"
        "&language=de");

    EXPECT_EQ("center", res.place_.name_);
    EXPECT_FALSE(res.place_.stopId_.has_value());
    EXPECT_FALSE(res.stopTimes_.empty());
  }

  {
    // stoptimes in radius = r
    auto const r = 110.0;
    auto const center = geo::latlng{50.10563, 8.66218};
    auto const res =
        stop_times(std::format("/api/v5/stoptimes?center={},{}"
                               "&radius={}"
                               "&exactRadius=true"
                               "&time=2019-04-30T23:30:00.000Z"
                               "&arriveBy=true"
                               "&n=200"
                               "&language=de"
                               "&fetchStops=true",
                               center.lat_, center.lng_, r));
    EXPECT_FALSE(res.stopTimes_.empty());
    for (auto const& v : res.stopTimes_) {
      auto const dist =
          geo::distance(center, geo::latlng{v.place_.lat_, v.place_.lon_});
      EXPECT_LE(dist, r);
    }
  }

  {
    // neither stopId nor center -> panic
    EXPECT_THROW(stop_times("/api/v5/stoptimes?time=2019-04-30T23:30:00.000Z"
                            "&arriveBy=true"
                            "&n=3"),
                 net::bad_request_exception);
  }

  {
    // center without stopId requires radius
    EXPECT_THROW(stop_times("/api/v5/stoptimes?center=50.10593,8.66118"
                            "&time=2019-04-30T23:30:00.000Z"
                            "&arriveBy=true"
                            "&n=3"),
                 net::bad_request_exception);
  }

  {
    // window query LATER
    auto const res = stop_times(
        "/api/v5/stoptimes?stopId=test_FFM_101"
        "&time=2019-04-30T23:00:00.000Z"
        "&arriveBy=true"
        "&direction=LATER"
        "&window=1800"
        "&language=de");

    auto const format_time = [&](auto&& t, char const* fmt = "%F %H:%M") {
      return date::format(fmt, *t);
    };

    EXPECT_EQ(2, res.stopTimes_.size());  // n is ignored if window is set
    for (auto const& stop_time : res.stopTimes_) {
      auto const arr = format_time(stop_time.place_.arrival_.value());
      std::cout << "arr: " << arr << std::endl;
      EXPECT_GE(arr, "2019-04-30 23:00");
      EXPECT_LE(arr, "2019-04-30 23:30");
    }
    EXPECT_FALSE(res.previousPageCursor_.empty());
    EXPECT_FALSE(res.nextPageCursor_.empty());
  }
  {
    // window query EARLIER
    auto const res = stop_times(
        "/api/v5/stoptimes?stopId=test_FFM_101"
        "&time=2019-04-30T23:15:00.000Z"
        "&arriveBy=true"
        "&direction=EARLIER"
        "&window=1800"
        "&language=de");

    auto const format_time = [&](auto&& t, char const* fmt = "%F %H:%M") {
      return date::format(fmt, *t);
    };

    for (auto const& stop_time : res.stopTimes_) {
      auto const arr = format_time(stop_time.place_.arrival_.value());
      std::cout << "arr E: " << arr << std::endl;
      EXPECT_GE(arr, "2019-04-30 22:45");
      EXPECT_LE(arr, "2019-04-30 23:15");
    }
  }
  {
    // A v6 count extends a smaller window until the requested count is met.
    auto const res = stop_times(
        "/api/v6/stoptimes?stopId=test_FFM_101"
        "&time=2019-04-30T23:15:00.000Z"
        "&arriveBy=true"
        "&direction=LATER"
        "&window=60"
        "&n=2"
        "&language=de");

    auto const format_time = [&](auto&& t, char const* fmt = "%F %H:%M") {
      return date::format(fmt, *t);
    };

    EXPECT_GT(res.stopTimes_.size(), 1);
    for (auto const& stop_time : res.stopTimes_) {
      auto const arr = format_time(stop_time.place_.arrival_.value());
      std::cout << "arr E2: " << arr << std::endl;
    }
  }

  {
    auto const at_track = [&](std::string_view const track,
                              std::string_view const n) {
      return stop_times(
          std::format("/api/v6/stoptimes?stopId=test_FFM_10"
                      "&time=2019-04-30T23:30:00.000Z"
                      "&arriveBy=true"
                      "&n={}"
                      "{}",
                      n, track));
    };
    auto const trips = [](api::stoptimes_response const& res,
                          std::optional<std::string_view> const track) {
      auto ids = std::vector<std::string>{};
      for (auto const& x : res.stopTimes_) {
        if (!track.has_value() || x.place_.track_ == *track) {
          ids.emplace_back(x.tripId_);
        }
      }
      return ids;
    };

    auto const every_track = at_track("", "50");
    for (auto const track : {"10"sv, "12"sv, "101"sv}) {
      auto const filtered = at_track(std::format("&track={}", track), "50");
      EXPECT_FALSE(filtered.stopTimes_.empty());
      EXPECT_EQ(trips(every_track, track), trips(filtered, std::nullopt));
    }

    auto const unfiltered_first = at_track("", "1");
    ASSERT_EQ(1, unfiltered_first.stopTimes_.size());
    EXPECT_EQ("10", unfiltered_first.stopTimes_[0].place_.track_);
    auto const first_only = at_track("&track=12", "1");
    ASSERT_EQ(1, first_only.stopTimes_.size());
    EXPECT_EQ("12", first_only.stopTimes_[0].place_.track_);

    EXPECT_EQ(1, at_track("&track=%2012%20", "50").stopTimes_.size());
    EXPECT_TRUE(at_track("&track=99", "50").stopTimes_.empty());
    EXPECT_TRUE(at_track("&track=99&radius=0&exactRadius=true", "1")
                    .stopTimes_.empty());
    EXPECT_EQ(every_track.stopTimes_.size(),
              at_track("&track=%20", "50").stopTimes_.size());
  }

  {
    auto const u4 = [&](std::string_view const track) {
      return stop_times(
                 std::format("/api/v6/stoptimes?stopId=test_de:6412:10:6:1"
                             "&time=2019-04-30T22:00:00.000Z"
                             "&n=50"
                             "&track={}",
                             track))
          .stopTimes_.size();
    };
    EXPECT_EQ(1, u4("U4"));
    EXPECT_EQ(1, u4("u4"));
  }

  {
    auto const exact_platform = stop_times(
        "/api/v5/stoptimes?stopId=test_FFM_12"
        "&time=2019-04-30T23:30:00.000Z"
        "&arriveBy=true"
        "&n=3"
        "&radius=0"
        "&exactRadius=true");

    ASSERT_EQ("test_FFM_12", exact_platform.place_.stopId_);
    ASSERT_EQ(1, exact_platform.stopTimes_.size());
    EXPECT_EQ("test_FFM_12", exact_platform.stopTimes_[0].place_.stopId_);
    EXPECT_EQ("20190501_00:35_test_ICE", exact_platform.stopTimes_[0].tripId_);

    auto const exact_platform_on_track = [&](std::string_view const track) {
      return stop_times(
          std::format("/api/v5/stoptimes?stopId=test_FFM_12"
                      "&time=2019-04-30T23:30:00.000Z"
                      "&arriveBy=true"
                      "&n=3"
                      "&radius=0"
                      "&exactRadius=true"
                      "&track={}",
                      track));
    };
    EXPECT_EQ(exact_platform.stopTimes_,
              exact_platform_on_track("12").stopTimes_);
    EXPECT_TRUE(exact_platform_on_track("10").stopTimes_.empty());
  }
}
