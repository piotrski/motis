#include "gtest/gtest.h"

#include <vector>

#include "motis/rt/vehicle_prediction_diagnostics_builder.h"

namespace motis {
namespace {

constexpr auto kNow = std::int64_t{10'000};

nigiri::transport transport(unsigned const idx) {
  return {nigiri::transport_idx_t{idx}, nigiri::day_idx_t{0U}};
}

vehicle_stop_prediction prediction(unsigned const stop,
                                   std::int64_t const scheduled,
                                   std::int64_t const delay) {
  return {.static_stop_sequence_ = stop,
          .event_type_ = vehicle_prediction_event_type::kArrival,
          .scheduled_timestamp_seconds_ = scheduled,
          .predicted_timestamp_seconds_ = scheduled + delay,
          .delay_seconds_ = delay};
}

vehicle_prediction_cycle_result candidate(unsigned const idx) {
  auto c = vehicle_prediction_cycle_result{};
  c.trip_id_ = "trip-" + std::to_string(idx);
  c.mode_ = nigiri::clasz::kBus;
  c.batch_.transport_ = transport(idx);
  return c;
}

// One candidate of each kind the builder reports:
//  1: provider data only,
//  2: GPS estimation rejected, no provider data,
//  3: GPS selected and applied, provider data for stop 1 and stop 3,
//     GPS for stops 1 and 2,
//  4: GPS selected but its overlay was not applied, no provider data.
struct cycle {
  cycle() {
    auto provider_only = candidate(1U);
    provider_only.provider_predictions_ = {prediction(1U, 1'000, 60)};
    candidates_.push_back(std::move(provider_only));

    auto rejected = candidate(2U);
    rejected.batch_.diagnostics_.rejection_ =
        vehicle_prediction_rejection_reason::kUnresolvedTrip;
    rejected.batch_.diagnostic_events_ = {
        {.static_stop_sequence_ = 1U,
         .scheduled_arrival_timestamp_seconds_ = 2'000,
         .scheduled_departure_timestamp_seconds_ = 2'030}};
    candidates_.push_back(std::move(rejected));

    auto gps = candidate(3U);
    gps.provider_predictions_ = {prediction(1U, 3'000, 30),
                                 prediction(3U, 3'200, 30)};
    gps.batch_.predictions_ = {prediction(1U, 3'000, 120),
                               prediction(2U, 3'100, 120)};
    gps.batch_.confidence_ = vehicle_prediction_confidence{.score_ = 0.8};
    candidates_.push_back(std::move(gps));

    auto not_applied = candidate(4U);
    not_applied.batch_.predictions_ = {prediction(1U, 4'000, 90)};
    not_applied.batch_.confidence_ = vehicle_prediction_confidence{};
    candidates_.push_back(std::move(not_applied));

    for (auto const i : {2U, 3U}) {
      selections_.push_back(
          {.candidate_ = &candidates_[i],
           .selection_ = {
               .source_ = vehicle_prediction_source::kGps,
               .reason_ =
                   vehicle_prediction_selection_reason::kGpsHigherConfidence}});
    }
    applied_ = {transport(3U)};
    overlay_.rendered_events_ = {
        {.transport_ = transport(3U),
         .static_stop_sequence_ = 2U,
         .event_type_ = vehicle_prediction_event_type::kArrival,
         .selected_timestamp_seconds_ = 3'280}};
  }

  std::unique_ptr<vehicle_prediction_diagnostics_store> build(
      std::size_t const max_entries) const {
    return build_vehicle_prediction_diagnostics(
        candidates_, selections_, applied_, overlay_, kNow,
        {.max_age_seconds_ = 300, .max_entries_ = max_entries});
  }

  std::vector<vehicle_prediction_cycle_result> candidates_;
  std::vector<selected_cycle_prediction> selections_;
  std::vector<nigiri::transport> applied_;
  vehicle_prediction_overlay_state overlay_;
};

TEST(vehicle_prediction_diagnostics_builder, reports_every_kind_of_event) {
  auto const c = cycle{};
  auto const store = c.build(100U);
  ASSERT_NE(nullptr, store);
  ASSERT_EQ(7U, store->size());

  auto const* provider_only = store->find(transport(1U), 1U);
  ASSERT_NE(nullptr, provider_only);
  EXPECT_EQ(vehicle_prediction_source::kProvider,
            provider_only->selected_source_);
  EXPECT_EQ(1'060, provider_only->effective_.predicted_timestamp_seconds_);
  EXPECT_EQ("trip-1", provider_only->trip_id_);

  auto const* rejected_departure =
      store->find_event(transport(2U), "trip-2", 1U, 2'030,
                        vehicle_prediction_event_type::kDeparture);
  ASSERT_NE(nullptr, rejected_departure);
  EXPECT_EQ(vehicle_prediction_source::kSchedule,
            rejected_departure->effective_.source_);
  EXPECT_EQ(2'030, rejected_departure->effective_.predicted_timestamp_seconds_);
  EXPECT_EQ(vehicle_prediction_rejection_reason::kUnresolvedTrip,
            rejected_departure->gps_estimation_rejection_);

  // GPS replaces the provider value on a stop both report.
  auto const* both = store->find_event(transport(3U), "trip-3", 1U, 3'000,
                                       vehicle_prediction_event_type::kArrival);
  ASSERT_NE(nullptr, both);
  EXPECT_EQ(vehicle_prediction_source::kGps, both->selected_source_);
  EXPECT_EQ(3'120, both->effective_.predicted_timestamp_seconds_);
  ASSERT_TRUE(both->provider_.has_value());
  EXPECT_EQ(3'030, both->provider_->predicted_timestamp_seconds_);

  // The overlay's rendered time wins over the raw GPS estimate.
  auto const* rendered = store->find(transport(3U), 2U);
  ASSERT_NE(nullptr, rendered);
  EXPECT_EQ(3'280, rendered->effective_.predicted_timestamp_seconds_);
  EXPECT_EQ(180, rendered->effective_.delay_seconds_);

  // A provider event GPS has no estimate for stays a provider entry.
  auto const* provider_ahead = store->find(transport(3U), 3U);
  ASSERT_NE(nullptr, provider_ahead);
  EXPECT_EQ(vehicle_prediction_source::kProvider,
            provider_ahead->selected_source_);
  EXPECT_FALSE(provider_ahead->gps_.has_value());

  // GPS selected but not applied falls back to the schedule.
  auto const* fallback = store->find(transport(4U), 1U);
  ASSERT_NE(nullptr, fallback);
  EXPECT_EQ(vehicle_prediction_source::kSchedule, fallback->selected_source_);
  EXPECT_EQ(vehicle_prediction_selection_reason::kNoUsableCandidate,
            fallback->selection_reason_);
  EXPECT_EQ(4'000, fallback->effective_.predicted_timestamp_seconds_);
}

TEST(vehicle_prediction_diagnostics_builder, cap_keeps_effective_gps_first) {
  auto const c = cycle{};
  auto const store = c.build(2U);
  ASSERT_NE(nullptr, store);
  ASSERT_EQ(2U, store->size());
  for (auto const& entry : store->entries_) {
    EXPECT_EQ(transport(3U), entry.transport_);
    EXPECT_EQ(vehicle_prediction_source::kGps, entry.effective_.source_);
  }
  EXPECT_LT(store->entries_[0].static_stop_sequence_,
            store->entries_[1].static_stop_sequence_);
}

}  // namespace
}  // namespace motis
