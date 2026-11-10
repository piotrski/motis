#include "motis/rt/vehicle_prediction_diagnostics_builder.h"

#include <algorithm>
#include <map>
#include <optional>
#include <tuple>
#include <utility>
#include <vector>

namespace n = nigiri;

namespace motis {
namespace {

prediction_candidate_diagnostic provider_diagnostic(
    vehicle_stop_prediction const& prediction,
    std::optional<std::int64_t> const reference_timestamp) {
  return {
      .source_ = vehicle_prediction_source::kProvider,
      .predicted_timestamp_seconds_ = prediction.predicted_timestamp_seconds_,
      .delay_seconds_ = prediction.delay_seconds_,
      .confidence_ = 1.0,
      .reference_timestamp_seconds_ = reference_timestamp};
}

std::optional<std::int64_t> provider_reference_timestamp(
    vehicle_prediction_cycle_result const& candidate,
    vehicle_stop_prediction const& prediction) {
  return prediction.reference_timestamp_seconds_.or_else(
      [&] { return candidate.provider_reference_timestamp_seconds_; });
}

}  // namespace

std::unique_ptr<vehicle_prediction_diagnostics_store>
build_vehicle_prediction_diagnostics(
    std::span<vehicle_prediction_cycle_result const> const candidates,
    std::span<selected_cycle_prediction const> const selections,
    std::span<nigiri::transport const> const applied_transports,
    vehicle_prediction_overlay_state const& overlay_state,
    std::int64_t const now_seconds,
    vehicle_prediction_diagnostics_store::limits const limits) {
  auto entries = std::vector<vehicle_prediction_diagnostic_entry>{};
  for (auto const& candidate : candidates) {
    auto const& batch = candidate.batch_;
    if (!candidate.mode_.has_value() ||
        candidate.provider_predictions_.empty() || batch.eligible() ||
        batch.transport_ == nigiri::transport::invalid() ||
        candidate.trip_id_.empty()) {
      continue;
    }
    for (auto const& provider : candidate.provider_predictions_) {
      auto const provider_value = provider_diagnostic(
          provider, provider_reference_timestamp(candidate, provider));
      entries.push_back(
          {.transport_ = batch.transport_,
           .static_stop_sequence_ = provider.static_stop_sequence_,
           .event_type_ = provider.event_type_,
           .trip_id_ = candidate.trip_id_,
           .trip_stop_range_ = candidate.trip_stop_range_,
           .mode_ = candidate.mode_,
           .observed_at_seconds_ = now_seconds,
           .scheduled_timestamp_seconds_ =
               provider.scheduled_timestamp_seconds_,
           .provider_ = provider_value,
           .effective_ = provider_value,
           .selected_source_ = vehicle_prediction_source::kProvider,
           .selection_reason_ =
               vehicle_prediction_selection_reason::kProviderOnly,
           .gps_estimation_rejection_ = batch.diagnostics_.rejection_,
           .latest_vehicle_observation_timestamp_seconds_ =
               candidate.latest_vehicle_observation_timestamp_seconds_});
    }
  }
  for (auto const& candidate : candidates) {
    auto const& batch = candidate.batch_;
    if (!candidate.mode_.has_value() || batch.eligible() ||
        batch.transport_ == nigiri::transport::invalid() ||
        candidate.trip_id_.empty() ||
        !batch.diagnostics_.rejection_.has_value() ||
        !candidate.provider_predictions_.empty()) {
      continue;
    }
    auto add_rejection = [&](vehicle_prediction_stop_event const& event,
                             vehicle_prediction_event_type const event_type,
                             std::int64_t const scheduled) {
      entries.push_back(
          {.transport_ = batch.transport_,
           .static_stop_sequence_ = event.static_stop_sequence_,
           .event_type_ = event_type,
           .trip_id_ = candidate.trip_id_,
           .trip_stop_range_ = candidate.trip_stop_range_,
           .mode_ = candidate.mode_,
           .observed_at_seconds_ = now_seconds,
           .scheduled_timestamp_seconds_ = scheduled,
           .effective_ = {.source_ = vehicle_prediction_source::kSchedule,
                          .predicted_timestamp_seconds_ = scheduled,
                          .delay_seconds_ = 0},
           .gps_estimation_rejection_ = *batch.diagnostics_.rejection_,
           .latest_vehicle_observation_timestamp_seconds_ =
               candidate.latest_vehicle_observation_timestamp_seconds_});
    };
    for (auto const& event : batch.diagnostic_events_) {
      add_rejection(event, vehicle_prediction_event_type::kArrival,
                    event.scheduled_arrival_timestamp_seconds_);
      add_rejection(event, vehicle_prediction_event_type::kDeparture,
                    event.scheduled_departure_timestamp_seconds_);
    }
  }
  using rendered_event_key =
      std::tuple<n::transport, bool, n::stop_idx_t, n::stop_idx_t, unsigned,
                 vehicle_prediction_event_type>;
  auto rendered_events =
      std::map<rendered_event_key,
               vehicle_prediction_overlay_state::rendered_event const*>{};
  for (auto const& event : overlay_state.rendered_events_) {
    auto const range =
        event.trip_stop_range_.value_or(n::interval<n::stop_idx_t>{});
    rendered_events.emplace(
        rendered_event_key{event.transport_, event.trip_stop_range_.has_value(),
                           range.from_, range.to_,
                           event.static_stop_sequence_, event.event_type_},
        &event);
  }
  for (auto const& selected : selections) {
    auto const& source = *selected.candidate_;
    auto const& selection = selected.selection_;
    auto const& batch = source.batch_;
    auto const overlay_applied =
        selection.source_ != vehicle_prediction_source::kGps ||
        std::ranges::binary_search(applied_transports, batch.transport_);
    auto const same_event = [](vehicle_stop_prediction const& left,
                               vehicle_stop_prediction const& right) {
      return left.static_stop_sequence_ == right.static_stop_sequence_ &&
             left.event_type_ == right.event_type_ &&
             left.scheduled_timestamp_seconds_ ==
                 right.scheduled_timestamp_seconds_;
    };
    for (auto const& gps : batch.predictions_) {
      auto const provider = std::ranges::find_if(
          source.provider_predictions_,
          [&](vehicle_stop_prediction const& x) { return same_event(x, gps); });
      auto effective = prediction_candidate_diagnostic{
          .source_ = vehicle_prediction_source::kSchedule,
          .predicted_timestamp_seconds_ = gps.scheduled_timestamp_seconds_};
      auto provider_value = std::optional<prediction_candidate_diagnostic>{};
      if (provider != end(source.provider_predictions_)) {
        provider_value = provider_diagnostic(
            *provider, provider_reference_timestamp(source, *provider));
        effective = *provider_value;
      }
      auto const gps_diagnostic = prediction_candidate_diagnostic{
          .source_ = vehicle_prediction_source::kGps,
          .predicted_timestamp_seconds_ = gps.predicted_timestamp_seconds_,
          .delay_seconds_ = gps.delay_seconds_,
          .confidence_ = batch.confidence_->score_,
          .reference_timestamp_seconds_ =
              batch.candidate_reference_timestamp_seconds_};
      if (selection.source_ == vehicle_prediction_source::kGps &&
          overlay_applied) {
        effective = gps_diagnostic;
        auto const range =
            source.trip_stop_range_.value_or(n::interval<n::stop_idx_t>{});
        auto const rendered = rendered_events.find(rendered_event_key{
            batch.transport_, source.trip_stop_range_.has_value(), range.from_,
            range.to_, gps.static_stop_sequence_, gps.event_type_});
        if (rendered != end(rendered_events) &&
            rendered->second->selected_timestamp_seconds_.has_value()) {
          effective.predicted_timestamp_seconds_ =
              *rendered->second->selected_timestamp_seconds_;
          effective.delay_seconds_ = effective.predicted_timestamp_seconds_ -
                                     gps.scheduled_timestamp_seconds_;
        }
      }
      auto const selected_source =
          overlay_applied ? selection.source_
                          : (provider_value.has_value()
                                 ? vehicle_prediction_source::kProvider
                                 : vehicle_prediction_source::kSchedule);
      entries.push_back(
          {.transport_ = batch.transport_,
           .static_stop_sequence_ = gps.static_stop_sequence_,
           .event_type_ = gps.event_type_,
           .trip_id_ = source.trip_id_,
           .trip_stop_range_ = source.trip_stop_range_,
           .mode_ = source.mode_,
           .observed_at_seconds_ = now_seconds,
           .scheduled_timestamp_seconds_ = gps.scheduled_timestamp_seconds_,
           .provider_ = provider_value,
           .gps_ = gps_diagnostic,
           .effective_ = effective,
           .selected_source_ = selected_source,
           .selection_reason_ =
               overlay_applied
                   ? selection.reason_
                   : (provider_value.has_value()
                          ? vehicle_prediction_selection_reason::kProviderOnly
                          : vehicle_prediction_selection_reason::
                                kNoUsableCandidate),
           .provider_rejection_ = selection.diagnostics_.provider_rejection_,
           .gps_rejection_ = selection.diagnostics_.gps_rejection_,
           .latest_vehicle_observation_timestamp_seconds_ =
               source.latest_vehicle_observation_timestamp_seconds_,
           .gps_context_ = source.context_,
           .context_ = selected_source == vehicle_prediction_source::kGps
                           ? source.context_
                           : vehicle_prediction_context::kDirect,
           .incoming_leg_provenance_ = source.incoming_leg_provenance_,
           .selected_confidence_ = selection.diagnostics_.selected_confidence_,
           .candidate_timestamp_skew_seconds_ =
               selection.diagnostics_.candidate_timestamp_skew_seconds_,
           .projection_error_m_ = batch.confidence_->lateral_error_m_,
           .progress_difference_m_ =
               selection.diagnostics_.progress_difference_m_,
           .source_transition_ = selection.diagnostics_.source_transition_,
           .provider_recovery_ = selection.diagnostics_.provider_recovery_,
           .flap_ = selection.diagnostics_.flap_,
           .provider_consistent_cycles_ =
               selection.diagnostics_.provider_consistent_cycles_});
    }
    for (auto const& provider : source.provider_predictions_) {
      if (std::ranges::any_of(batch.predictions_, [&](auto const& gps) {
            return same_event(provider, gps);
          })) {
        continue;
      }
      auto const provider_value = provider_diagnostic(
          provider, provider_reference_timestamp(source, provider));
      entries.push_back(
          {.transport_ = batch.transport_,
           .static_stop_sequence_ = provider.static_stop_sequence_,
           .event_type_ = provider.event_type_,
           .trip_id_ = source.trip_id_,
           .trip_stop_range_ = source.trip_stop_range_,
           .mode_ = source.mode_,
           .observed_at_seconds_ = now_seconds,
           .scheduled_timestamp_seconds_ =
               provider.scheduled_timestamp_seconds_,
           .provider_ = provider_value,
           .effective_ = provider_value,
           .selected_source_ = vehicle_prediction_source::kProvider,
           .selection_reason_ =
               vehicle_prediction_selection_reason::kProviderOnly,
           .gps_estimation_rejection_ = batch.diagnostics_.rejection_,
           .latest_vehicle_observation_timestamp_seconds_ =
               source.latest_vehicle_observation_timestamp_seconds_});
    }
  }
  return vehicle_prediction_diagnostics_store::build(true, std::move(entries),
                                                     now_seconds, limits);
}

}  // namespace motis
