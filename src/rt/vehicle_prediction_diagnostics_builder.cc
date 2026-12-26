#include "motis/rt/vehicle_prediction_diagnostics_builder.h"

#include <algorithm>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "utl/enumerate.h"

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

bool same_event(vehicle_stop_prediction const& left,
                vehicle_stop_prediction const& right) {
  return left.static_stop_sequence_ == right.static_stop_sequence_ &&
         left.event_type_ == right.event_type_ &&
         left.scheduled_timestamp_seconds_ ==
             right.scheduled_timestamp_seconds_;
}

// What is needed to materialise one entry once it is known to be retained.
struct entry_draft {
  enum class kind : std::uint8_t {
    kProviderOnly,
    kRejection,
    kSelectedGps,
    kSelectedProvider
  };
  kind kind_{};
  vehicle_prediction_event_type event_type_{};
  bool overlay_applied_{};
  // Candidate index for kProviderOnly/kRejection, else selection index.
  std::uint32_t source_{};
  // Index into provider_predictions_, diagnostic_events_ or predictions_.
  std::uint32_t event_{};
};

using rendered_event_key = std::tuple<n::transport,
                                      bool,
                                      n::stop_idx_t,
                                      n::stop_idx_t,
                                      unsigned,
                                      vehicle_prediction_event_type>;
using rendered_event_index =
    std::map<rendered_event_key,
             vehicle_prediction_overlay_state::rendered_event const*>;

}  // namespace

std::unique_ptr<vehicle_prediction_diagnostics_store>
build_vehicle_prediction_diagnostics(
    std::span<vehicle_prediction_cycle_result const> const candidates,
    std::span<selected_cycle_prediction const> const selections,
    std::span<nigiri::transport const> const applied_transports,
    vehicle_prediction_overlay_state const& overlay_state,
    std::int64_t const now_seconds,
    vehicle_prediction_diagnostics_store::limits const limits) {
  // Every provider event of every trip with real-time data is a candidate
  // entry, far more than the store keeps. Collect cheap keys first, apply the
  // store's retention rules to them, and materialise only the kept entries.
  auto keys = std::vector<vehicle_prediction_diagnostic_key>{};
  auto drafts = std::vector<entry_draft>{};
  auto const add = [&](nigiri::transport const transport,
                       std::string const& trip_id, unsigned const sequence,
                       std::int64_t const scheduled,
                       vehicle_prediction_event_type const event_type,
                       bool const effective_gps, entry_draft const draft) {
    keys.push_back({.transport_ = transport,
                    .trip_id_ = trip_id,
                    .static_stop_sequence_ = sequence,
                    .scheduled_timestamp_seconds_ = scheduled,
                    .event_type_ = event_type,
                    .observed_at_seconds_ = now_seconds,
                    .effective_gps_ = effective_gps});
    drafts.push_back(draft);
  };

  for (auto const [candidate_idx, candidate] : utl::enumerate(candidates)) {
    auto const& batch = candidate.batch_;
    if (!candidate.mode_.has_value() ||
        candidate.provider_predictions_.empty() || batch.eligible() ||
        batch.transport_ == nigiri::transport::invalid() ||
        candidate.trip_id_.empty()) {
      continue;
    }
    for (auto const [event_idx, provider] :
         utl::enumerate(candidate.provider_predictions_)) {
      add(batch.transport_, candidate.trip_id_, provider.static_stop_sequence_,
          provider.scheduled_timestamp_seconds_, provider.event_type_, false,
          {.kind_ = entry_draft::kind::kProviderOnly,
           .source_ = static_cast<std::uint32_t>(candidate_idx),
           .event_ = static_cast<std::uint32_t>(event_idx)});
    }
  }
  for (auto const [candidate_idx, candidate] : utl::enumerate(candidates)) {
    auto const& batch = candidate.batch_;
    if (!candidate.mode_.has_value() || batch.eligible() ||
        batch.transport_ == nigiri::transport::invalid() ||
        candidate.trip_id_.empty() ||
        !batch.diagnostics_.rejection_.has_value() ||
        !candidate.provider_predictions_.empty()) {
      continue;
    }
    for (auto const [event_idx, event] :
         utl::enumerate(batch.diagnostic_events_)) {
      for (auto const& [event_type, scheduled] :
           {std::pair{vehicle_prediction_event_type::kArrival,
                      event.scheduled_arrival_timestamp_seconds_},
            std::pair{vehicle_prediction_event_type::kDeparture,
                      event.scheduled_departure_timestamp_seconds_}}) {
        add(batch.transport_, candidate.trip_id_, event.static_stop_sequence_,
            scheduled, event_type, false,
            {.kind_ = entry_draft::kind::kRejection,
             .event_type_ = event_type,
             .source_ = static_cast<std::uint32_t>(candidate_idx),
             .event_ = static_cast<std::uint32_t>(event_idx)});
      }
    }
  }
  for (auto const [selection_idx, selected] : utl::enumerate(selections)) {
    auto const& source = *selected.candidate_;
    auto const& selection = selected.selection_;
    auto const& batch = source.batch_;
    auto const overlay_applied =
        selection.source_ != vehicle_prediction_source::kGps ||
        std::ranges::binary_search(applied_transports, batch.transport_);
    for (auto const [event_idx, gps] : utl::enumerate(batch.predictions_)) {
      add(batch.transport_, source.trip_id_, gps.static_stop_sequence_,
          gps.scheduled_timestamp_seconds_, gps.event_type_,
          selection.source_ == vehicle_prediction_source::kGps &&
              overlay_applied,
          {.kind_ = entry_draft::kind::kSelectedGps,
           .overlay_applied_ = overlay_applied,
           .source_ = static_cast<std::uint32_t>(selection_idx),
           .event_ = static_cast<std::uint32_t>(event_idx)});
    }
    for (auto const [event_idx, provider] :
         utl::enumerate(source.provider_predictions_)) {
      if (std::ranges::any_of(batch.predictions_, [&](auto const& gps) {
            return same_event(provider, gps);
          })) {
        continue;
      }
      add(batch.transport_, source.trip_id_, provider.static_stop_sequence_,
          provider.scheduled_timestamp_seconds_, provider.event_type_, false,
          {.kind_ = entry_draft::kind::kSelectedProvider,
           .source_ = static_cast<std::uint32_t>(selection_idx),
           .event_ = static_cast<std::uint32_t>(event_idx)});
    }
  }

  auto const kept =
      vehicle_prediction_diagnostics_store::retained(keys, now_seconds, limits);

  auto rendered_events = rendered_event_index{};
  if (std::ranges::any_of(
          kept, [&](std::size_t const i) { return keys[i].effective_gps_; })) {
    for (auto const& event : overlay_state.rendered_events_) {
      auto const range =
          event.trip_stop_range_.value_or(n::interval<n::stop_idx_t>{});
      rendered_events.emplace(
          rendered_event_key{
              event.transport_, event.trip_stop_range_.has_value(), range.from_,
              range.to_, event.static_stop_sequence_, event.event_type_},
          &event);
    }
  }

  auto store = std::make_unique<vehicle_prediction_diagnostics_store>();
  auto& entries = store->entries_;
  entries.reserve(kept.size());
  for (auto const i : kept) {
    auto const& draft = drafts[i];
    switch (draft.kind_) {
      case entry_draft::kind::kProviderOnly: {
        auto const& candidate = candidates[draft.source_];
        auto const& batch = candidate.batch_;
        auto const& provider = candidate.provider_predictions_[draft.event_];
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
        break;
      }
      case entry_draft::kind::kRejection: {
        auto const& candidate = candidates[draft.source_];
        auto const& batch = candidate.batch_;
        auto const& event = batch.diagnostic_events_[draft.event_];
        auto const scheduled =
            draft.event_type_ == vehicle_prediction_event_type::kArrival
                ? event.scheduled_arrival_timestamp_seconds_
                : event.scheduled_departure_timestamp_seconds_;
        entries.push_back(
            {.transport_ = batch.transport_,
             .static_stop_sequence_ = event.static_stop_sequence_,
             .event_type_ = draft.event_type_,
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
        break;
      }
      case entry_draft::kind::kSelectedGps: {
        auto const& selected = selections[draft.source_];
        auto const& source = *selected.candidate_;
        auto const& selection = selected.selection_;
        auto const& batch = source.batch_;
        auto const overlay_applied = draft.overlay_applied_;
        auto const& gps = batch.predictions_[draft.event_];
        auto const provider =
            std::ranges::find_if(source.provider_predictions_,
                                 [&](vehicle_stop_prediction const& x) {
                                   return same_event(x, gps);
                                 });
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
              batch.transport_, source.trip_stop_range_.has_value(),
              range.from_, range.to_, gps.static_stop_sequence_,
              gps.event_type_});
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
             .selected_confidence_ =
                 selection.diagnostics_.selected_confidence_,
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
        break;
      }
      case entry_draft::kind::kSelectedProvider: {
        auto const& source = *selections[draft.source_].candidate_;
        auto const& batch = source.batch_;
        auto const& provider = source.provider_predictions_[draft.event_];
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
        break;
      }
    }
  }
  return store;
}

}  // namespace motis
