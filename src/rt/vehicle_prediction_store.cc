#include "motis/rt/vehicle_prediction_store.h"

#include <algorithm>
#include <compare>
#include <iterator>
#include <ranges>
#include <tuple>
#include <utility>

#include "nigiri/loader/gtfs/stop_seq_number_encoding.h"
#include "nigiri/timetable.h"

namespace motis {
namespace {

// References only: comparing must not copy the trip id.
auto key_tie(vehicle_prediction_diagnostic_key const& x) {
  return std::tie(x.transport_, x.trip_id_, x.static_stop_sequence_,
                  x.scheduled_timestamp_seconds_, x.event_type_);
}

auto transport_entries(
    std::vector<vehicle_prediction_diagnostic_entry> const& entries,
    nigiri::transport const transport) {
  auto const first = std::ranges::lower_bound(
      entries, transport, {}, &vehicle_prediction_diagnostic_entry::transport_);
  auto const last = std::ranges::upper_bound(
      entries, transport, {}, &vehicle_prediction_diagnostic_entry::transport_);
  return std::ranges::subrange{first, last};
}

}  // namespace

std::optional<unsigned> static_stop_sequence(
    nigiri::timetable const& tt,
    nigiri::transport_idx_t const transport,
    nigiri::trip_idx_t const trip,
    nigiri::stop_idx_t const stop) {
  if (trip == nigiri::trip_idx_t::invalid()) {
    return std::nullopt;
  }
  auto const ranges = tt.trip_transport_ranges_[trip];
  auto const match = std::ranges::find_if(ranges, [&](auto const& entry) {
    return entry.first == transport && entry.second.from_ <= stop &&
           stop < entry.second.to_;
  });
  if (match == end(ranges)) {
    return std::nullopt;
  }
  auto const encoded = tt.trip_stop_seq_numbers_[trip];
  auto const sequences = nigiri::loader::gtfs::stop_seq_number_range{
      {encoded.data(), encoded.size()},
      static_cast<nigiri::stop_idx_t>(match->second.size())};
  auto it = begin(sequences);
  std::advance(it, static_cast<std::ptrdiff_t>(stop - match->second.from_));
  return static_cast<unsigned>(*it);
}

vehicle_prediction_diagnostic_key diagnostic_key(
    vehicle_prediction_diagnostic_entry const& x) {
  return {.transport_ = x.transport_,
          .trip_id_ = x.trip_id_,
          .static_stop_sequence_ = x.static_stop_sequence_,
          .scheduled_timestamp_seconds_ = x.scheduled_timestamp_seconds_,
          .event_type_ = x.event_type_,
          .observed_at_seconds_ = x.observed_at_seconds_,
          .effective_gps_ =
              x.effective_.source_ == vehicle_prediction_source::kGps};
}

prediction_candidate_diagnostic resolve_effective_prediction(
    bool const is_realtime,
    std::int64_t const scheduled_timestamp_seconds,
    std::int64_t const operational_timestamp_seconds,
    vehicle_prediction_diagnostic_entry const* const diagnostic) {
  if (diagnostic != nullptr &&
      (diagnostic->effective_.source_ != vehicle_prediction_source::kSchedule ||
       !is_realtime)) {
    return diagnostic->effective_;
  }
  auto const has_realtime_prediction =
      is_realtime &&
      operational_timestamp_seconds != scheduled_timestamp_seconds;
  return {.source_ = has_realtime_prediction
                         ? vehicle_prediction_source::kProvider
                         : vehicle_prediction_source::kSchedule,
          .predicted_timestamp_seconds_ = operational_timestamp_seconds,
          .delay_seconds_ =
              operational_timestamp_seconds - scheduled_timestamp_seconds};
}

std::unique_ptr<vehicle_prediction_diagnostics_store>
vehicle_prediction_diagnostics_store::build(
    bool const enabled,
    std::vector<vehicle_prediction_diagnostic_entry> entries,
    std::int64_t const now_seconds) {
  return build(enabled, std::move(entries), now_seconds, limits{});
}

std::unique_ptr<vehicle_prediction_diagnostics_store>
vehicle_prediction_diagnostics_store::build(
    bool const enabled,
    std::vector<vehicle_prediction_diagnostic_entry> entries,
    std::int64_t const now_seconds,
    limits const policy) {
  if (!enabled) {
    return nullptr;
  }
  auto keys = std::vector<vehicle_prediction_diagnostic_key>{};
  keys.reserve(entries.size());
  for (auto const& entry : entries) {
    keys.push_back(diagnostic_key(entry));
  }
  auto const kept = retained(keys, now_seconds, policy);
  auto store = std::make_unique<vehicle_prediction_diagnostics_store>();
  store->entries_.reserve(kept.size());
  for (auto const i : kept) {
    store->entries_.push_back(std::move(entries[i]));
  }
  return store;
}

std::vector<std::size_t> vehicle_prediction_diagnostics_store::retained(
    std::span<vehicle_prediction_diagnostic_key const> const keys,
    std::int64_t const now_seconds,
    limits const policy) {
  auto order = std::vector<std::size_t>{};
  order.reserve(keys.size());
  for (auto i = std::size_t{0U}; i != keys.size(); ++i) {
    auto const& x = keys[i];
    if (x.transport_ == nigiri::transport::invalid() || x.trip_id_.empty() ||
        now_seconds < x.observed_at_seconds_ ||
        now_seconds - x.observed_at_seconds_ > policy.max_age_seconds_) {
      continue;
    }
    order.push_back(i);
  }
  std::ranges::sort(order, [&](std::size_t const a, std::size_t const b) {
    auto const& x = keys[a];
    auto const& y = keys[b];
    if (auto const cmp = key_tie(x) <=> key_tie(y); cmp != 0) {
      return cmp < 0;
    }
    if (x.observed_at_seconds_ != y.observed_at_seconds_) {
      return x.observed_at_seconds_ > y.observed_at_seconds_;
    }
    return a < b;
  });
  order.erase(std::unique(begin(order), end(order),
                          [&](std::size_t const a, std::size_t const b) {
                            return key_tie(keys[a]) == key_tie(keys[b]);
                          }),
              end(order));
  if (order.size() > policy.max_entries_) {
    auto const gps_end = std::stable_partition(
        begin(order), end(order),
        [&](std::size_t const i) { return keys[i].effective_gps_; });
    auto const gps =
        std::min(static_cast<std::size_t>(std::distance(begin(order), gps_end)),
                 policy.max_entries_);
    order.resize(policy.max_entries_);
    // Both partitions are still in key order and keys are unique.
    std::inplace_merge(
        begin(order), std::next(begin(order), static_cast<std::ptrdiff_t>(gps)),
        end(order), [&](std::size_t const a, std::size_t const b) {
          return key_tie(keys[a]) < key_tie(keys[b]);
        });
  }
  return order;
}

vehicle_prediction_diagnostic_entry const*
vehicle_prediction_diagnostics_store::find(
    nigiri::transport const transport,
    unsigned const static_stop_sequence) const {
  auto const range = transport_entries(entries_, transport);
  auto const it = std::ranges::find_if(range, [&](auto const& entry) {
    return entry.static_stop_sequence_ == static_stop_sequence;
  });
  return it == end(range) ? nullptr : &*it;
}

vehicle_prediction_diagnostic_entry const*
vehicle_prediction_diagnostics_store::find_event(
    nigiri::transport const transport,
    std::string_view const trip_id,
    unsigned const static_stop_sequence,
    std::int64_t const scheduled_timestamp_seconds,
    vehicle_prediction_event_type const event_type) const {
  auto const range = transport_entries(entries_, transport);
  auto const it = std::ranges::find_if(range, [&](auto const& entry) {
    return entry.trip_id_ == trip_id &&
           entry.static_stop_sequence_ == static_stop_sequence &&
           entry.scheduled_timestamp_seconds_ == scheduled_timestamp_seconds &&
           entry.event_type_ == event_type;
  });
  return it == end(range) ? nullptr : &*it;
}

vehicle_prediction_diagnostic_entry const*
vehicle_prediction_diagnostics_store::find_incoming_leg(
    nigiri::transport const transport, std::string_view const trip_id) const {
  auto const range = transport_entries(entries_, transport);
  auto const it = std::ranges::find_if(range, [&](auto const& entry) {
    return entry.trip_id_ == trip_id &&
           entry.selected_source_ == vehicle_prediction_source::kGps &&
           entry.context_ == vehicle_prediction_context::kIncomingBlockLeg &&
           entry.incoming_leg_provenance_.has_value();
  });
  return it == end(range) ? nullptr : &*it;
}

}  // namespace motis
