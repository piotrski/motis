#include "motis/rt/passed_stops.h"

#include <algorithm>
#include <chrono>
#include <map>
#include <ranges>
#include <utility>

#include "nigiri/loader/gtfs/stop_seq_number_encoding.h"
#include "nigiri/logging.h"
#include "nigiri/rt/frun.h"
#include "nigiri/rt/gtfsrt_resolve_run.h"
#include "nigiri/rt/rt_timetable.h"
#include "nigiri/timetable.h"

#include "motis/tag_lookup.h"
#include "motis/timetable/time_conv.h"

namespace n = nigiri;

namespace motis {

namespace {

using event_key = passed_stop_store::event_key;
using trip_key = passed_stop_store::trip_key;

n::unixtime_t to_unixtime(std::int64_t const seconds) {
  return std::chrono::floor<n::i32_minutes>(
      std::chrono::sys_seconds{std::chrono::seconds{seconds}});
}

vehicle_prediction_event_type to_prediction_event(n::event_type const ev) {
  return ev == n::event_type::kArr ? vehicle_prediction_event_type::kArrival
                                   : vehicle_prediction_event_type::kDeparture;
}

// How long the feed has to report the same vehicle further back before it moves
// back. Shorter than that, it is GPS noise around a stop or a single update
// that puts the vehicle elsewhere on the trip.
constexpr auto const kMoveBackAfter = std::int64_t{30};
// How far a feed's clock may run ahead. A report from later than that has a
// wrong time.
constexpr auto const kMaxClockAhead = std::int64_t{60};

// Whether two vehicles are known to differ: the first field both have, by how
// well it identifies the vehicle (as in nigiri's split of blocks by vehicle).
bool is_other_vehicle(transit_realtime::VehicleDescriptor const& a,
                      transit_realtime::VehicleDescriptor const& b) {
  if (!a.license_plate().empty() && !b.license_plate().empty()) {
    return a.license_plate() != b.license_plate();
  }
  if (!a.id().empty() && !b.id().empty()) {
    return a.id() != b.id();
  }
  return !a.label().empty() && !b.label().empty() && a.label() != b.label();
}

bool is_identified(transit_realtime::VehicleDescriptor const& v) {
  return !v.license_plate().empty() || !v.id().empty() || !v.label().empty();
}

std::int64_t reported_at(passed_stop_update_context const& ctx,
                         trip_update_position const& position) {
  return std::min(position.reported_at_seconds_.value_or(ctx.now_seconds_),
                  ctx.now_seconds_);
}

// The time as sent, to put reports in order, if it can be right.
std::optional<std::int64_t> sent_at(passed_stop_update_context const& ctx,
                                    trip_update_position const& position) {
  auto const sent = position.reported_at_seconds_;
  return sent.has_value() && *sent <= ctx.now_seconds_ + kMaxClockAhead
             ? sent
             : std::nullopt;
}

struct resolved_position {
  n::rt::run run_;
  std::vector<unsigned> sequences_;
  n::stop_idx_t first_covered_;
  // Position of the same vehicle in the previous cycle.
  std::optional<n::stop_idx_t> previous_first_{};
  std::optional<std::int64_t> behind_since_{};
  // Newest report that had the vehicle at its position or further on.
  std::int64_t confirmed_at_{};
};

std::optional<resolved_position> resolve_position(
    passed_stop_update_context const& ctx,
    n::rt_timetable const& rtt,
    trip_update_position const& position) {
  auto const [run, trip] = n::rt::gtfsrt_resolve_run(
      ctx.today_, ctx.tt_, &rtt, position.src_, position.trip_);
  if (!run.valid() || !run.is_scheduled() || !run.is_rt() ||
      trip == n::trip_idx_t::invalid()) {
    return std::nullopt;
  }
  auto const encoded = ctx.tt_.trip_stop_seq_numbers_[trip];
  auto const sequence_range = n::loader::gtfs::stop_seq_number_range{
      {encoded.data(), encoded.size()},
      static_cast<n::stop_idx_t>(run.stop_range_.size())};
  auto sequences = std::vector<unsigned>{};
  for (auto const sequence : sequence_range) {
    sequences.push_back(static_cast<unsigned>(sequence));
  }

  // Another vehicle on the trip starts from its own position.
  auto const previous_first = [&]() -> std::optional<n::stop_idx_t> {
    if (ctx.previous_ == nullptr) {
      return std::nullopt;
    }
    auto const key = trip_key{run.t_, run.stop_range_.from_};
    auto const vehicle = ctx.previous_->vehicles_.find(key);
    if (vehicle != end(ctx.previous_->vehicles_) &&
        is_other_vehicle(vehicle->second, position.vehicle_)) {
      return std::nullopt;
    }
    auto const it = ctx.previous_->first_covered_.find(key);
    return it == end(ctx.previous_->first_covered_) ? std::nullopt
                                                    : std::optional{it->second};
  }();
  auto const location_seq =
      ctx.tt_.route_location_seq_[ctx.tt_.transport_route_[run.t_.t_idx_]];
  auto const stop_id = [&](n::stop_idx_t const i) {
    auto const stop_idx = static_cast<n::stop_idx_t>(run.stop_range_.from_ + i);
    auto const location = n::stop{location_seq[stop_idx]}.location_idx();
    return ctx.tt_.locations_.ids_[location].view();
  };

  // Same matching as nigiri's update_run: by stop_sequence, or by the scheduled
  // stop_id if the feed has no sequence (ZTP trams) or the trip visits the stop
  // only once. nigiri skips updates for other stops.
  auto const n_stops = static_cast<n::stop_idx_t>(sequences.size());
  auto const all_stops = std::views::iota(n::stop_idx_t{0U}, n_stops);
  auto const is_unique = [&](std::string_view const id) {
    return std::ranges::count_if(all_stops, [&](n::stop_idx_t const i) {
             return stop_id(i) == id;
           }) == 1;
  };
  auto const matches = [&](trip_update_position::listed_stop const& listed,
                           n::stop_idx_t const i) {
    return (listed.sequence_.has_value() &&
            *listed.sequence_ == sequences[i]) ||
           (listed.id_.has_value() && *listed.id_ == stop_id(i) &&
            (!listed.sequence_.has_value() || is_unique(*listed.id_)));
  };
  auto const first_listed =
      std::ranges::find_if(position.stops_, [&](auto const& listed) {
        return std::ranges::any_of(all_stops, [&](n::stop_idx_t const i) {
          return matches(listed, i);
        });
      });
  if (first_listed == end(position.stops_)) {
    return std::nullopt;
  }

  // A stop_id without sequence can be visited twice (loops): take the next
  // visit from where the vehicle was last cycle, an earlier one only if there
  // is none.
  auto const is_listed = [&](n::stop_idx_t const i) {
    return matches(*first_listed, i);
  };
  auto const previous_idx = static_cast<n::stop_idx_t>(
      previous_first.value_or(run.stop_range_.from_) - run.stop_range_.from_);
  auto listed_idx = *std::ranges::find_if(all_stops, is_listed);
  if (!first_listed->sequence_.has_value()) {
    auto const ahead = std::views::iota(previous_idx, n_stops);
    if (auto const it = std::ranges::find_if(ahead, is_listed);
        it != ahead.end()) {
      listed_idx = *it;
    }
  }
  auto const listed =
      static_cast<n::stop_idx_t>(run.stop_range_.from_ + listed_idx);
  auto const key = trip_key{run.t_, run.stop_range_.from_};
  auto const sent = sent_at(ctx, position);
  auto const previous_time = [&](std::map<trip_key, std::int64_t> const& times)
      -> std::optional<std::int64_t> {
    auto const it = times.find(key);
    return it == end(times) ? std::nullopt : std::optional{it->second};
  };
  auto result = resolved_position{.run_ = run,
                                  .sequences_ = std::move(sequences),
                                  .first_covered_ = listed,
                                  .previous_first_ = previous_first,
                                  .confirmed_at_ =
                                      sent.value_or(ctx.now_seconds_)};
  if (!previous_first.has_value()) {
    return result;
  }
  auto const confirmed_at = previous_time(ctx.previous_->confirmed_at_)
                                .value_or(result.confirmed_at_);
  auto const behind_since = previous_time(ctx.previous_->behind_since_);

  if (listed_idx >= previous_idx) {
    // Without a time, a report that repeats the position may be an old one.
    result.confirmed_at_ = sent.has_value() || listed_idx > previous_idx
                               ? std::max(confirmed_at, result.confirmed_at_)
                               : confirmed_at;
    // Only a report from after the vehicle was listed further back ends that.
    if (behind_since.has_value() && sent.value_or(0) <= *behind_since) {
      result.behind_since_ = behind_since;
    }
    return result;
  }

  // The vehicle is listed further back: it was reported too far ahead if the
  // feed keeps saying so, otherwise keep it where it was. The time as sent
  // counts: one report read again in later cycles does not confirm itself.
  // Without a time, it cannot be told from a new one, so it says nothing about
  // how long. Neither does one from before the vehicle was reported at its
  // position.
  result.first_covered_ = *previous_first;
  result.confirmed_at_ = confirmed_at;
  result.behind_since_ = behind_since;
  if (!sent.has_value() || *sent <= confirmed_at) {
    return result;
  }
  result.behind_since_ = behind_since.value_or(*sent);
  if (*sent - *result.behind_since_ >= kMoveBackAfter) {
    result.first_covered_ = listed;
    result.behind_since_ = std::nullopt;
    result.confirmed_at_ = *sent;
  }
  return result;
}

bool gps_overlay_selected(passed_stop_update_context const& ctx,
                          n::rt::run const& run) {
  return std::ranges::any_of(ctx.overlays_, [&](auto const& overlay) {
    return overlay.transport_ == run.t_ &&
           (!overlay.trip_stop_range_.has_value() ||
            *overlay.trip_stop_range_ == run.stop_range_);
  });
}

// What the previous cycle published for an event the vehicle has now passed:
// the same selection the endpoints show (GPS, provider or schedule, to the
// second where a selected prediction exists). While GPS is selected for the
// vehicle, the passage its history observed wins, so a one-cycle GPS gap at
// the stop does not freeze a schedule fallback.
std::optional<passed_stop_event> freeze(passed_stop_update_context const& ctx,
                                        resolved_position const& position,
                                        n::stop_idx_t const stop_idx,
                                        n::event_type const ev,
                                        std::string_view const trip_id,
                                        std::int64_t const omitted_at) {
  auto const& run = position.run_;
  auto const previous_rt =
      ctx.previous_rtt_->resolve_rt(run.t_, run.stop_range_);
  if (previous_rt == n::rt_transport_idx_t::invalid()) {
    return std::nullopt;
  }
  auto const sequence = position.sequences_[stop_idx - run.stop_range_.from_];
  auto const scheduled = to_seconds(ctx.tt_.event_time(run.t_, stop_idx, ev));
  auto const* diagnostic =
      ctx.previous_diagnostics_ == nullptr
          ? nullptr
          : ctx.previous_diagnostics_->find_event(run.t_, trip_id, sequence,
                                                  scheduled,
                                                  to_prediction_event(ev));
  auto const shown = resolve_effective_prediction(
      true, scheduled,
      to_seconds(ctx.previous_rtt_->unix_event_time(previous_rt, stop_idx, ev)),
      diagnostic);
  auto time = shown.predicted_timestamp_seconds_;
  auto source = shown.source_;

  if (shown.source_ == vehicle_prediction_source::kGps ||
      gps_overlay_selected(ctx, run)) {
    for (auto const& candidate : ctx.candidates_) {
      if (candidate.batch_.transport_ != run.t_ ||
          candidate.trip_stop_range_ != run.stop_range_) {
        continue;
      }
      auto const passage = std::ranges::find(
          candidate.batch_.observed_passages_, sequence,
          &observed_stop_passage::static_stop_sequence_);
      if (passage != end(candidate.batch_.observed_passages_)) {
        time = passage->observed_timestamp_seconds_;
        source = vehicle_prediction_source::kGps;
      }
    }
  }
  return passed_stop_event{.time_seconds_ = std::min(time, omitted_at),
                           .source_ = source,
                           .frozen_at_seconds_ = ctx.now_seconds_};
}

// Exact GPS time selected for the vehicle's next event: the endpoints show it
// to the second and the overlay renders it no earlier than its minute, so
// passed events kept before it stay before it in both.
std::optional<std::int64_t> overlay_seconds(
    passed_stop_update_context const& ctx,
    resolved_position const& position,
    n::stop_idx_t const stop_idx,
    n::event_type const ev) {
  auto const sequence =
      position.sequences_[stop_idx - position.run_.stop_range_.from_];
  auto result = std::optional<std::int64_t>{};
  for (auto const& overlay : ctx.overlays_) {
    // Stop sequences repeat across the trips of a block: only the passed
    // trip's own overlay bounds it.
    if (overlay.transport_ != position.run_.t_ ||
        (overlay.trip_stop_range_.has_value() &&
         *overlay.trip_stop_range_ != position.run_.stop_range_)) {
      continue;
    }
    for (auto const& prediction : overlay.predictions_) {
      if (prediction.static_stop_sequence_ == sequence &&
          prediction.event_type_ == to_prediction_event(ev)) {
        auto const t = prediction.predicted_timestamp_seconds_;
        result = result.has_value() ? std::min(*result, t) : t;
      }
    }
  }
  return result;
}

void apply(passed_stop_update_context const& ctx,
           n::rt_timetable& rtt,
           resolved_position const& position,
           passed_stop_store& store) {
  auto const& run = position.run_;
  auto const rt_transport = rtt.resolve_rt(run.t_, run.stop_range_);
  auto const write = [&](n::stop_idx_t const stop_idx, n::event_type const ev,
                         n::unixtime_t const time) {
    if (rtt.unix_event_time(rt_transport, stop_idx, ev) == time) {
      return;
    }
    rtt.update_time(rt_transport, stop_idx, ev, time);
    rtt.dispatch_delay(run, stop_idx, ev,
                       time - ctx.tt_.event_time(run.t_, stop_idx, ev));
  };

  // Walk back from the vehicle's next event over all the trips of the block it
  // runs (not those of another vehicle before it), to the second: each passed
  // event takes its frozen time and no event may run later than the one after
  // it, as the endpoints render them. The next event renders no earlier than
  // its timetable minute or its exact GPS time.
  // Frozen events render their stored seconds, which keep the clamped value
  // (a passed event only ever moves earlier); other events render their
  // timetable minute.
  auto const next = position.first_covered_;
  auto const first = rtt.active_stops(rt_transport).from_;
  auto bound =
      to_seconds(rtt.unix_event_time(rt_transport, next, n::event_type::kArr));
  if (auto const gps =
          overlay_seconds(ctx, position, next, n::event_type::kArr);
      gps.has_value()) {
    bound = std::min(bound, *gps);
  }
  for (auto stop_idx = static_cast<int>(next) - 1; stop_idx >= first;
       --stop_idx) {
    auto const idx = static_cast<n::stop_idx_t>(stop_idx);
    for (auto const ev : {n::event_type::kDep, n::event_type::kArr}) {
      if (ev == n::event_type::kArr && idx == first) {
        continue;
      }
      auto const frozen = store.events_.find(event_key{run.t_, idx, ev});
      if (frozen != end(store.events_)) {
        frozen->second.time_seconds_ =
            std::min(frozen->second.time_seconds_, bound);
        bound = frozen->second.time_seconds_;
      } else {
        bound = to_seconds(to_unixtime(std::min(
            to_seconds(rtt.unix_event_time(rt_transport, idx, ev)), bound)));
      }
      write(idx, ev, to_unixtime(bound));
    }
  }
}

}  // namespace

std::vector<trip_update_position> trip_update_positions(
    n::source_idx_t const src, transit_realtime::FeedMessage const& msg) {
  auto positions = std::vector<trip_update_position>{};
  auto const header_timestamp =
      msg.has_header() && msg.header().timestamp() != 0U
          ? std::optional{static_cast<std::int64_t>(msg.header().timestamp())}
          : std::nullopt;
  for (auto const& entity : msg.entity()) {
    if (!entity.has_trip_update() ||
        entity.trip_update().stop_time_update_size() == 0 ||
        (entity.has_is_deleted() && entity.is_deleted())) {
      continue;
    }
    auto const& update = entity.trip_update();
    auto const relationship = update.trip().schedule_relationship();
    if (relationship !=
        transit_realtime::TripDescriptor_ScheduleRelationship_SCHEDULED) {
      continue;
    }
    auto const& td = update.trip();
    if (!td.has_trip_id() &&
        !(td.has_route_id() && td.has_direction_id() && td.has_start_date() &&
          td.has_start_time())) {
      continue;  // nigiri cannot resolve it either
    }
    auto stops = std::vector<trip_update_position::listed_stop>{};
    for (auto const& stop : update.stop_time_update()) {
      stops.push_back({.sequence_ = stop.has_stop_sequence()
                                        ? std::optional{stop.stop_sequence()}
                                        : std::nullopt,
                       .id_ = stop.has_stop_id()
                                  ? std::optional{stop.stop_id()}
                                  : std::nullopt});
    }
    positions.push_back(
        {.src_ = src,
         .trip_ = update.trip(),
         .stops_ = std::move(stops),
         .reported_at_seconds_ =
             update.timestamp() != 0U
                 ? std::optional{static_cast<std::int64_t>(update.timestamp())}
                 : header_timestamp,
         .vehicle_ = update.vehicle()});
  }
  return positions;
}

passed_stop_event const* passed_stop_store::find(
    n::transport const transport,
    n::stop_idx_t const stop_idx,
    n::event_type const event_type) const {
  auto const it = events_.find(event_key{transport, stop_idx, event_type});
  return it == end(events_) ? nullptr : &it->second;
}

passed_stop_store update_passed_stops(
    passed_stop_update_context const& ctx,
    n::rt_timetable& rtt,
    std::span<trip_update_position const> const positions) {
  auto store = passed_stop_store{};
  auto unresolvable = std::size_t{0U};
  struct reported_position {
    trip_update_position const* update_;
    resolved_position resolved_;
  };
  // With several updates for a trip the last one counts, as for nigiri: the
  // others must neither freeze events nor say that the vehicle moves back.
  auto reported = std::map<trip_key, reported_position>{};
  for (auto const& position : positions) {
    // nigiri skips descriptors it cannot resolve (e.g. route-only without
    // start date and time) when applying the feed; one of them must not cost
    // the other trips their passed stops, nor the cycle its publication.
    try {
      auto r = resolve_position(ctx, rtt, position);
      if (r.has_value()) {
        auto const key = trip_key{r->run_.t_, r->run_.stop_range_.from_};
        reported.insert_or_assign(
            key, reported_position{&position, std::move(*r)});
      }
    } catch (std::exception const&) {
      ++unresolvable;
    }
  }
  for (auto const& [key, report] : reported) {
    auto const& position = *report.update_;
    auto const& r = report.resolved_;
    auto const& run = r.run_;
    store.first_covered_.emplace(key, r.first_covered_);
    store.confirmed_at_.emplace(key, r.confirmed_at_);
    if (r.behind_since_.has_value()) {
      store.behind_since_.emplace(key, *r.behind_since_);
    }
    // An update without a vehicle is taken to be from the last known one.
    auto const* vehicle = &position.vehicle_;
    if (!is_identified(*vehicle) && ctx.previous_ != nullptr) {
      auto const it = ctx.previous_->vehicles_.find(key);
      if (it != end(ctx.previous_->vehicles_)) {
        vehicle = &it->second;
      }
    }
    store.vehicles_.emplace(key, *vehicle);

    auto const omitted_at = reported_at(ctx, position);
    auto const trip_id = ctx.tags_.id(
        ctx.tt_, n::rt::frun{ctx.tt_, &rtt, run}[0], n::event_type::kDep);
    for (auto idx = run.stop_range_.from_; idx < r.first_covered_; ++idx) {
      for (auto const ev : {n::event_type::kArr, n::event_type::kDep}) {
        if (ev == n::event_type::kArr && idx == run.stop_range_.from_) {
          continue;  // belongs to the previous trip of the block
        }
        auto const k = event_key{run.t_, idx, ev};
        if (auto const* kept =
                ctx.previous_ == nullptr ? nullptr
                                         : ctx.previous_->find(run.t_, idx, ev);
            kept != nullptr) {
          store.events_.insert_or_assign(k, *kept);
          continue;
        }
        // Only stops the feed still described last cycle get frozen: their
        // last published time is a real prediction, not the schedule. Another
        // vehicle's prediction is not a passage of this one.
        if (!r.previous_first_.has_value() || idx < *r.previous_first_ ||
            ctx.previous_rtt_ == nullptr) {
          continue;
        }
        if (auto const frozen = freeze(ctx, r, idx, ev, trip_id, omitted_at);
            frozen.has_value()) {
          store.events_.insert_or_assign(k, *frozen);
        }
      }
    }
  }
  for (auto const& [key, report] : reported) {
    auto const& position = report.resolved_;
    if (position.first_covered_ != position.run_.stop_range_.from_) {
      apply(ctx, rtt, position, store);
    }
  }
  if (unresolvable != 0U) {
    n::log(n::log_lvl::debug, "motis.rt",
           "passed stops: skipped {} unresolvable trip descriptors",
           unresolvable);
  }
  return store;
}

}  // namespace motis
