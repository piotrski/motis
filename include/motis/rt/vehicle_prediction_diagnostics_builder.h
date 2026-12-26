#pragma once

#include <cstdint>
#include <memory>
#include <span>

#include "nigiri/types.h"

#include "motis/rt/vehicle_prediction_diagnostics.h"
#include "motis/rt/vehicle_prediction_overlay.h"
#include "motis/rt/vehicle_prediction_selection.h"
#include "motis/rt/vehicle_prediction_store.h"

namespace motis {

struct selected_cycle_prediction {
  vehicle_prediction_cycle_result const* candidate_{};
  vehicle_prediction_selection selection_;
};

// Builds the diagnostics store published with an RT cycle: one entry per
// provider, rejected or selected stop event of this cycle's candidates.
[[nodiscard]] std::unique_ptr<vehicle_prediction_diagnostics_store>
build_vehicle_prediction_diagnostics(
    std::span<vehicle_prediction_cycle_result const> candidates,
    std::span<selected_cycle_prediction const> selections,
    std::span<nigiri::transport const> applied_transports,
    vehicle_prediction_overlay_state const&,
    std::int64_t now_seconds,
    vehicle_prediction_diagnostics_store::limits);

}  // namespace motis
