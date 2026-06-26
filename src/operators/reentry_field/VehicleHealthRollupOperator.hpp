#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kVehicleHealthRollupOperatorId =
    "reentry.vehicle_health_rollup.atomic.v1";

json ExecuteVehicleHealthRollup(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
