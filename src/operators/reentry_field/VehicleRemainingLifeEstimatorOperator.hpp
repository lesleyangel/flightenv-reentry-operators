#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kVehicleRemainingLifeEstimatorOperatorId =
    "reentry.vehicle_remaining_life_estimator.atomic.v1";

json ExecuteVehicleRemainingLifeEstimator(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
