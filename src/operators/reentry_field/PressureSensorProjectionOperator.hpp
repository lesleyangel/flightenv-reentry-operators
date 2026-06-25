#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kPressureSensorProjectionOperatorId =
    "reentry.pressure_sensor_projection.atomic.v1";

json ExecutePressureSensorProjection(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
