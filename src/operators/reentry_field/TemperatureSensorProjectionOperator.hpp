#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kTemperatureSensorProjectionOperatorId =
    "reentry.temperature_sensor_projection.atomic.v1";

json ExecuteTemperatureSensorProjection(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
