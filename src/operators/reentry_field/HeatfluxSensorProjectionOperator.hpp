#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kHeatfluxSensorProjectionOperatorId =
    "reentry.heatflux_sensor_projection.atomic.v1";

json ExecuteHeatfluxSensorProjection(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
