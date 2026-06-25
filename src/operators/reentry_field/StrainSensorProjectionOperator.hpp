#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kStrainSensorProjectionOperatorId =
    "reentry.strain_sensor_projection.atomic.v1";

json ExecuteStrainSensorProjection(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
