#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kOnlineMeasurementSourceOperatorId =
    "reentry.online_measurement_source.atomic.v1";

json ExecuteOnlineMeasurementSource(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
