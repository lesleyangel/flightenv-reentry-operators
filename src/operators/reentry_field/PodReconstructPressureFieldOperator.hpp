#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kPodReconstructPressureFieldOperatorId =
    "reentry.pod_reconstruct_pressure_field.atomic.v1";

json ExecutePodReconstructPressureField(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
