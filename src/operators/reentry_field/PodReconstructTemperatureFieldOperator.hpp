#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kPodReconstructTemperatureFieldOperatorId =
    "reentry.pod_reconstruct_temperature_field.atomic.v1";

json ExecutePodReconstructTemperatureField(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
