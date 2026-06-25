#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kPodReconstructHeatfluxFieldOperatorId =
    "reentry.pod_reconstruct_heatflux_field.atomic.v1";

json ExecutePodReconstructHeatfluxField(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
