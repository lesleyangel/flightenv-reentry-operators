#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kPodReconstructStrainFieldOperatorId =
    "reentry.pod_reconstruct_strain_field.atomic.v1";

json ExecutePodReconstructStrainField(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
