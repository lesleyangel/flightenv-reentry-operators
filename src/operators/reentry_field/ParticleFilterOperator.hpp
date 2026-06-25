#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kParticleFilterOperatorId =
    "reentry.particle_filter.atomic.v1";

json ExecuteParticleFilter(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
