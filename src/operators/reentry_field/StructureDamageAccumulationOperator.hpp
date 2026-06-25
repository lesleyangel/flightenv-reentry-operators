#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kStructureDamageAccumulationOperatorId =
    "reentry.structure_damage_accumulation.atomic.v1";

json ExecuteStructureDamageAccumulation(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
