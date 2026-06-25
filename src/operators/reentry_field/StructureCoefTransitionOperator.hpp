#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kStructureCoefTransitionOperatorId =
    "reentry.structure_coef_transition.atomic.v1";

json ExecuteStructureCoefTransition(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
