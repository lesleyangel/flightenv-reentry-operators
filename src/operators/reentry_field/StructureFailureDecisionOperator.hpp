#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kStructureFailureDecisionOperatorId =
    "reentry.structure_failure_decision.atomic.v1";

json ExecuteStructureFailureDecision(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
