#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kShellFailureDecisionOperatorId =
    "reentry.shell_failure_decision.atomic.v1";

json ExecuteShellFailureDecision(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
