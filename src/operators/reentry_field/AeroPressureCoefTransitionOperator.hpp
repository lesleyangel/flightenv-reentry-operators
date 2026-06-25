#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kAeroPressureCoefTransitionOperatorId =
    "reentry.aero_pressure_coef_transition.atomic.v1";

json ExecuteAeroPressureCoefTransition(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
