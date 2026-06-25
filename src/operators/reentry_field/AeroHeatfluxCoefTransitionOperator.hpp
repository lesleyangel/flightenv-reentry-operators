#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kAeroHeatfluxCoefTransitionOperatorId =
    "reentry.aero_heatflux_coef_transition.atomic.v1";

json ExecuteAeroHeatfluxCoefTransition(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
