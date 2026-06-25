#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kBallisticObservationOperatorId =
    "reentry.ballistic_observation.atomic.v1";

json ExecuteBallisticObservation(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
