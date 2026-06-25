#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

inline constexpr const char* kTpsAblationAccumulationOperatorId =
    "reentry.tps_ablation_accumulation.atomic.v1";

json ExecuteTpsAblationAccumulation(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
