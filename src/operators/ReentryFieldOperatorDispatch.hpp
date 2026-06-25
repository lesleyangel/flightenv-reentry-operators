#pragma once

#include "ReentryFieldOperatorRuntime.hpp"

namespace flightenv::reentry::operators {

json ExecuteFieldOperator(const FieldOperatorExecutionContext& context);

}  // namespace flightenv::reentry::operators
