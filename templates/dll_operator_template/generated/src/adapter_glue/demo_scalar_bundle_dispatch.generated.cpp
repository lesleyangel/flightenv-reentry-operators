#include "flightenv_operator_bindings/demo_scalar_bundle_dispatch.generated.hpp"

#include <FlightEnvPlatform/Adapter/OperatorLifecycle.hpp>

#include "DemoScalarDoubleOperator.hpp"
#include "flightenv_operator_bindings/DemoScalarDoubleBinding.generated.hpp"
#include "DemoScalarSquareOperator.hpp"
#include "flightenv_operator_bindings/DemoScalarSquareBinding.generated.hpp"

namespace flightenv::demo_operator_template::generated {
namespace {
using flightenv::platform::adapter::OperatorRoute;
const OperatorRoute kOperatorRoutes[] = {
  {kDemoScalarDoubleOperatorId, &ExecuteDemoScalarDoubleOperator, &ReleaseDemoScalarDoubleResult},
  {kDemoScalarSquareOperatorId, &ExecuteDemoScalarSquareOperator, &ReleaseDemoScalarSquareResult},
};
}  // namespace

const char* OperatorIdsJson() {
  return R"flightenv(["demo.scalar_double.atomic.v1", "demo.scalar_square.atomic.v1"])flightenv";
}

flightenv::platform::AdapterAbiStatus ExecuteGeneratedOperator(
    DemoAdapterHandle* handle,
    const flightenv::platform::AdapterTypedExecuteRequestV2* request,
    flightenv::platform::AdapterTypedExecuteResultV2* result) {
  if (handle == nullptr || request == nullptr || result == nullptr) {
    return flightenv::platform::AdapterAbiStatus::FatalError;
  }
  if (!handle->initialized) {
    return flightenv::platform::AdapterAbiStatus::RetryableError;
  }
  const OperatorRoute* route =
      flightenv::platform::adapter::FindRouteByRequest(*request, kOperatorRoutes);
  if (route == nullptr || route->execute == nullptr) {
    return flightenv::platform::AdapterAbiStatus::FatalError;
  }
  return route->execute(*request, *result);
}

flightenv::platform::AdapterAbiStatus ReleaseGeneratedResult(
    flightenv::platform::AdapterTypedExecuteResultV2* result) {
  if (result == nullptr) {
    return flightenv::platform::AdapterAbiStatus::Ok;
  }
  const OperatorRoute* route =
      flightenv::platform::adapter::FindRouteByResponse(*result, kOperatorRoutes);
  if (route != nullptr && route->release != nullptr) {
    return route->release(*result);
  }
  return kOperatorRoutes[0].release(*result);
}

}  // namespace flightenv::demo_operator_template::generated
