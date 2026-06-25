#include "flightenv_operator_bindings/demo_scalar_bundle_dispatch.generated.hpp"

#include "DemoScalarDoubleOperator.hpp"
#include "flightenv_operator_bindings/DemoScalarDoubleBinding.generated.hpp"
#include "DemoScalarSquareOperator.hpp"
#include "flightenv_operator_bindings/DemoScalarSquareBinding.generated.hpp"

#include <cstring>

namespace flightenv::demo_operator_template::generated {
namespace {
bool TextContains(const char* text, const char* needle) {
  return text != nullptr && needle != nullptr && std::strstr(text, needle) != nullptr;
}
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
  if (TextContains(request->request_json, kDemoScalarDoubleOperatorId)) {
    return ExecuteDemoScalarDoubleOperator(*request, *result);
  }
  if (TextContains(request->request_json, kDemoScalarSquareOperatorId)) {
    return ExecuteDemoScalarSquareOperator(*request, *result);
  }
  if (request->request_json == nullptr) {
    return ExecuteDemoScalarDoubleOperator(*request, *result);
  }
  return flightenv::platform::AdapterAbiStatus::FatalError;
}

flightenv::platform::AdapterAbiStatus ReleaseGeneratedResult(
    flightenv::platform::AdapterTypedExecuteResultV2* result) {
  if (result == nullptr) {
    return flightenv::platform::AdapterAbiStatus::Ok;
  }
  if (TextContains(result->response_json, kDemoScalarDoubleOperatorId)) {
    return ReleaseDemoScalarDoubleResult(*result);
  }
  if (TextContains(result->response_json, kDemoScalarSquareOperatorId)) {
    return ReleaseDemoScalarSquareResult(*result);
  }
  return ReleaseDemoScalarDoubleResult(*result);
}

}  // namespace flightenv::demo_operator_template::generated
