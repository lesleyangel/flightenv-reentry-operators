#include "DemoAdapter.hpp"

#include "flightenv_operator_bindings/demo_scalar_bundle_dispatch.generated.hpp"

#include <cstring>
#include <new>
#include <string>

namespace flightenv::demo_operator_template {
namespace {

using flightenv::platform::AdapterAbiStatus;

// 写生命周期 JSON 响应。高频算子输入输出不走这里，只走 typed buffer。
AdapterAbiStatus WriteJsonResponse(
    const std::string& json,
    char* response_json,
    std::uint64_t* response_json_size) {
  if (response_json_size == nullptr) {
    return AdapterAbiStatus::FatalError;
  }

  const std::uint64_t required = static_cast<std::uint64_t>(json.size() + 1);
  if (response_json == nullptr || *response_json_size < required) {
    *response_json_size = required;
    return AdapterAbiStatus::BufferTooSmall;
  }

  std::memcpy(response_json, json.c_str(), required);
  *response_json_size = required;
  return AdapterAbiStatus::Ok;
}

std::string LifecycleJson(const char* event, bool initialized) {
  return std::string("{\"status\":\"ok\",\"event\":\"") + event +
         "\",\"adapter_id\":\"" + kAdapterId +
         "\",\"operator_ids\":" + generated::OperatorIdsJson() +
         ",\"initialized\":" + (initialized ? "true" : "false") +
         ",\"typed_execute\":true}";
}

}  // namespace

AdapterAbiStatus CreateAdapterHandle(void** handle) {
  if (handle == nullptr) {
    return AdapterAbiStatus::FatalError;
  }
  *handle = new (std::nothrow) DemoAdapterHandle();
  return *handle == nullptr ? AdapterAbiStatus::FatalError : AdapterAbiStatus::Ok;
}

AdapterAbiStatus DestroyAdapterHandle(void* handle) {
  delete static_cast<DemoAdapterHandle*>(handle);
  return AdapterAbiStatus::Ok;
}

AdapterAbiStatus HandleLifecycleCall(
    DemoAdapterHandle* handle,
    const char* event,
    char* response_json,
    std::uint64_t* response_json_size) {
  if (handle == nullptr || event == nullptr) {
    return WriteJsonResponse(
        "{\"status\":\"error\",\"message\":\"null adapter handle or event\"}",
        response_json,
        response_json_size);
  }

  // Demo 只演示最小生命周期。真实算子可在 initialize/resolve 阶段加载模型和资源。
  if (std::strcmp(event, "initialize") == 0) {
    handle->initialized = true;
  }
  if (std::strcmp(event, "shutdown") == 0) {
    handle->initialized = false;
  }

  return WriteJsonResponse(
      LifecycleJson(event, handle->initialized),
      response_json,
      response_json_size);
}

AdapterAbiStatus ExecuteJsonFallback(
    DemoAdapterHandle* handle,
    char* response_json,
    std::uint64_t* response_json_size) {
  if (handle == nullptr) {
    return AdapterAbiStatus::FatalError;
  }

  return WriteJsonResponse(
      "{\"status\":\"ok\",\"event\":\"execute_json_fallback\",\"message\":\"typed_v2 is the primary data path\"}",
      response_json,
      response_json_size);
}

AdapterAbiStatus ExecuteTyped(
    DemoAdapterHandle* handle,
    const flightenv::platform::AdapterTypedExecuteRequestV2* request,
    flightenv::platform::AdapterTypedExecuteResultV2* result) {
  // 算子选择和 release 路由由 PDK 生成的 dispatch 负责；Adapter 手写层不再维护分发表。
  return generated::ExecuteGeneratedOperator(handle, request, result);
}

AdapterAbiStatus ReleaseTypedResult(
    flightenv::platform::AdapterTypedExecuteResultV2* result) {
  return generated::ReleaseGeneratedResult(result);
}

}  // namespace flightenv::demo_operator_template
