#include "flightenv_operator_bindings/demo_scalar_bundle_dispatch.generated.hpp"

using flightenv::platform::AdapterAbiStatus;
using flightenv::platform::AdapterTypedExecuteRequestV2;
using flightenv::platform::AdapterTypedExecuteResultV2;

extern "C" __declspec(dllexport) AdapterAbiStatus flightenv_adapter_create_v1(void** handle) {
  return flightenv::demo_operator_template::CreateAdapterHandle(handle);
}

extern "C" __declspec(dllexport) AdapterAbiStatus flightenv_adapter_destroy_v1(void* handle) {
  return flightenv::demo_operator_template::DestroyAdapterHandle(handle);
}

#define FLIGHTENV_GENERATED_LIFECYCLE_EXPORT(name, event_name) \
extern "C" __declspec(dllexport) AdapterAbiStatus name( \
    void* handle, \
    const char*, \
    char* response_json, \
    std::uint64_t* response_json_size) { \
  return flightenv::demo_operator_template::HandleLifecycleCall(static_cast<flightenv::demo_operator_template::DemoAdapterHandle*>(handle), event_name, response_json, response_json_size); \
}

FLIGHTENV_GENERATED_LIFECYCLE_EXPORT(flightenv_adapter_describe_v1, "describe")
FLIGHTENV_GENERATED_LIFECYCLE_EXPORT(flightenv_adapter_resolve_v1, "resolve")
FLIGHTENV_GENERATED_LIFECYCLE_EXPORT(flightenv_adapter_initialize_v1, "initialize")
FLIGHTENV_GENERATED_LIFECYCLE_EXPORT(flightenv_adapter_warmup_v1, "warmup")
FLIGHTENV_GENERATED_LIFECYCLE_EXPORT(flightenv_adapter_snapshot_v1, "snapshot")
FLIGHTENV_GENERATED_LIFECYCLE_EXPORT(flightenv_adapter_flush_v1, "flush")
FLIGHTENV_GENERATED_LIFECYCLE_EXPORT(flightenv_adapter_shutdown_v1, "shutdown")

#undef FLIGHTENV_GENERATED_LIFECYCLE_EXPORT

extern "C" __declspec(dllexport) AdapterAbiStatus flightenv_adapter_execute_v1(
    void* handle,
    const char*,
    char* response_json,
    std::uint64_t* response_json_size) {
  return flightenv::demo_operator_template::ExecuteJsonFallback(static_cast<flightenv::demo_operator_template::DemoAdapterHandle*>(handle), response_json, response_json_size);
}

extern "C" __declspec(dllexport) AdapterAbiStatus flightenv_adapter_execute_typed_v2(
    void* handle,
    const AdapterTypedExecuteRequestV2* request,
    AdapterTypedExecuteResultV2* result) {
  return flightenv::demo_operator_template::generated::ExecuteGeneratedOperator(static_cast<flightenv::demo_operator_template::DemoAdapterHandle*>(handle), request, result);
}

extern "C" __declspec(dllexport) AdapterAbiStatus flightenv_adapter_release_typed_result_v2(
    void*,
    AdapterTypedExecuteResultV2* result) {
  return flightenv::demo_operator_template::generated::ReleaseGeneratedResult(result);
}
