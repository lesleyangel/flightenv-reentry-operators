#include "DemoAdapter.hpp"

// DemoOperatorDllExports.cpp
//
// 这个文件只放平台要求的 extern "C" DLL 导出函数。
// 不要在这里写算法，也不要在这里解析对象资源。
// Runtime 用固定导出名 GetProcAddress，所以函数名不要改。

using flightenv::platform::AdapterAbiStatus;
using flightenv::platform::AdapterTypedExecuteRequestV2;
using flightenv::platform::AdapterTypedExecuteResultV2;
using flightenv::demo_operator_template::DemoAdapterHandle;

extern "C" __declspec(dllexport) AdapterAbiStatus
flightenv_adapter_create_v1(void** handle) {
  // 平台加载 DLL 后首先调用：创建一个 adapter 实例句柄。
  // 算子开发者通常只需要改 DemoAdapterHandle 的成员，不改这个导出函数。
  return flightenv::demo_operator_template::CreateAdapterHandle(handle);
}

extern "C" __declspec(dllexport) AdapterAbiStatus
flightenv_adapter_destroy_v1(void* handle) {
  // 平台卸载或结束作业时调用：销毁 create 阶段创建的句柄。
  // 这里继续转发给 Adapter 层，真正释放逻辑在 DestroyAdapterHandle。
  return flightenv::demo_operator_template::DestroyAdapterHandle(handle);
}

extern "C" __declspec(dllexport) AdapterAbiStatus
flightenv_adapter_describe_v1(
    void* handle,
    const char*,
    char* response_json,
    std::uint64_t* response_json_size) {
  // 平台询问 DLL “你支持什么能力”。这里不写算法，只返回能力描述 JSON。
  return flightenv::demo_operator_template::HandleLifecycleCall(
      static_cast<DemoAdapterHandle*>(handle),
      "describe",
      response_json,
      response_json_size);
}

extern "C" __declspec(dllexport) AdapterAbiStatus
flightenv_adapter_resolve_v1(
    void* handle,
    const char*,
    char* response_json,
    std::uint64_t* response_json_size) {
  // 平台要求 adapter 检查资源、模型、路径等是否可解析。
  // 真实工程中可以在 Adapter 层根据对象资源绑定做路径检查。
  return flightenv::demo_operator_template::HandleLifecycleCall(
      static_cast<DemoAdapterHandle*>(handle),
      "resolve",
      response_json,
      response_json_size);
}

extern "C" __declspec(dllexport) AdapterAbiStatus
flightenv_adapter_initialize_v1(
    void* handle,
    const char*,
    char* response_json,
    std::uint64_t* response_json_size) {
  // 平台开始运行前调用：加载模型、缓存资源、初始化内部状态。
  // 注意：初始化参数可以走 JSON；高频端口数据不要走 JSON。
  return flightenv::demo_operator_template::HandleLifecycleCall(
      static_cast<DemoAdapterHandle*>(handle),
      "initialize",
      response_json,
      response_json_size);
}

extern "C" __declspec(dllexport) AdapterAbiStatus
flightenv_adapter_warmup_v1(
    void* handle,
    const char*,
    char* response_json,
    std::uint64_t* response_json_size) {
  // 可选预热阶段：例如跑一次小输入、预分配缓存、检查模型可调用。
  return flightenv::demo_operator_template::HandleLifecycleCall(
      static_cast<DemoAdapterHandle*>(handle),
      "warmup",
      response_json,
      response_json_size);
}

extern "C" __declspec(dllexport) AdapterAbiStatus
flightenv_adapter_execute_v1(
    void* handle,
    const char*,
    char* response_json,
    std::uint64_t* response_json_size) {
  // 旧 JSON 执行入口。模板保留它是为了兼容 ABI。
  // 新算子的高频输入输出应走下面的 flightenv_adapter_execute_typed_v2。
  return flightenv::demo_operator_template::ExecuteJsonFallback(
      static_cast<DemoAdapterHandle*>(handle),
      response_json,
      response_json_size);
}

extern "C" __declspec(dllexport) AdapterAbiStatus
flightenv_adapter_execute_typed_v2(
    void* handle,
    const AdapterTypedExecuteRequestV2* request,
    AdapterTypedExecuteResultV2* result) {
  // 新 typed buffer 主入口：平台把端口输入以结构化 buffer 传进来。
  // 本函数只转发给 Adapter 层 ExecuteTyped，由它按 operator_id 找具体算子。
  return flightenv::demo_operator_template::ExecuteTyped(
      static_cast<DemoAdapterHandle*>(handle),
      request,
      result);
}

extern "C" __declspec(dllexport) AdapterAbiStatus
flightenv_adapter_release_typed_result_v2(
    void*,
    AdapterTypedExecuteResultV2* result) {
  // execute_typed_v2 返回后，平台调用它释放“结果描述符”。
  // 注意：这里通常不释放 runtime allocator 管理的数据块，只释放 operator new 的描述对象。
  return flightenv::demo_operator_template::ReleaseTypedResult(result);
}

extern "C" __declspec(dllexport) AdapterAbiStatus
flightenv_adapter_snapshot_v1(
    void* handle,
    const char*,
    char* response_json,
    std::uint64_t* response_json_size) {
  // 平台要求 adapter 给出快照。真实工程可返回 checkpoint 或 evidence 引用。
  return flightenv::demo_operator_template::HandleLifecycleCall(
      static_cast<DemoAdapterHandle*>(handle),
      "snapshot",
      response_json,
      response_json_size);
}

extern "C" __declspec(dllexport) AdapterAbiStatus
flightenv_adapter_flush_v1(
    void* handle,
    const char*,
    char* response_json,
    std::uint64_t* response_json_size) {
  // 平台要求 adapter 刷新异步输出，例如日志、缓存、落盘队列。
  return flightenv::demo_operator_template::HandleLifecycleCall(
      static_cast<DemoAdapterHandle*>(handle),
      "flush",
      response_json,
      response_json_size);
}

extern "C" __declspec(dllexport) AdapterAbiStatus
flightenv_adapter_shutdown_v1(
    void* handle,
    const char*,
    char* response_json,
    std::uint64_t* response_json_size) {
  // 平台结束 adapter 会话时调用。真实工程中释放 initialize 阶段打开的模型和资源。
  return flightenv::demo_operator_template::HandleLifecycleCall(
      static_cast<DemoAdapterHandle*>(handle),
      "shutdown",
      response_json,
      response_json_size);
}
