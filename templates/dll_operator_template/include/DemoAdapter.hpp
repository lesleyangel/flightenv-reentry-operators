#pragma once

// DemoAdapter.hpp
//
// 这一层是“DLL adapter 壳”的声明，不放具体算子算法。
// 真实开发时，通常只需要改 DemoAdapterHandle 的成员，以及生命周期函数里的 TODO。
// 平台 ABI 导出函数在 src/DllExports/DemoOperatorDllExports.cpp 中。

#include <FlightEnvPlatform/Adapter/AdapterAbi.hpp>

#include <cstdint>

namespace flightenv::demo_operator_template {

// ===== 必须按你的算子/DLL 修改的标识 =====
// kAdapterId 必须和 adapter registry 里的 adapter_id 一致。
inline constexpr const char* kAdapterId = "adapter.demo.scalar_bundle";

// 当前模板 DLL 演示两个算子共用一个 adapter。operator_id 放在各自算子的头文件里，
// Adapter 只按 operator_id 做路由，不在这里写具体算法。

// 每个 adapter 实例对应一个 handle。这里放 DLL 生命周期状态，不放算子算法。
struct DemoAdapterHandle {
  bool initialized = false;

  // TODO: 真实算子可以在这里放：
  // - 模型句柄
  // - 资源路径和资源缓存
  // - 随机数种子
  // - checkpoint 状态
  // - 多算子的共享上下文
};

// create_v1 转发到这里：创建 DLL 级 handle。
// 开发者通常只改 DemoAdapterHandle 的成员，不改函数签名。
flightenv::platform::AdapterAbiStatus CreateAdapterHandle(void** handle);

// destroy_v1 转发到这里：释放 DLL 级 handle。
// 如果 handle 里放了模型、缓存、线程等资源，释放逻辑写在实现里。
flightenv::platform::AdapterAbiStatus DestroyAdapterHandle(void* handle);

// describe/resolve/initialize/warmup/snapshot/flush/shutdown 转发到这里。
// 这里处理生命周期和资源，不处理每一帧高频端口数据。
flightenv::platform::AdapterAbiStatus HandleLifecycleCall(
    DemoAdapterHandle* handle,
    const char* event,
    char* response_json,
    std::uint64_t* response_json_size);

// execute_v1 转发到这里：旧 JSON 执行兼容入口。
// 新算子的高频输入输出应走 ExecuteTyped。
flightenv::platform::AdapterAbiStatus ExecuteJsonFallback(
    DemoAdapterHandle* handle,
    char* response_json,
    std::uint64_t* response_json_size);

// execute_typed_v2 转发到这里：typed buffer 主入口。
// Adapter 层负责初始化状态检查和 operator_id 路由，具体算法在 Operators 文件里。
flightenv::platform::AdapterAbiStatus ExecuteTyped(
    DemoAdapterHandle* handle,
    const flightenv::platform::AdapterTypedExecuteRequestV2* request,
    flightenv::platform::AdapterTypedExecuteResultV2* result);

// release_typed_result_v2 转发到这里。
// 释放 typed execute 返回的临时 response_json / output descriptors。
flightenv::platform::AdapterAbiStatus ReleaseTypedResult(
    flightenv::platform::AdapterTypedExecuteResultV2* result);

}  // namespace flightenv::demo_operator_template
