#pragma once

// DemoScalarSquareOperator.hpp
//
// 这是第二个示例算子的声明文件，用来演示一个 DLL 内如何放多个算子。
// 本文件只描述“平方算子”自己的端口、schema、DTO 名字和执行函数；
// 不导出 DLL ABI，也不管理 adapter 生命周期。

#include <FlightEnvPlatform/Adapter/AdapterAbi.hpp>

namespace flightenv::demo_operator_template {

// ===== 必须按对象包 schema / operator spec 修改的标识 =====
inline constexpr const char* kScalarSquareInputPortId = "x";
inline constexpr const char* kScalarSquareOutputPortId = "z";
inline constexpr const char* kScalarSquareOperatorId = "demo.scalar_square.atomic.v1";
inline constexpr const char* kScalarSquareInputSchemaId = "demo.scalar_input.v1";
inline constexpr const char* kScalarSquareInputDtoName = "FeFrameDemoScalarInputV1";
inline constexpr const char* kScalarSquareOutputSchemaId = "demo.scalar_square_output.v1";
inline constexpr const char* kScalarSquareOutputDtoName = "FeFrameDemoScalarSquareOutputV1";

// Adapter 路由到平方算子时调用这个函数。
// 这里是“本算子的执行包装”，不是平台直接 GetProcAddress 的 DLL 导出函数。
// 当前实现会直接展示找输入、申请输出、调用 RunScalarSquareAlgorithm、设置结果的流程。
flightenv::platform::AdapterAbiStatus ExecuteDemoScalarSquareOperator(
    const flightenv::platform::AdapterTypedExecuteRequestV2& request,
    flightenv::platform::AdapterTypedExecuteResultV2& result);

// Adapter 释放平方算子结果时调用这个函数。
// 当前实现会转给 ReleaseResultDescriptors。
flightenv::platform::AdapterAbiStatus ReleaseDemoScalarSquareResult(
    flightenv::platform::AdapterTypedExecuteResultV2& result);

}  // namespace flightenv::demo_operator_template
