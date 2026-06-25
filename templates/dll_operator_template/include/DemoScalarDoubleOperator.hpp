#pragma once

// DemoScalarDoubleOperator.hpp
//
// 这一层是“具体算子”的声明。每增加一个算子，至少新增一组类似的 .hpp/.cpp。
// 这里不导出 DLL ABI 函数，也不管理 DLL 生命周期，只关心本算子的输入、输出和算法。

#include <FlightEnvPlatform/Adapter/AdapterAbi.hpp>

namespace flightenv::demo_operator_template {

// ===== 必须按对象包 schema / operator spec 修改的标识 =====
inline constexpr const char* kScalarDoubleInputPortId = "x";
inline constexpr const char* kScalarDoubleOutputPortId = "y";
inline constexpr const char* kScalarDoubleOperatorId = "demo.scalar_double.atomic.v1";
inline constexpr const char* kScalarDoubleInputSchemaId = "demo.scalar_input.v1";
inline constexpr const char* kScalarDoubleInputDtoName = "FeFrameDemoScalarInputV1";
inline constexpr const char* kScalarDoubleOutputSchemaId = "demo.scalar_output.v1";
inline constexpr const char* kScalarDoubleOutputDtoName = "FeFrameDemoScalarOutputV1";

// Adapter 路由到乘二算子时调用这个函数。
// 这里是“本算子的执行包装”，不是平台直接 GetProcAddress 的 DLL 导出函数。
// 当前实现会直接展示找输入、申请输出、调用 RunScalarDoubleAlgorithm、设置结果的流程。
flightenv::platform::AdapterAbiStatus ExecuteDemoScalarDoubleOperator(
    const flightenv::platform::AdapterTypedExecuteRequestV2& request,
    flightenv::platform::AdapterTypedExecuteResultV2& result);

// Adapter 释放乘二算子结果时调用这个函数。
// 当前实现会转给 ReleaseResultDescriptors。
flightenv::platform::AdapterAbiStatus ReleaseDemoScalarDoubleResult(
    flightenv::platform::AdapterTypedExecuteResultV2& result);

}  // namespace flightenv::demo_operator_template
