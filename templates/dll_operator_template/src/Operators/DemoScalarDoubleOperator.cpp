#include "DemoScalarDoubleOperator.hpp"

#include <FlightEnvPlatform/Adapter/TypedDtoBridge.hpp>

#include "DemoGeneratedDtos.hpp"

namespace flightenv::demo_operator_template {
namespace {

using flightenv::platform::AdapterAbiStatus;
using flightenv::platform::adapter::AllocatedOutputDto;
using flightenv::platform::adapter::AllocateOutputDto;
using flightenv::platform::adapter::DtoPortBinding;
using flightenv::platform::adapter::MapInputDto;
using flightenv::platform::adapter::ReleaseResultDescriptors;
using flightenv::platform::adapter::SetSingleOutputResult;

const DtoPortBinding kScalarDoubleInputBinding{
    kScalarDoubleInputPortId,
    kScalarDoubleInputSchemaId,
    kScalarDoubleInputDtoName};

const DtoPortBinding kScalarDoubleOutputBinding{
    kScalarDoubleOutputPortId,
    kScalarDoubleOutputSchemaId,
    kScalarDoubleOutputDtoName};

// 这个函数才是“乘二算子”的算法核心。
// 开发者看到的是结构体 DTO，不需要碰 input->data、allocator 或 result.outputs。
// 真实工程中 FeFrameDemoScalarInputV1/OutputV1 应来自 PDK codegen。
AdapterAbiStatus RunScalarDoubleAlgorithm(
    const FeFrameDemoScalarInputV1& input,
    FeFrameDemoScalarOutputV1& output) {
  output.value = 2.0 * input.value;
  return AdapterAbiStatus::Ok;
}

}  // namespace

flightenv::platform::AdapterAbiStatus ExecuteDemoScalarDoubleOperator(
    const flightenv::platform::AdapterTypedExecuteRequestV2& request,
    flightenv::platform::AdapterTypedExecuteResultV2& result) {
  // Adapter 根据 operator_id 路由到这里。
  // 本函数展示通用 DTO bridge 的推荐写法：
  // 1. 按端口/schema/DTO 名字把输入 buffer 映射成 InputDto。
  // 2. 按输出端口/schema/DTO 申请 OutputDto。
  // 3. 调用只看结构体的算法核心。
  // 4. 把输出 DTO 的 buffer 描述符交回 Runtime。

  const auto input =
      MapInputDto<FeFrameDemoScalarInputV1>(request, kScalarDoubleInputBinding);
  if (input.dto == nullptr || input.buffer == nullptr) {
    return AdapterAbiStatus::FatalError;
  }

  AllocatedOutputDto<FeFrameDemoScalarOutputV1> output{};
  const AdapterAbiStatus allocate_status =
      AllocateOutputDto(request, kScalarDoubleOutputBinding, input.buffer->node_id, output);
  if (allocate_status != AdapterAbiStatus::Ok) {
    return allocate_status;
  }

  const AdapterAbiStatus run_status = RunScalarDoubleAlgorithm(*input.dto, *output.dto);
  if (run_status != AdapterAbiStatus::Ok) {
    return run_status;
  }

  return SetSingleOutputResult(result, kScalarDoubleOperatorId, output.buffer);
}

flightenv::platform::AdapterAbiStatus ReleaseDemoScalarDoubleResult(
    flightenv::platform::AdapterTypedExecuteResultV2& result) {
  // Adapter 释放本算子返回值时调用。
  // 当前算子没有额外临时资源，所以只释放通用结果描述符。
  return ReleaseResultDescriptors(result);
}

}  // namespace flightenv::demo_operator_template
