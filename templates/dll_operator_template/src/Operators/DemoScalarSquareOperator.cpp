#include "DemoScalarSquareOperator.hpp"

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

const DtoPortBinding kScalarSquareInputBinding{
    kScalarSquareInputPortId,
    kScalarSquareInputSchemaId,
    kScalarSquareInputDtoName};

const DtoPortBinding kScalarSquareOutputBinding{
    kScalarSquareOutputPortId,
    kScalarSquareOutputSchemaId,
    kScalarSquareOutputDtoName};

// 这个函数才是“平方算子”的算法核心。
// 输入 DTO 和输出 DTO 类型可以不同；bridge 负责把 typed buffer 映射成这些结构体。
AdapterAbiStatus RunScalarSquareAlgorithm(
    const FeFrameDemoScalarInputV1& input,
    FeFrameDemoScalarSquareOutputV1& output) {
  output.value = input.value * input.value;
  return AdapterAbiStatus::Ok;
}

}  // namespace

flightenv::platform::AdapterAbiStatus ExecuteDemoScalarSquareOperator(
    const flightenv::platform::AdapterTypedExecuteRequestV2& request,
    flightenv::platform::AdapterTypedExecuteResultV2& result) {
  // Adapter 根据 operator_id 路由到这里。
  // 这和乘二算子是同一套路：MapInputDto -> AllocateOutputDto -> RunAlgorithm -> Result。

  const auto input =
      MapInputDto<FeFrameDemoScalarInputV1>(request, kScalarSquareInputBinding);
  if (input.dto == nullptr || input.buffer == nullptr) {
    return AdapterAbiStatus::FatalError;
  }

  AllocatedOutputDto<FeFrameDemoScalarSquareOutputV1> output{};
  const AdapterAbiStatus allocate_status =
      AllocateOutputDto(request, kScalarSquareOutputBinding, input.buffer->node_id, output);
  if (allocate_status != AdapterAbiStatus::Ok) {
    return allocate_status;
  }

  const AdapterAbiStatus run_status = RunScalarSquareAlgorithm(*input.dto, *output.dto);
  if (run_status != AdapterAbiStatus::Ok) {
    return run_status;
  }

  return SetSingleOutputResult(result, kScalarSquareOperatorId, output.buffer);
}

flightenv::platform::AdapterAbiStatus ReleaseDemoScalarSquareResult(
    flightenv::platform::AdapterTypedExecuteResultV2& result) {
  // Adapter 释放本算子返回值时调用。
  // 当前算子没有额外临时资源，所以只释放通用结果描述符。
  return ReleaseResultDescriptors(result);
}

}  // namespace flightenv::demo_operator_template
