#pragma once

// DemoTypedDtoBridge.hpp
//
// 这是“算子开发者不直接碰内存地址”的通用桥接层。
// 它负责：
// - 按端口/schema/DTO 名字查输入 buffer
// - 校验 buffer 大小和对齐
// - 把 buffer 映射成生成 DTO 指针
// - 为输出 DTO 申请 Runtime 托管 buffer
//
// 这个 bridge 不知道某个 DTO 里面有什么字段，也不知道算法怎么计算。
// 不同结构体类型通过模板参数 T 进入这里，因此它是通用模板。

#include "DemoTypedBufferUtils.hpp"

#include <cstdint>
#include <type_traits>

namespace flightenv::demo_operator_template {

struct DemoDtoPortBinding {
  const char* port_id = nullptr;    // workflow/operator spec 里的端口名。
  const char* schema_id = nullptr;  // domain schema id。
  const char* dto_name = nullptr;   // PDK codegen 生成的 DTO 类型名。
  const char* layout_id = nullptr;  // 可选 layout id；简单 DTO 可为空。
  const char* format = "fe_typed_dto_binary.v1";
};

template <typename T>
struct DemoMappedInputDto {
  const flightenv::platform::AdapterTypedBufferView* buffer = nullptr;
  const T* dto = nullptr;
};

template <typename T>
struct DemoAllocatedOutputDto {
  flightenv::platform::AdapterTypedBufferView buffer{};
  T* dto = nullptr;
};

template <typename T>
bool IsAlignedForDto(const void* data) {
  const auto address = reinterpret_cast<std::uintptr_t>(data);
  return address % alignof(T) == 0;
}

template <typename T>
DemoMappedInputDto<T> MapInputDto(
    const flightenv::platform::AdapterTypedExecuteRequestV2& request,
    const DemoDtoPortBinding& binding) {
  static_assert(std::is_standard_layout<T>::value,
                "DTO mapping requires standard-layout generated structs.");
  static_assert(std::is_trivially_copyable<T>::value,
                "DTO mapping requires trivially-copyable generated structs.");

  const DemoInputBufferQuery query{
      binding.port_id,
      binding.schema_id,
      binding.dto_name,
      flightenv::platform::AdapterScalarDType::Unknown,
      sizeof(T)};
  const auto* buffer = FindInputBuffer(request, query);
  if (buffer == nullptr || !IsAlignedForDto<T>(buffer->data)) {
    return {};
  }

  return DemoMappedInputDto<T>{buffer, static_cast<const T*>(buffer->data)};
}

template <typename T>
flightenv::platform::AdapterAbiStatus AllocateOutputDto(
    const flightenv::platform::AdapterTypedExecuteRequestV2& request,
    const DemoDtoPortBinding& binding,
    const char* node_id,
    DemoAllocatedOutputDto<T>& output) {
  static_assert(std::is_standard_layout<T>::value,
                "DTO mapping requires standard-layout generated structs.");
  static_assert(std::is_trivially_copyable<T>::value,
                "DTO mapping requires trivially-copyable generated structs.");

  flightenv::platform::AdapterTypedBufferView output_request{};
  output_request.node_id = node_id;
  output_request.port_id = binding.port_id;
  output_request.byte_size = sizeof(T);
  output_request.dtype = flightenv::platform::AdapterScalarDType::UInt8;
  output_request.rank = 1;
  output_request.shape[0] = sizeof(T);
  output_request.schema_id = binding.schema_id;
  output_request.dto_name = binding.dto_name;
  output_request.layout_id = binding.layout_id;
  output_request.format = binding.format;
  output_request.flags = flightenv::platform::AdapterTypedBufferFlagRuntimeOwned;

  flightenv::platform::AdapterTypedBufferView allocated{};
  const auto status = AllocateOutputBuffer(request, output_request, allocated);
  if (status != flightenv::platform::AdapterAbiStatus::Ok) {
    return status;
  }
  if (!IsAlignedForDto<T>(allocated.data)) {
    return flightenv::platform::AdapterAbiStatus::FatalError;
  }

  output.buffer = allocated;
  output.dto = static_cast<T*>(allocated.data);
  return flightenv::platform::AdapterAbiStatus::Ok;
}

}  // namespace flightenv::demo_operator_template
