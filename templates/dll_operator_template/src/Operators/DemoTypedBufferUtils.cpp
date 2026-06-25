#include "DemoTypedBufferUtils.hpp"

#include <cstring>
#include <new>

namespace flightenv::demo_operator_template {
namespace {

using flightenv::platform::AdapterAbiStatus;
using flightenv::platform::AdapterScalarDType;
using flightenv::platform::AdapterTypedBufferView;

char* DuplicateCString(const std::string& text) {
  char* out = new (std::nothrow) char[text.size() + 1];
  if (out == nullptr) {
    return nullptr;
  }
  std::memcpy(out, text.c_str(), text.size() + 1);
  return out;
}

bool TextEquals(const char* lhs, const char* rhs) {
  return lhs != nullptr && rhs != nullptr && std::strcmp(lhs, rhs) == 0;
}

bool SchemaMatchesOrMissing(const char* actual, const char* expected) {
  // 模板允许 smoke 请求暂时不带 schema_id；生产算子建议改成严格必填校验。
  return actual == nullptr || expected == nullptr || std::strcmp(actual, expected) == 0;
}

bool DtoNameMatchesOrMissing(const char* actual, const char* expected) {
  // 模板允许 smoke 请求暂时不带 dto_name；生产算子建议改成严格必填校验。
  return actual == nullptr || expected == nullptr || std::strcmp(actual, expected) == 0;
}

bool DTypeMatches(AdapterScalarDType actual, AdapterScalarDType expected) {
  return expected == AdapterScalarDType::Unknown || actual == expected;
}

}  // namespace

const AdapterTypedBufferView* FindInputBuffer(
    const flightenv::platform::AdapterTypedExecuteRequestV2& request,
    const DemoInputBufferQuery& query) {
  // 只做通用端口检查：端口名、schema、类型、字节数。
  // 不在这里写“这个输入代表什么物理量”或“这个算子怎么算”。
  if (query.port_id == nullptr || request.inputs == nullptr) {
    return nullptr;
  }

  for (std::uint64_t i = 0; i < request.input_count; ++i) {
    const AdapterTypedBufferView& input = request.inputs[i];
    if (!TextEquals(input.port_id, query.port_id)) {
      continue;
    }
    if (!SchemaMatchesOrMissing(input.schema_id, query.schema_id)) {
      continue;
    }
    if (!DtoNameMatchesOrMissing(input.dto_name, query.dto_name)) {
      continue;
    }
    if (!DTypeMatches(input.dtype, query.dtype)) {
      continue;
    }
    if (input.data == nullptr || input.byte_size < query.min_byte_size) {
      continue;
    }
    return &input;
  }
  return nullptr;
}

AdapterAbiStatus AllocateOutputBuffer(
    const flightenv::platform::AdapterTypedExecuteRequestV2& request,
    const AdapterTypedBufferView& output_request,
    AdapterTypedBufferView& allocated) {
  // 所有输出数据块都必须通过 Runtime allocator 申请。
  // 这样 Runtime 才能统一管理内存、证据、回放和可能的零拷贝生命周期。
  if (request.allocator.allocate == nullptr) {
    return AdapterAbiStatus::FatalError;
  }

  const AdapterAbiStatus status =
      request.allocator.allocate(request.allocator.user, &output_request, &allocated);
  if (status != AdapterAbiStatus::Ok) {
    return status;
  }
  return allocated.data == nullptr ? AdapterAbiStatus::FatalError : AdapterAbiStatus::Ok;
}

AdapterAbiStatus SetSingleOutputResult(
    flightenv::platform::AdapterTypedExecuteResultV2& result,
    const char* operator_id,
    const AdapterTypedBufferView& output) {
  // 这里只创建“结果描述符”。output.data 指向的数据块已经由 Runtime allocator 创建。
  if (operator_id == nullptr) {
    return AdapterAbiStatus::FatalError;
  }

  result.abi_version = flightenv::platform::kAdapterTypedAbiVersion;
  result.response_json =
      DuplicateCString(std::string("{\"status\":\"ok\",\"operator_id\":\"") +
                       operator_id + "\"}");
  result.outputs = new (std::nothrow) AdapterTypedBufferView[1];
  if (result.response_json == nullptr || result.outputs == nullptr) {
    ReleaseResultDescriptors(result);
    return AdapterAbiStatus::FatalError;
  }

  result.outputs[0] = output;
  result.output_count = 1;
  return AdapterAbiStatus::Ok;
}

AdapterAbiStatus ReleaseResultDescriptors(
    flightenv::platform::AdapterTypedExecuteResultV2& result) {
  delete[] const_cast<char*>(result.response_json);
  delete[] result.outputs;
  result.response_json = nullptr;
  result.outputs = nullptr;
  result.output_count = 0;
  return AdapterAbiStatus::Ok;
}

}  // namespace flightenv::demo_operator_template
