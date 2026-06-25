#pragma once

// DemoTypedBufferUtils.hpp
//
// 这个文件只放“平台 typed buffer 层面的通用小工具”。
// 它不理解某个算子是不是一元标量、多输入、场重构、状态转移；
// 它只负责更抽象的共同动作：
// - 在 request.inputs 中查找端口
// - 调 Runtime allocator 申请输出 buffer
// - 创建 result.response_json / result.outputs 描述符
// - 释放 result 描述符
//
// 具体算子的完整执行脉络仍放在各自 Operator.cpp 里，便于开发者阅读。

#include <FlightEnvPlatform/Adapter/AdapterAbi.hpp>

#include <cstdint>
#include <string>

namespace flightenv::demo_operator_template {

struct DemoInputBufferQuery {
  const char* port_id = nullptr;       // 要找的输入端口名。
  const char* schema_id = nullptr;     // 期望 schema；模板允许输入缺省 schema。
  const char* dto_name = nullptr;      // 期望 DTO 名字；模板允许输入缺省 dto_name。
  flightenv::platform::AdapterScalarDType dtype =
      flightenv::platform::AdapterScalarDType::Unknown;  // 期望标量类型。
  std::uint64_t min_byte_size = 0;     // 至少需要的字节数。
};

// 从 request.inputs 中查找满足 port/schema/dtype/size 的输入 buffer。
// 这是通用端口查找工具，不知道具体算子怎么算。
const flightenv::platform::AdapterTypedBufferView* FindInputBuffer(
    const flightenv::platform::AdapterTypedExecuteRequestV2& request,
    const DemoInputBufferQuery& query);

// 向 Runtime allocator 申请输出 buffer。
// 算子自己构造 output_request，本函数只负责调用 allocator 并做基础错误处理。
flightenv::platform::AdapterAbiStatus AllocateOutputBuffer(
    const flightenv::platform::AdapterTypedExecuteRequestV2& request,
    const flightenv::platform::AdapterTypedBufferView& output_request,
    flightenv::platform::AdapterTypedBufferView& allocated);

// 给 result 填一个输出描述符和一段最小 response_json。
// 注意：output.data 的数据块由 Runtime allocator 管，本函数只 new 描述符数组。
flightenv::platform::AdapterAbiStatus SetSingleOutputResult(
    flightenv::platform::AdapterTypedExecuteResultV2& result,
    const char* operator_id,
    const flightenv::platform::AdapterTypedBufferView& output);

// 释放 SetSingleOutputResult 创建的临时描述符。
// 不释放 output.data，因为那块数据属于 Runtime allocator。
flightenv::platform::AdapterAbiStatus ReleaseResultDescriptors(
    flightenv::platform::AdapterTypedExecuteResultV2& result);

}  // namespace flightenv::demo_operator_template
