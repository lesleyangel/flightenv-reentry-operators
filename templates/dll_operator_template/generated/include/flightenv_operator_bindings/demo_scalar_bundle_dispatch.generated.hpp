#pragma once

// Generated adapter dispatch declarations. Do not edit by hand.
#include "DemoAdapter.hpp"

namespace flightenv::demo_operator_template::generated {
const char* OperatorIdsJson();
flightenv::platform::AdapterAbiStatus ExecuteGeneratedOperator(
    DemoAdapterHandle* handle,
    const flightenv::platform::AdapterTypedExecuteRequestV2* request,
    flightenv::platform::AdapterTypedExecuteResultV2* result);
flightenv::platform::AdapterAbiStatus ReleaseGeneratedResult(
    flightenv::platform::AdapterTypedExecuteResultV2* result);
}  // namespace flightenv::demo_operator_template::generated

// adapter_id: adapter.demo.scalar_bundle
// generated_stem: demo_scalar_bundle
