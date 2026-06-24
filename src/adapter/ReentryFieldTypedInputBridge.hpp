#pragma once

#include "FlightEnvPlatform/Adapter/AdapterAbi.hpp"

#include <array>
#include <cstddef>
#include <functional>
#include <map>
#include <optional>
#include <set>
#include <string>
#include <vector>

namespace flightenv::reentry::adapter {

namespace platform = ::flightenv::platform;

struct TypedInputPort {
  std::string buffer_id;
  std::string node_id;
  std::string port_id;
  std::string schema_id;
  std::string dto_name;
  std::string layout_id;
  std::string format;
  std::string value_kind;
  std::string field_name;
  std::vector<double> values;
};

struct TypedInputContext {
  std::map<std::string, TypedInputPort> by_port;
  std::vector<std::string> decoded_ports;
  mutable std::set<std::string> consumed_ports;

  bool empty() const {
    return by_port.empty();
  }
};

struct TypedInputEvidenceSnapshot {
  std::vector<std::string> decoded_ports;
  std::vector<std::string> consumed_ports;
};

using CoefficientCountFn = std::function<int(const std::string& field_name)>;

TypedInputContext BuildTypedInputContext(
    const platform::AdapterTypedExecuteRequestV2* typed_request);

std::vector<double> FieldCoefficients(
    const TypedInputContext* context,
    const std::string& field_name,
    const std::vector<std::string>& accepted_ports,
    const CoefficientCountFn& coefficient_count,
    std::string* source_key);

std::vector<double> ObservationValues(
    const TypedInputContext* context,
    const std::vector<std::string>& accepted_ports);

std::optional<std::array<double, 5>> BallisticState(
    const TypedInputContext* context,
    const std::vector<std::string>& accepted_ports = {
        "state.next",
        "state.ballistic.next",
        "state.current",
        "state.ballistic",
        "state.posterior",
        "state.prior"});

TypedInputEvidenceSnapshot Evidence(const TypedInputContext& context);

}  // namespace flightenv::reentry::adapter
