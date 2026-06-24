#include "ReentryFieldTypedInputBridge.hpp"

#include "fe_typed_dto_c.h"

#include <algorithm>
#include <cstring>
#include <utility>

namespace flightenv::reentry::adapter {
namespace {

std::string CStringOrEmpty(const char* value) {
  return value == nullptr ? std::string() : std::string(value);
}

template <typename Frame>
std::vector<double> BoundedFrameValues(const platform::AdapterTypedBufferView& view) {
  if (view.data == nullptr || view.byte_size < sizeof(Frame)) {
    return {};
  }
  Frame frame{};
  std::memcpy(&frame, view.data, sizeof(Frame));
  const std::size_t capacity = sizeof(frame.value.values) / sizeof(frame.value.values[0]);
  const std::size_t count = std::min<std::size_t>(frame.value.size, capacity);
  return std::vector<double>(frame.value.values,
                             frame.value.values + static_cast<std::ptrdiff_t>(count));
}

std::vector<double> Float64VectorValues(const platform::AdapterTypedBufferView& view) {
  if (view.data == nullptr ||
      view.dtype != platform::AdapterScalarDType::Float64 ||
      view.byte_size < sizeof(double)) {
    return {};
  }
  std::size_t count = static_cast<std::size_t>(view.byte_size / sizeof(double));
  if (view.rank > 0 && view.shape[0] > 0) {
    count = std::min<std::size_t>(count, static_cast<std::size_t>(view.shape[0]));
  }
  const double* first = static_cast<const double*>(view.data);
  return std::vector<double>(first, first + static_cast<std::ptrdiff_t>(count));
}

std::vector<double> BallisticStateValues(const platform::AdapterTypedBufferView& view) {
  if (view.data == nullptr || view.byte_size < sizeof(FeFrameReentryBallisticStateV1)) {
    return {};
  }
  FeFrameReentryBallisticStateV1 frame{};
  std::memcpy(&frame, view.data, sizeof(frame));
  return {frame.value.time, frame.value.h, frame.value.ma, frame.value.alpha, frame.value.q};
}

bool TryDecodeTypedInputPort(const platform::AdapterTypedBufferView& view,
                             TypedInputPort& decoded) {
  decoded.buffer_id = CStringOrEmpty(view.buffer_id);
  decoded.node_id = CStringOrEmpty(view.node_id);
  decoded.port_id = CStringOrEmpty(view.port_id);
  decoded.schema_id = CStringOrEmpty(view.schema_id);
  decoded.dto_name = CStringOrEmpty(view.dto_name);
  decoded.layout_id = CStringOrEmpty(view.layout_id);
  decoded.format = CStringOrEmpty(view.format);

  const std::string& schema = decoded.schema_id;
  const std::string& dto = decoded.dto_name;
  if (schema == "reentry.aero_pressure_coef.v1" &&
      dto == "FeFrameReentryAeroPressureCoefV1") {
    decoded.value_kind = "coefficients";
    decoded.field_name = "pressure";
    decoded.values = BoundedFrameValues<FeFrameReentryAeroPressureCoefV1>(view);
  } else if (schema == "reentry.aero_heatflux_coef.v1" &&
             dto == "FeFrameReentryAeroHeatfluxCoefV1") {
    decoded.value_kind = "coefficients";
    decoded.field_name = "heatflux";
    decoded.values = BoundedFrameValues<FeFrameReentryAeroHeatfluxCoefV1>(view);
  } else if (schema == "reentry.structure_strain_coef.v1" &&
             dto == "FeFrameReentryStructureStrainCoefV1") {
    decoded.value_kind = "coefficients";
    decoded.field_name = "strain";
    decoded.values = BoundedFrameValues<FeFrameReentryStructureStrainCoefV1>(view);
  } else if (schema == "reentry.structure_temperature_coef.v1" &&
             dto == "FeFrameReentryStructureTemperatureCoefV1") {
    decoded.value_kind = "coefficients";
    decoded.field_name = "temperature";
    decoded.values = BoundedFrameValues<FeFrameReentryStructureTemperatureCoefV1>(view);
  } else if (schema == "reentry.ballistic_observation.v1" &&
             dto == "FeFrameReentryBallisticObservationV1") {
    decoded.value_kind = "observation";
    decoded.field_name = "ballistic";
    decoded.values = BoundedFrameValues<FeFrameReentryBallisticObservationV1>(view);
  } else if (schema == "reentry.pressure_sensor_observation.v1" &&
             dto == "FeFrameReentryPressureSensorObservationV1") {
    decoded.value_kind = "observation";
    decoded.field_name = "pressure";
    decoded.values = BoundedFrameValues<FeFrameReentryPressureSensorObservationV1>(view);
  } else if (schema == "reentry.heatflux_sensor_observation.v1" &&
             dto == "FeFrameReentryHeatfluxSensorObservationV1") {
    decoded.value_kind = "observation";
    decoded.field_name = "heatflux";
    decoded.values = BoundedFrameValues<FeFrameReentryHeatfluxSensorObservationV1>(view);
  } else if (schema == "reentry.strain_sensor_observation.v1" &&
             dto == "FeFrameReentryStrainSensorObservationV1") {
    decoded.value_kind = "observation";
    decoded.field_name = "strain";
    decoded.values = BoundedFrameValues<FeFrameReentryStrainSensorObservationV1>(view);
  } else if (schema == "reentry.temperature_sensor_observation.v1" &&
             dto == "FeFrameReentryTemperatureSensorObservationV1") {
    decoded.value_kind = "observation";
    decoded.field_name = "temperature";
    decoded.values = BoundedFrameValues<FeFrameReentryTemperatureSensorObservationV1>(view);
  } else if (schema == "reentry.ballistic_state.v1" &&
             dto == "FeFrameReentryBallisticStateV1") {
    decoded.value_kind = "ballistic_state";
    decoded.field_name = "ballistic";
    decoded.values = BallisticStateValues(view);
  } else if (decoded.format == "platform_state_snapshot.float64_vector.v1" ||
             decoded.format == "platform_observation_snapshot.float64_vector.v1") {
    decoded.value_kind =
        decoded.format == "platform_state_snapshot.float64_vector.v1"
            ? "state_vector"
            : "observation";
    decoded.values = Float64VectorValues(view);
  }
  return !decoded.port_id.empty() && !decoded.value_kind.empty() && !decoded.values.empty();
}

bool PortAccepted(const std::string& port_id, const std::vector<std::string>& accepted_ports) {
  return accepted_ports.empty() ||
         std::find(accepted_ports.begin(), accepted_ports.end(), port_id) != accepted_ports.end();
}

const TypedInputPort* FindTypedInputPort(const TypedInputContext* context,
                                         const std::vector<std::string>& accepted_ports,
                                         const std::string& value_kind = std::string(),
                                         const std::string& field_name = std::string()) {
  if (context == nullptr || context->empty()) {
    return nullptr;
  }
  for (const std::string& port_id : accepted_ports) {
    const auto it = context->by_port.find(port_id);
    if (it == context->by_port.end()) {
      continue;
    }
    const TypedInputPort& port = it->second;
    if (!value_kind.empty() && port.value_kind != value_kind) {
      continue;
    }
    if (!field_name.empty() && port.field_name != field_name) {
      continue;
    }
    return &port;
  }
  for (const auto& item : context->by_port) {
    const TypedInputPort& port = item.second;
    if (!PortAccepted(port.port_id, accepted_ports)) {
      continue;
    }
    if (!value_kind.empty() && port.value_kind != value_kind) {
      continue;
    }
    if (!field_name.empty() && port.field_name != field_name) {
      continue;
    }
    return &port;
  }
  return nullptr;
}

void MarkTypedInputConsumed(const TypedInputContext* context, const TypedInputPort* port) {
  if (context != nullptr && port != nullptr && !port->port_id.empty()) {
    context->consumed_ports.insert(port->port_id);
  }
}

std::size_t CompositeStateFieldOffset(const std::string& field_name,
                                      const CoefficientCountFn& coefficient_count) {
  std::size_t offset = 5;
  for (const std::string& name : {"pressure", "heatflux", "strain", "temperature"}) {
    if (name == field_name) {
      return offset;
    }
    offset += static_cast<std::size_t>(std::max(1, coefficient_count(name)));
  }
  return offset;
}

std::vector<double> SliceCompositeStateField(const std::vector<double>& state_vector,
                                             const std::string& field_name,
                                             const CoefficientCountFn& coefficient_count) {
  const std::size_t offset = CompositeStateFieldOffset(field_name, coefficient_count);
  const std::size_t count =
      static_cast<std::size_t>(std::max(1, coefficient_count(field_name)));
  if (offset >= state_vector.size()) {
    return {};
  }
  const std::size_t actual = std::min(count, state_vector.size() - offset);
  std::vector<double> values(
      state_vector.begin() + static_cast<std::ptrdiff_t>(offset),
      state_vector.begin() + static_cast<std::ptrdiff_t>(offset + actual));
  while (values.size() < count) {
    values.push_back(0.0);
  }
  return values;
}

}  // namespace

TypedInputContext BuildTypedInputContext(
    const platform::AdapterTypedExecuteRequestV2* typed_request) {
  TypedInputContext context;
  if (typed_request == nullptr || typed_request->inputs == nullptr) {
    return context;
  }
  for (std::uint64_t i = 0; i < typed_request->input_count; ++i) {
    TypedInputPort decoded;
    if (!TryDecodeTypedInputPort(typed_request->inputs[i], decoded)) {
      continue;
    }
    context.decoded_ports.push_back(decoded.port_id);
    context.by_port[decoded.port_id] = std::move(decoded);
  }
  return context;
}

std::vector<double> FieldCoefficients(
    const TypedInputContext* context,
    const std::string& field_name,
    const std::vector<std::string>& accepted_ports,
    const CoefficientCountFn& coefficient_count,
    std::string* source_key) {
  const TypedInputPort* port =
      FindTypedInputPort(context, accepted_ports, "coefficients", field_name);
  if (port != nullptr) {
    MarkTypedInputConsumed(context, port);
    if (source_key != nullptr) {
      *source_key = port->port_id + "@typed-buffer";
    }
    return port->values;
  }
  if (PortAccepted("state.posterior", accepted_ports) ||
      PortAccepted("state.prior", accepted_ports)) {
    const TypedInputPort* state_port =
        FindTypedInputPort(context, {"state.posterior", "state.prior"}, "state_vector");
    if (state_port != nullptr) {
      std::vector<double> values =
          SliceCompositeStateField(state_port->values, field_name, coefficient_count);
      if (!values.empty()) {
        MarkTypedInputConsumed(context, state_port);
        if (source_key != nullptr) {
          *source_key = state_port->port_id + "@typed-buffer:" + field_name;
        }
        return values;
      }
    }
  }
  return {};
}

std::vector<double> ObservationValues(
    const TypedInputContext* context,
    const std::vector<std::string>& accepted_ports) {
  std::vector<double> values;
  if (context == nullptr || context->empty()) {
    return values;
  }
  std::set<std::string> appended;
  const auto append_port = [&](const TypedInputPort& port) {
    if (port.value_kind != "observation" ||
        !PortAccepted(port.port_id, accepted_ports) ||
        appended.find(port.port_id) != appended.end()) {
      return;
    }
    MarkTypedInputConsumed(context, &port);
    appended.insert(port.port_id);
    values.insert(values.end(), port.values.begin(), port.values.end());
  };
  for (const std::string& port_id : accepted_ports) {
    const auto it = context->by_port.find(port_id);
    if (it == context->by_port.end()) {
      continue;
    }
    append_port(it->second);
  }
  if (accepted_ports.empty()) {
    for (const auto& item : context->by_port) {
      append_port(item.second);
    }
  }
  return values;
}

std::optional<std::array<double, 5>> BallisticState(
    const TypedInputContext* context,
    const std::vector<std::string>& accepted_ports) {
  const TypedInputPort* port =
      FindTypedInputPort(context, accepted_ports, "ballistic_state", "ballistic");
  if (port == nullptr) {
    port = FindTypedInputPort(context, accepted_ports, "state_vector");
  }
  if (port == nullptr || port->values.size() < 5) {
    return std::nullopt;
  }
  MarkTypedInputConsumed(context, port);
  return std::array<double, 5>{port->values[0], port->values[1],
                               port->values[2], port->values[3], port->values[4]};
}

TypedInputEvidenceSnapshot Evidence(const TypedInputContext& context) {
  return TypedInputEvidenceSnapshot{
      context.decoded_ports,
      std::vector<std::string>(context.consumed_ports.begin(),
                               context.consumed_ports.end())};
}

}  // namespace flightenv::reentry::adapter
