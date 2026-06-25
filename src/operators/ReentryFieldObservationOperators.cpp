#include "reentry_field/BallisticObservationOperator.hpp"
#include "reentry_field/HeatfluxSensorProjectionOperator.hpp"
#include "reentry_field/OnlineMeasurementSourceOperator.hpp"
#include "reentry_field/PressureSensorProjectionOperator.hpp"
#include "reentry_field/StrainSensorProjectionOperator.hpp"
#include "reentry_field/TemperatureSensorProjectionOperator.hpp"

#include <stdexcept>

namespace flightenv::reentry::operators {
namespace {

void RequireSensorKernel(const FieldOperatorKernel& kernel) {
  if (!kernel.sensor_observation) {
    throw std::runtime_error("sensor projection operator kernel is incomplete");
  }
}

}  // namespace

json ExecutePressureSensorProjection(const FieldOperatorExecutionContext& context) {
  RequireSensorKernel(context.kernel);
  json outputs = json::object();
  outputs["observation.pressure"] =
      context.kernel.sensor_observation(context.request,
                                        "pressure",
                                        "state.pressure",
                                        "observation.pressure",
                                        "reentry.pressure_sensor_observation.v1",
                                        context.typed_inputs);
  return outputs;
}

json ExecuteHeatfluxSensorProjection(const FieldOperatorExecutionContext& context) {
  RequireSensorKernel(context.kernel);
  json outputs = json::object();
  outputs["observation.heatflux"] =
      context.kernel.sensor_observation(context.request,
                                        "heatflux",
                                        "state.heatflux",
                                        "observation.heatflux",
                                        "reentry.heatflux_sensor_observation.v1",
                                        context.typed_inputs);
  return outputs;
}

json ExecuteStrainSensorProjection(const FieldOperatorExecutionContext& context) {
  RequireSensorKernel(context.kernel);
  json outputs = json::object();
  outputs["observation.strain"] =
      context.kernel.sensor_observation(context.request,
                                        "strain",
                                        "state.strain",
                                        "observation.strain",
                                        "reentry.strain_sensor_observation.v1",
                                        context.typed_inputs);
  return outputs;
}

json ExecuteTemperatureSensorProjection(const FieldOperatorExecutionContext& context) {
  RequireSensorKernel(context.kernel);
  json outputs = json::object();
  outputs["observation.temperature"] =
      context.kernel.sensor_observation(context.request,
                                        "temperature",
                                        "state.temperature",
                                        "observation.temperature",
                                        "reentry.temperature_sensor_observation.v1",
                                        context.typed_inputs);
  return outputs;
}

json ExecuteBallisticObservation(const FieldOperatorExecutionContext& context) {
  if (!context.kernel.ballistic_observation) {
    throw std::runtime_error("ballistic observation operator kernel is incomplete");
  }
  json outputs = json::object();
  outputs["observation.ballistic"] = context.kernel.ballistic_observation(context.request);
  return outputs;
}

json ExecuteOnlineMeasurementSource(const FieldOperatorExecutionContext& context) {
  if (!context.kernel.online_measurement_source) {
    throw std::runtime_error("online measurement source operator kernel is incomplete");
  }
  json outputs = json::object();
  outputs["observation.actual"] = context.kernel.online_measurement_source(context.request);
  return outputs;
}

}  // namespace flightenv::reentry::operators
