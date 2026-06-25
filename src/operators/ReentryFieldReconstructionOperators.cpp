#include "reentry_field/PodReconstructHeatfluxFieldOperator.hpp"
#include "reentry_field/PodReconstructPressureFieldOperator.hpp"
#include "reentry_field/PodReconstructStrainFieldOperator.hpp"
#include "reentry_field/PodReconstructTemperatureFieldOperator.hpp"

#include <stdexcept>

namespace flightenv::reentry::operators {
namespace {

void RequireReconstructionKernel(const FieldOperatorKernel& kernel) {
  if (!kernel.reconstruct_field) {
    throw std::runtime_error("field reconstruction operator kernel is incomplete");
  }
}

}  // namespace

json ExecutePodReconstructPressureField(const FieldOperatorExecutionContext& context) {
  RequireReconstructionKernel(context.kernel);
  json outputs = json::object();
  outputs["field.pressure"] =
      context.kernel.reconstruct_field(context.request,
                                       "pressure",
                                       "state.pressure.next",
                                       "field.pressure",
                                       "reentry.aero_pressure_field.v1",
                                       context.typed_inputs);
  return outputs;
}

json ExecutePodReconstructHeatfluxField(const FieldOperatorExecutionContext& context) {
  RequireReconstructionKernel(context.kernel);
  json outputs = json::object();
  outputs["field.heatflux"] =
      context.kernel.reconstruct_field(context.request,
                                       "heatflux",
                                       "state.heatflux.next",
                                       "field.heatflux",
                                       "reentry.aero_heatflux_field.v1",
                                       context.typed_inputs);
  return outputs;
}

json ExecutePodReconstructStrainField(const FieldOperatorExecutionContext& context) {
  RequireReconstructionKernel(context.kernel);
  json outputs = json::object();
  outputs["field.strain"] =
      context.kernel.reconstruct_field(context.request,
                                       "strain",
                                       "state.strain.next",
                                       "field.strain",
                                       "reentry.structure_strain_field.v1",
                                       context.typed_inputs);
  return outputs;
}

json ExecutePodReconstructTemperatureField(const FieldOperatorExecutionContext& context) {
  RequireReconstructionKernel(context.kernel);
  json outputs = json::object();
  outputs["field.temperature"] =
      context.kernel.reconstruct_field(context.request,
                                       "temperature",
                                       "state.temperature.next",
                                       "field.temperature",
                                       "reentry.structure_temperature_field.v1",
                                       context.typed_inputs);
  return outputs;
}

}  // namespace flightenv::reentry::operators
