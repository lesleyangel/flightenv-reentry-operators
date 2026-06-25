#include "reentry_field/AeroHeatfluxCoefTransitionOperator.hpp"
#include "reentry_field/AeroPressureCoefTransitionOperator.hpp"
#include "reentry_field/StructureCoefTransitionOperator.hpp"

#include <stdexcept>

namespace flightenv::reentry::operators {
namespace {

void RequireStateTransitionKernel(const FieldOperatorKernel& kernel) {
  if (!kernel.predict_relation_coefficients || !kernel.coefficient_state) {
    throw std::runtime_error("field state-transition operator kernel is incomplete");
  }
}

}  // namespace

json ExecuteAeroPressureCoefTransition(const FieldOperatorExecutionContext& context) {
  RequireStateTransitionKernel(context.kernel);
  PredictionResult predicted =
      context.kernel.predict_relation_coefficients(context.request, "pressure", context.typed_inputs);
  json outputs = json::object();
  outputs["state.pressure.next"] =
      context.kernel.coefficient_state("state.pressure.next",
                                       "reentry.aero_pressure_coef.v1",
                                       "pressure",
                                       predicted.values,
                                       context.request,
                                       predicted.evidence);
  return outputs;
}

json ExecuteAeroHeatfluxCoefTransition(const FieldOperatorExecutionContext& context) {
  RequireStateTransitionKernel(context.kernel);
  PredictionResult predicted =
      context.kernel.predict_relation_coefficients(context.request, "heatflux", context.typed_inputs);
  json outputs = json::object();
  outputs["state.heatflux.next"] =
      context.kernel.coefficient_state("state.heatflux.next",
                                       "reentry.aero_heatflux_coef.v1",
                                       "heatflux",
                                       predicted.values,
                                       context.request,
                                       predicted.evidence);
  return outputs;
}

json ExecuteStructureCoefTransition(const FieldOperatorExecutionContext& context) {
  RequireStateTransitionKernel(context.kernel);
  PredictionResult strain_predicted =
      context.kernel.predict_relation_coefficients(context.request, "strain", context.typed_inputs);
  PredictionResult temperature_predicted =
      context.kernel.predict_relation_coefficients(context.request, "temperature", context.typed_inputs);

  json outputs = json::object();
  outputs["state.strain.next"] =
      context.kernel.coefficient_state("state.strain.next",
                                       "reentry.structure_strain_coef.v1",
                                       "strain",
                                       strain_predicted.values,
                                       context.request,
                                       strain_predicted.evidence);
  outputs["state.temperature.next"] =
      context.kernel.coefficient_state("state.temperature.next",
                                       "reentry.structure_temperature_coef.v1",
                                       "temperature",
                                       temperature_predicted.values,
                                       context.request,
                                       temperature_predicted.evidence);
  return outputs;
}

}  // namespace flightenv::reentry::operators
