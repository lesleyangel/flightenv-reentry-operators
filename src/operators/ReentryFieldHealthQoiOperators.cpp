#include "reentry_field/ShellFailureDecisionOperator.hpp"
#include "reentry_field/StructureDamageAccumulationOperator.hpp"
#include "reentry_field/StructureFailureDecisionOperator.hpp"
#include "reentry_field/TpsAblationAccumulationOperator.hpp"
#include "reentry_field/VehicleHealthRollupOperator.hpp"
#include "reentry_field/VehicleRemainingLifeEstimatorOperator.hpp"

#include <stdexcept>

namespace flightenv::reentry::operators {

json ExecuteStructureDamageAccumulation(const FieldOperatorExecutionContext& context) {
  if (!context.kernel.accumulate_structure_damage) {
    throw std::runtime_error("structure damage accumulation operator kernel is incomplete");
  }
  json outputs = json::object();
  outputs["field.damage.next"] = context.kernel.accumulate_structure_damage(context.request);
  return outputs;
}

json ExecuteTpsAblationAccumulation(const FieldOperatorExecutionContext& context) {
  if (!context.kernel.accumulate_tps_ablation) {
    throw std::runtime_error("TPS ablation accumulation operator kernel is incomplete");
  }
  json outputs = json::object();
  outputs["field.ablation.next"] = context.kernel.accumulate_tps_ablation(context.request);
  return outputs;
}

json ExecuteShellFailureDecision(const FieldOperatorExecutionContext& context) {
  if (!context.kernel.shell_failure_decision) {
    throw std::runtime_error("shell failure decision operator kernel is incomplete");
  }
  json outputs = json::object();
  outputs["qoi.shell_failure"] = context.kernel.shell_failure_decision(context.request);
  return outputs;
}

json ExecuteStructureFailureDecision(const FieldOperatorExecutionContext& context) {
  if (!context.kernel.structure_failure_decision) {
    throw std::runtime_error("structure failure decision operator kernel is incomplete");
  }
  json outputs = json::object();
  outputs["qoi.structure_failure"] = context.kernel.structure_failure_decision(context.request);
  return outputs;
}

json ExecuteVehicleRemainingLifeEstimator(const FieldOperatorExecutionContext& context) {
  if (!context.kernel.vehicle_remaining_life_estimate ||
      !context.kernel.vehicle_remaining_life_field) {
    throw std::runtime_error("vehicle remaining life estimator operator kernel is incomplete");
  }
  json outputs = json::object();
  outputs["qoi.remaining_life"] =
      context.kernel.vehicle_remaining_life_estimate(context.request);
  outputs["field.rul"] = context.kernel.vehicle_remaining_life_field(context.request);
  return outputs;
}

json ExecuteVehicleHealthRollup(const FieldOperatorExecutionContext& context) {
  if (!context.kernel.vehicle_health_rollup) {
    throw std::runtime_error("vehicle health rollup operator kernel is incomplete");
  }
  json outputs = json::object();
  outputs["qoi.health_rollup"] = context.kernel.vehicle_health_rollup(context.request);
  return outputs;
}

}  // namespace flightenv::reentry::operators
