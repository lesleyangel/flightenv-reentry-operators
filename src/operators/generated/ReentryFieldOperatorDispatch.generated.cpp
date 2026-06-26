#include "ReentryFieldOperatorDispatch.hpp"

#include "reentry_field/AeroHeatfluxCoefTransitionOperator.hpp"
#include "reentry_field/AeroPressureCoefTransitionOperator.hpp"
#include "reentry_field/BallisticObservationOperator.hpp"
#include "reentry_field/HeatfluxSensorProjectionOperator.hpp"
#include "reentry_field/OnlineMeasurementSourceOperator.hpp"
#include "reentry_field/ParticleFilterOperator.hpp"
#include "reentry_field/PodReconstructHeatfluxFieldOperator.hpp"
#include "reentry_field/PodReconstructPressureFieldOperator.hpp"
#include "reentry_field/PodReconstructStrainFieldOperator.hpp"
#include "reentry_field/PodReconstructTemperatureFieldOperator.hpp"
#include "reentry_field/PressureSensorProjectionOperator.hpp"
#include "reentry_field/ShellFailureDecisionOperator.hpp"
#include "reentry_field/StrainSensorProjectionOperator.hpp"
#include "reentry_field/StructureCoefTransitionOperator.hpp"
#include "reentry_field/StructureDamageAccumulationOperator.hpp"
#include "reentry_field/StructureFailureDecisionOperator.hpp"
#include "reentry_field/TemperatureSensorProjectionOperator.hpp"
#include "reentry_field/TpsAblationAccumulationOperator.hpp"
#include "reentry_field/VehicleHealthRollupOperator.hpp"
#include "reentry_field/VehicleRemainingLifeEstimatorOperator.hpp"

#include <array>
#include <stdexcept>
#include <string>

namespace flightenv::reentry::operators {
namespace {

std::string RequestString(const json& request, const char* key) {
  if (request.contains(key) && request.at(key).is_string()) {
    return request.at(key).get<std::string>();
  }
  if (request.contains("node") && request.at("node").is_object() &&
      request.at("node").contains(key) && request.at("node").at(key).is_string()) {
    return request.at("node").at(key).get<std::string>();
  }
  return {};
}

using OperatorExecutor = json (*)(const FieldOperatorExecutionContext&);

struct OperatorRoute {
  const char* id;
  OperatorExecutor execute;
};

constexpr std::array<OperatorRoute, 20> kOperatorRoutes{{
    {kAeroPressureCoefTransitionOperatorId, &ExecuteAeroPressureCoefTransition},
    {kAeroHeatfluxCoefTransitionOperatorId, &ExecuteAeroHeatfluxCoefTransition},
    {kStructureCoefTransitionOperatorId, &ExecuteStructureCoefTransition},
    {kPodReconstructPressureFieldOperatorId, &ExecutePodReconstructPressureField},
    {kPodReconstructHeatfluxFieldOperatorId, &ExecutePodReconstructHeatfluxField},
    {kPodReconstructStrainFieldOperatorId, &ExecutePodReconstructStrainField},
    {kPodReconstructTemperatureFieldOperatorId, &ExecutePodReconstructTemperatureField},
    {kPressureSensorProjectionOperatorId, &ExecutePressureSensorProjection},
    {kHeatfluxSensorProjectionOperatorId, &ExecuteHeatfluxSensorProjection},
    {kStrainSensorProjectionOperatorId, &ExecuteStrainSensorProjection},
    {kTemperatureSensorProjectionOperatorId, &ExecuteTemperatureSensorProjection},
    {kBallisticObservationOperatorId, &ExecuteBallisticObservation},
    {kOnlineMeasurementSourceOperatorId, &ExecuteOnlineMeasurementSource},
    {kParticleFilterOperatorId, &ExecuteParticleFilter},
    {kStructureDamageAccumulationOperatorId, &ExecuteStructureDamageAccumulation},
    {kTpsAblationAccumulationOperatorId, &ExecuteTpsAblationAccumulation},
    {kShellFailureDecisionOperatorId, &ExecuteShellFailureDecision},
    {kStructureFailureDecisionOperatorId, &ExecuteStructureFailureDecision},
    {kVehicleRemainingLifeEstimatorOperatorId, &ExecuteVehicleRemainingLifeEstimator},
    {kVehicleHealthRollupOperatorId, &ExecuteVehicleHealthRollup},
}};

}  // namespace

json ExecuteFieldOperator(const FieldOperatorExecutionContext& context) {
  const std::string operator_id = RequestString(context.request, "operator_id");

  for (const OperatorRoute& route : kOperatorRoutes) {
    if (operator_id != route.id) {
      continue;
    }

    json outputs = route.execute(context);
    return json{{"state", "executed"},
                {"adapter_id", "adapter.reentry.field_bundle"},
                {"operator_id", operator_id},
                {"outputs", outputs},
                {"output_ports", outputs.is_object() ? outputs.size() : 0}};
  }

  throw std::runtime_error("unsupported field operator: " + operator_id);
}

}  // namespace flightenv::reentry::operators
