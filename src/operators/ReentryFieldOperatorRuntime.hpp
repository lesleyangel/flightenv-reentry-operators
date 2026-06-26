#pragma once

#include "ReentryFieldTypedInputBridge.hpp"

#include <functional>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace flightenv::reentry::operators {

using json = nlohmann::json;
using TypedInputContext = flightenv::reentry::adapter::TypedInputContext;

struct PredictionResult {
  std::vector<double> values;
  json evidence;
};

struct FieldOperatorKernel {
  using PredictRelationCoefficientsFn =
      PredictionResult (*)(const json&, const std::string&, const TypedInputContext*);
  using CoefficientStateFn =
      json (*)(const std::string&,
               const std::string&,
               const std::string&,
               const std::vector<double>&,
               const json&,
               const json&);
  using ReconstructFieldFn =
      json (*)(const json&,
               const std::string&,
               const std::string&,
               const std::string&,
               const std::string&,
               const TypedInputContext*);
  using SensorObservationFn =
      json (*)(const json&,
               const std::string&,
               const std::string&,
               const std::string&,
               const std::string&,
               const TypedInputContext*);
  using JsonOnlyFn = json (*)(const json&);
  using JsonTypedFn = json (*)(const json&, const TypedInputContext*);

  PredictRelationCoefficientsFn predict_relation_coefficients = nullptr;
  CoefficientStateFn coefficient_state = nullptr;
  ReconstructFieldFn reconstruct_field = nullptr;
  SensorObservationFn sensor_observation = nullptr;
  JsonOnlyFn ballistic_observation = nullptr;
  JsonOnlyFn online_measurement_source = nullptr;
  JsonTypedFn particle_filter_update = nullptr;
  JsonOnlyFn accumulate_structure_damage = nullptr;
  JsonOnlyFn accumulate_tps_ablation = nullptr;
  JsonOnlyFn shell_failure_decision = nullptr;
  JsonOnlyFn structure_failure_decision = nullptr;
  JsonOnlyFn vehicle_remaining_life_estimate = nullptr;
  JsonOnlyFn vehicle_remaining_life_field = nullptr;
  JsonOnlyFn vehicle_health_rollup = nullptr;
};

struct FieldOperatorExecutionContext {
  FieldOperatorExecutionContext(const json& request_value,
                                const TypedInputContext* typed_inputs_value,
                                const FieldOperatorKernel& kernel_value)
      : request(request_value),
        typed_inputs(typed_inputs_value),
        kernel(kernel_value) {}

  const json& request;
  const TypedInputContext* typed_inputs;
  const FieldOperatorKernel& kernel;
};

}  // namespace flightenv::reentry::operators
