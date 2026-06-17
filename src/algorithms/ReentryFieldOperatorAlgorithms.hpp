#pragma once

#include "fe_typed_dto_c.h"

#include <cstddef>
#include <functional>
#include <random>
#include <string>
#include <vector>

namespace flightenv::reentry::algorithms {

double Clamp01(double value);
double MaxAbsValue(const std::vector<double>& values);
double MaxValueOrZero(const std::vector<double>& values);
std::size_t ArgMaxAbsValue(const std::vector<double>& values);
std::size_t ArgMaxValue(const std::vector<double>& values);
double ThresholdForRisk(double observed_max_abs, double engineering_allowable);

struct LocalPfParticle {
  std::vector<double> state;
  double weight = 1.0;
};

struct LocalPfDiagnostics {
  int step_index = 0;
  int particle_count = 0;
  double effective_sample_size = 0.0;
  bool resampled = false;
  double max_abs_residual = 0.0;
  std::vector<double> residual_preview;
};

struct LocalPfResult {
  std::vector<double> posterior_state;
  LocalPfDiagnostics diagnostics;
};

struct BpnnModelCore {
  std::string model_name;
  std::vector<double> input_max;
  std::vector<double> input_min;
  std::vector<double> output_max;
  std::vector<double> output_min;
  std::vector<int> layers;
  std::vector<double> weights_by_layer;
  std::vector<std::size_t> layer_weight_offsets;

  std::size_t input_dim() const;
  std::size_t output_dim() const;
};

std::vector<double> NormalizeVectorSizeTyped(std::vector<double> values,
                                             std::size_t expected_count);

std::vector<double> RunBpnnTyped(const BpnnModelCore& model,
                                 const std::vector<double>& input);

struct FieldCoefficientPredictionCoreInput {
  FeOpReentryAeroPressureCoefTransitionAtomicV1Input pressure_io{};
  FeOpReentryAeroHeatfluxCoefTransitionAtomicV1Input heatflux_io{};
  FeOpReentryStructureCoefTransitionAtomicV1Input structure_io{};
  BpnnModelCore model;
  std::vector<double> trajectory_features;
  std::size_t expected_coefficient_count = 0;
  std::size_t raw_output_offset = 0;
};

struct FieldCoefficientPredictionCoreResult {
  std::vector<double> coefficients;
  FeOpReentryAeroPressureCoefTransitionAtomicV1Output pressure_output{};
  FeOpReentryAeroHeatfluxCoefTransitionAtomicV1Output heatflux_output{};
  FeOpReentryStructureCoefTransitionAtomicV1Output structure_output{};
};

FieldCoefficientPredictionCoreResult PredictFieldCoefficientsTyped(
    const FieldCoefficientPredictionCoreInput& input);

struct PodScalarFieldCore {
  FeTensorRef tensor_ref{};
  int node_count = 0;
  int component_count = 1;
  int base_order = 0;
  std::vector<double> mean;
  std::vector<double> basis_row_major;
};

struct PodReconstructionCoreInput {
  FeOpReentryPodReconstructPressureFieldAtomicV1Input pressure_io{};
  FeOpReentryPodReconstructHeatfluxFieldAtomicV1Input heatflux_io{};
  FeOpReentryPodReconstructStrainFieldAtomicV1Input strain_io{};
  FeOpReentryPodReconstructTemperatureFieldAtomicV1Input temperature_io{};
  PodScalarFieldCore model;
  std::vector<double> coefficients;
};

struct PodReconstructionCoreResult {
  std::vector<double> values;
  FeOpReentryPodReconstructPressureFieldAtomicV1Output pressure_output{};
  FeOpReentryPodReconstructHeatfluxFieldAtomicV1Output heatflux_output{};
  FeOpReentryPodReconstructStrainFieldAtomicV1Output strain_output{};
  FeOpReentryPodReconstructTemperatureFieldAtomicV1Output temperature_output{};
};

std::vector<double> NormalizePodCoefficientsTyped(
    std::vector<double> coefficients,
    const PodScalarFieldCore& model);

PodReconstructionCoreResult ReconstructScalarFieldTyped(
    const PodReconstructionCoreInput& input);

std::vector<double> ReconstructScalarFieldTyped(
    const PodScalarFieldCore& model,
    const std::vector<double>& coefficients);

struct ParticleFilterCoreInput {
  FeOpReentryParticleFilterAtomicV1Input io{};
  std::vector<double> prior_state;
  std::vector<double> actual_observation;
  std::vector<double> observation_sigma;
  std::function<std::vector<double>(const std::vector<double>&)> observation_model;
  int requested_particle_count = 128;
  unsigned int seed = 20260613U;
};

class LocalParticleFilterSession {
 public:
  void Reset();
  bool initialized() const;
  int step_index() const;
  LocalPfResult Update(const ParticleFilterCoreInput& input);

 private:
  void InitializeParticles(const std::vector<double>& prior_state, int particle_count);
  void MoveParticlesTowardPrior(const std::vector<double>& prior_state);
  void UpdateWeights(const std::vector<double>& actual_observation,
                     const std::vector<double>& observation_sigma,
                     const std::function<std::vector<double>(const std::vector<double>&)>& observation_model,
                     std::size_t obs_count);
  void NormalizeUniformWeights();
  double EffectiveSampleSize() const;
  std::vector<double> PosteriorMean() const;
  void SystematicResample();

  bool initialized_ = false;
  int step_index_ = 0;
  std::mt19937 rng_{20260613U};
  std::vector<LocalPfParticle> particles_;
};

struct AccumulationCoreResult {
  std::vector<double> next;
  std::vector<double> rate;
  std::size_t critical_index = 0;
};

struct StructureDamageAccumulationInput {
  FeOpReentryStructureDamageAccumulationAtomicV1Input io{};
  std::vector<double> current_damage;
  std::vector<double> session_damage;
  std::vector<double> strain;
  std::vector<double> temperature;
  double dt_s = 0.05;
};

AccumulationCoreResult AccumulateStructureDamageTyped(
    const StructureDamageAccumulationInput& input);

struct TpsAblationAccumulationInput {
  FeOpReentryTpsAblationAccumulationAtomicV1Input io{};
  std::vector<double> current_ablation;
  std::vector<double> session_ablation;
  std::vector<double> heatflux;
  double dt_s = 0.05;
};

AccumulationCoreResult AccumulateTpsAblationTyped(
    const TpsAblationAccumulationInput& input);

struct FailureDecisionCoreResult {
  bool failed = false;
  double risk = 0.0;
  std::string governing_metric;
  std::size_t critical_index = 0;
  double primary_a = 0.0;
  double primary_b = 0.0;
  double primary_c = 0.0;
  double risk_a = 0.0;
  double risk_b = 0.0;
  double risk_c = 0.0;
  double threshold_a = 0.0;
  double threshold_b = 0.0;
};

FailureDecisionCoreResult EvaluateShellFailureTyped(
    const FeOpReentryShellFailureDecisionAtomicV1Input& io,
    const std::vector<double>& heatflux,
    const std::vector<double>& pressure,
    const std::vector<double>& ablation);

FailureDecisionCoreResult EvaluateStructureFailureTyped(
    const FeOpReentryStructureFailureDecisionAtomicV1Input& io,
    const std::vector<double>& strain,
    const std::vector<double>& temperature,
    const std::vector<double>& damage);

struct RemainingLifeCoreInput {
  FeOpReentryVehicleRemainingLifeEstimatorAtomicV1Input io{};
  double qoi_risk = 0.0;
  double ablation_max = 0.0;
  double damage_max = 0.0;
  double max_rate_per_s = 1.0e-4;
  double previous_remaining_life_s = -1.0;
  bool has_previous_remaining_life = false;
  bool reset_session = false;
  double dt_s = 0.05;
  double now_s = 0.0;
};

struct RemainingLifeCoreResult {
  bool failed = false;
  double risk = 0.0;
  std::string governing_metric;
  double remaining_life_s = 0.0;
  double raw_remaining_life_s = 0.0;
  double first_failure_time_s = 0.0;
  double state_risk = 0.0;
};

RemainingLifeCoreResult EstimateRemainingLifeTyped(
    const RemainingLifeCoreInput& input);

std::vector<double> EstimateRemainingLifeFieldTyped(
    const FeOpReentryVehicleRemainingLifeEstimatorAtomicV1Input& io,
    const std::vector<double>& damage,
    double global_risk_floor,
    double max_rate_per_s);

}  // namespace flightenv::reentry::algorithms
