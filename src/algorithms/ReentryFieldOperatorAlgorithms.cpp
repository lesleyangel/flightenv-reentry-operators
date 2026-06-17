#include "ReentryFieldOperatorAlgorithms.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace flightenv::reentry::algorithms {

double Clamp01(double value) {
  if (!std::isfinite(value)) {
    return 0.0;
  }
  return std::clamp(value, 0.0, 1.0);
}

double MaxAbsValue(const std::vector<double>& values) {
  double result = 0.0;
  for (double value : values) {
    if (std::isfinite(value)) {
      result = std::max(result, std::abs(value));
    }
  }
  return result;
}

double MaxValueOrZero(const std::vector<double>& values) {
  double result = 0.0;
  for (double value : values) {
    if (std::isfinite(value)) {
      result = std::max(result, value);
    }
  }
  return result;
}

std::size_t ArgMaxAbsValue(const std::vector<double>& values) {
  std::size_t index = 0;
  double best = -1.0;
  for (std::size_t i = 0; i < values.size(); ++i) {
    const double candidate = std::abs(values[i]);
    if (std::isfinite(candidate) && candidate > best) {
      best = candidate;
      index = i;
    }
  }
  return index;
}

std::size_t ArgMaxValue(const std::vector<double>& values) {
  std::size_t index = 0;
  double best = -std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < values.size(); ++i) {
    if (std::isfinite(values[i]) && values[i] > best) {
      best = values[i];
      index = i;
    }
  }
  return index;
}

double ThresholdForRisk(double observed_max_abs, double engineering_allowable) {
  if (observed_max_abs <= 0.0 || !std::isfinite(observed_max_abs)) {
    return engineering_allowable;
  }
  return std::min(engineering_allowable, std::max(observed_max_abs * 5.0, 1.0));
}

std::size_t BpnnModelCore::input_dim() const {
  return input_max.size();
}

std::size_t BpnnModelCore::output_dim() const {
  return output_max.size();
}

std::vector<double> NormalizeVectorSizeTyped(std::vector<double> values,
                                             std::size_t expected_count) {
  if (values.size() > expected_count) {
    values.resize(expected_count);
  }
  while (values.size() < expected_count) {
    values.push_back(0.0);
  }
  return values;
}

double Sigmoid(double value) {
  return 1.0 / (1.0 + std::exp(-value));
}

std::vector<double> RunBpnnTyped(const BpnnModelCore& model,
                                 const std::vector<double>& input) {
  if (input.size() != model.input_dim()) {
    std::ostringstream os;
    os << "BPNN input dimension mismatch for " << model.model_name << ": expected "
       << model.input_dim() << ", actual " << input.size();
    throw std::runtime_error(os.str());
  }
  std::vector<double> current(input.size(), 0.0);
  for (std::size_t i = 0; i < input.size(); ++i) {
    const double range = model.input_max[i] - model.input_min[i];
    current[i] = std::fabs(range) < 1e-12 ? 0.0 : (input[i] - model.input_min[i]) / range;
  }
  for (std::size_t layer = 0; layer + 1 < model.layers.size(); ++layer) {
    const int prev_count = model.layers[layer];
    const int next_count = model.layers[layer + 1];
    std::vector<double> next(static_cast<std::size_t>(next_count), 0.0);
    const std::size_t offset = model.layer_weight_offsets[layer];
    for (int j = 0; j < next_count; ++j) {
      double weighted_sum = 0.0;
      for (int k = 0; k < prev_count; ++k) {
        const std::size_t weight_index =
            offset + static_cast<std::size_t>(j * prev_count + k);
        weighted_sum += current[static_cast<std::size_t>(k)] *
                        model.weights_by_layer[weight_index];
      }
      next[static_cast<std::size_t>(j)] = Sigmoid(weighted_sum);
    }
    current = std::move(next);
  }
  std::vector<double> output(current.size(), 0.0);
  for (std::size_t i = 0; i < current.size(); ++i) {
    const double range = model.output_max[i] - model.output_min[i];
    output[i] = std::fabs(range) < 1e-12
                    ? model.output_min[i]
                    : current[i] * range + model.output_min[i];
  }
  return output;
}

template <typename CoefValue>
void CopyVectorToGeneratedCoef(const std::vector<double>& values, CoefValue& out) {
  const std::size_t capacity = sizeof(out.values) / sizeof(out.values[0]);
  const std::size_t count = std::min(values.size(), capacity);
  for (std::size_t i = 0; i < count; ++i) {
    out.values[i] = values[i];
  }
  out.size = static_cast<std::uint32_t>(count);
}

FieldCoefficientPredictionCoreResult PredictFieldCoefficientsTyped(
    const FieldCoefficientPredictionCoreInput& input) {
  const std::vector<double> raw_output = RunBpnnTyped(input.model, input.trajectory_features);
  if (raw_output.size() < input.raw_output_offset + input.expected_coefficient_count) {
    std::ostringstream os;
    os << "BPNN output is too short for " << input.model.model_name << ": expected offset "
       << input.raw_output_offset << " + count " << input.expected_coefficient_count
       << ", actual " << raw_output.size();
    throw std::runtime_error(os.str());
  }
  std::vector<double> coefficients;
  if (input.raw_output_offset > 0 || raw_output.size() != input.expected_coefficient_count) {
    coefficients.assign(raw_output.begin() + static_cast<std::ptrdiff_t>(input.raw_output_offset),
                        raw_output.begin() + static_cast<std::ptrdiff_t>(
                                               input.raw_output_offset + input.expected_coefficient_count));
  } else {
    coefficients = raw_output;
  }
  coefficients = NormalizeVectorSizeTyped(std::move(coefficients),
                                          input.expected_coefficient_count);

  FieldCoefficientPredictionCoreResult result;
  result.coefficients = coefficients;
  CopyVectorToGeneratedCoef(result.coefficients,
                            result.pressure_output.state_pressure_next.value);
  CopyVectorToGeneratedCoef(result.coefficients,
                            result.heatflux_output.state_heatflux_next.value);
  if (input.raw_output_offset == 0) {
    CopyVectorToGeneratedCoef(result.coefficients,
                              result.structure_output.state_strain_next.value);
  } else {
    CopyVectorToGeneratedCoef(result.coefficients,
                              result.structure_output.state_temperature_next.value);
  }
  return result;
}

std::vector<double> NormalizePodCoefficientsTyped(
    std::vector<double> coefficients,
    const PodScalarFieldCore& model) {
  const std::size_t expected =
      static_cast<std::size_t>(model.base_order * model.component_count);
  return NormalizeVectorSizeTyped(std::move(coefficients), expected);
}

PodReconstructionCoreResult ReconstructScalarFieldTyped(
    const PodReconstructionCoreInput& input) {
  PodReconstructionCoreResult result;
  result.values = ReconstructScalarFieldTyped(input.model, input.coefficients);
  result.pressure_output.field_pressure.value.value = input.model.tensor_ref;
  result.heatflux_output.field_heatflux.value.value = input.model.tensor_ref;
  result.strain_output.field_strain.value.value = input.model.tensor_ref;
  result.temperature_output.field_temperature.value.value = input.model.tensor_ref;
  return result;
}

std::vector<double> ReconstructScalarFieldTyped(
    const PodScalarFieldCore& model,
    const std::vector<double>& coefficients) {
  if (model.node_count < 0 || model.base_order < 0 || model.component_count <= 0) {
    throw std::runtime_error("invalid POD scalar field dimensions");
  }
  std::vector<double> values(static_cast<std::size_t>(model.node_count), 0.0);
  for (int node = 0; node < model.node_count; ++node) {
    double value = node < static_cast<int>(model.mean.size())
                       ? model.mean[static_cast<std::size_t>(node)]
                       : 0.0;
    for (int order = 0; order < model.base_order; ++order) {
      const std::size_t basis_index =
          static_cast<std::size_t>(node * model.base_order + order);
      const std::size_t coefficient_index = static_cast<std::size_t>(order);
      if (basis_index < model.basis_row_major.size() &&
          coefficient_index < coefficients.size()) {
        value += model.basis_row_major[basis_index] * coefficients[coefficient_index];
      }
    }
    values[static_cast<std::size_t>(node)] = value;
  }
  return values;
}

void LocalParticleFilterSession::Reset() {
  initialized_ = false;
  step_index_ = 0;
  particles_.clear();
}

bool LocalParticleFilterSession::initialized() const {
  return initialized_;
}

int LocalParticleFilterSession::step_index() const {
  return step_index_;
}

LocalPfResult LocalParticleFilterSession::Update(const ParticleFilterCoreInput& input) {
  if (input.prior_state.empty()) {
    return LocalPfResult{};
  }
  const int particle_count = std::clamp(input.requested_particle_count, 32, 4096);
  if (!initialized_ || particles_.empty() ||
      particles_.front().state.size() != input.prior_state.size() ||
      static_cast<int>(particles_.size()) != particle_count) {
    rng_.seed(input.seed == 0U ? 20260613U : input.seed);
    InitializeParticles(input.prior_state, particle_count);
  } else {
    MoveParticlesTowardPrior(input.prior_state);
  }

  const auto observation_model = input.observation_model
      ? input.observation_model
      : [](const std::vector<double>& state) { return state; };
  const std::vector<double> prior_observation = observation_model(input.prior_state);
  const std::size_t obs_count = std::min(
      {input.actual_observation.size(), input.observation_sigma.size(), prior_observation.size()});
  std::vector<double> residual(obs_count, 0.0);
  double max_abs_residual = 0.0;
  for (std::size_t i = 0; i < obs_count; ++i) {
    residual[i] = input.actual_observation[i] - prior_observation[i];
    max_abs_residual = std::max(max_abs_residual, std::abs(residual[i]));
  }
  if (obs_count > 0) {
    UpdateWeights(input.actual_observation, input.observation_sigma, observation_model, obs_count);
  } else {
    NormalizeUniformWeights();
  }

  double ess = EffectiveSampleSize();
  bool resampled = false;
  if (ess < static_cast<double>(particles_.size()) * 0.5) {
    SystematicResample();
    ess = EffectiveSampleSize();
    resampled = true;
  }
  ++step_index_;

  LocalPfDiagnostics diagnostics;
  diagnostics.step_index = step_index_;
  diagnostics.particle_count = static_cast<int>(particles_.size());
  diagnostics.effective_sample_size = ess;
  diagnostics.resampled = resampled;
  diagnostics.max_abs_residual = max_abs_residual;
  diagnostics.residual_preview.assign(
      residual.begin(),
      residual.begin() + static_cast<std::ptrdiff_t>(std::min<std::size_t>(residual.size(), 16)));
  return LocalPfResult{PosteriorMean(), diagnostics};
}

void LocalParticleFilterSession::InitializeParticles(const std::vector<double>& prior_state,
                                                     int particle_count) {
  initialized_ = true;
  particles_.assign(static_cast<std::size_t>(particle_count), LocalPfParticle{});
  const double weight = 1.0 / static_cast<double>(particle_count);
  for (LocalPfParticle& particle : particles_) {
    particle.state = prior_state;
    particle.weight = weight;
    for (std::size_t i = 0; i < particle.state.size(); ++i) {
      const double sigma = std::max(std::abs(prior_state[i]) * 0.015, 1.0e-6);
      std::normal_distribution<double> noise(0.0, sigma);
      particle.state[i] += noise(rng_);
    }
  }
}

void LocalParticleFilterSession::MoveParticlesTowardPrior(const std::vector<double>& prior_state) {
  std::vector<double> previous_mean = PosteriorMean();
  if (previous_mean.size() != prior_state.size()) {
    previous_mean = prior_state;
  }
  for (LocalPfParticle& particle : particles_) {
    for (std::size_t i = 0; i < particle.state.size(); ++i) {
      const double deterministic_delta = prior_state[i] - previous_mean[i];
      const double sigma = std::max(std::abs(prior_state[i]) * 0.005, 1.0e-6);
      std::normal_distribution<double> noise(0.0, sigma);
      particle.state[i] += deterministic_delta + noise(rng_);
    }
  }
}

void LocalParticleFilterSession::UpdateWeights(
    const std::vector<double>& actual_observation,
    const std::vector<double>& observation_sigma,
    const std::function<std::vector<double>(const std::vector<double>&)>& observation_model,
    std::size_t obs_count) {
  std::vector<double> log_weights(particles_.size(), 0.0);
  double max_log_weight = -std::numeric_limits<double>::infinity();
  for (std::size_t p = 0; p < particles_.size(); ++p) {
    const std::vector<double> predicted = observation_model(particles_[p].state);
    double log_likelihood = 0.0;
    for (std::size_t i = 0; i < obs_count && i < predicted.size(); ++i) {
      const double sigma = std::max(std::abs(observation_sigma[i]), 1.0e-9);
      const double normalized = (actual_observation[i] - predicted[i]) / sigma;
      log_likelihood += -0.5 * normalized * normalized;
    }
    log_weights[p] = log_likelihood;
    max_log_weight = std::max(max_log_weight, log_likelihood);
  }

  double weight_sum = 0.0;
  for (std::size_t p = 0; p < particles_.size(); ++p) {
    particles_[p].weight = std::exp(log_weights[p] - max_log_weight);
    weight_sum += particles_[p].weight;
  }
  if (weight_sum <= 0.0 || !std::isfinite(weight_sum)) {
    NormalizeUniformWeights();
    return;
  }
  for (LocalPfParticle& particle : particles_) {
    particle.weight /= weight_sum;
  }
}

void LocalParticleFilterSession::NormalizeUniformWeights() {
  if (particles_.empty()) {
    return;
  }
  const double weight = 1.0 / static_cast<double>(particles_.size());
  for (LocalPfParticle& particle : particles_) {
    particle.weight = weight;
  }
}

double LocalParticleFilterSession::EffectiveSampleSize() const {
  double weight_square_sum = 0.0;
  for (const LocalPfParticle& particle : particles_) {
    weight_square_sum += particle.weight * particle.weight;
  }
  return weight_square_sum <= 0.0 ? 0.0 : 1.0 / weight_square_sum;
}

std::vector<double> LocalParticleFilterSession::PosteriorMean() const {
  if (particles_.empty()) {
    return {};
  }
  std::vector<double> mean(particles_.front().state.size(), 0.0);
  for (const LocalPfParticle& particle : particles_) {
    for (std::size_t i = 0; i < mean.size(); ++i) {
      mean[i] += particle.state[i] * particle.weight;
    }
  }
  return mean;
}

void LocalParticleFilterSession::SystematicResample() {
  if (particles_.empty()) {
    return;
  }
  std::vector<double> cumulative(particles_.size(), 0.0);
  double total = 0.0;
  for (std::size_t i = 0; i < particles_.size(); ++i) {
    total += particles_[i].weight;
    cumulative[i] = total;
  }
  if (total <= 0.0 || !std::isfinite(total)) {
    NormalizeUniformWeights();
    return;
  }
  for (double& value : cumulative) {
    value /= total;
  }
  std::uniform_real_distribution<double> start_dist(0.0, 1.0 / static_cast<double>(particles_.size()));
  double u = start_dist(rng_);
  const double step = 1.0 / static_cast<double>(particles_.size());
  std::vector<LocalPfParticle> resampled;
  resampled.reserve(particles_.size());
  std::size_t source_index = 0;
  for (std::size_t i = 0; i < particles_.size(); ++i) {
    while (source_index + 1 < cumulative.size() && u > cumulative[source_index]) {
      ++source_index;
    }
    resampled.push_back(particles_[source_index]);
    resampled.back().weight = step;
    u += step;
  }
  particles_ = std::move(resampled);
}

AccumulationCoreResult AccumulateStructureDamageTyped(
    const StructureDamageAccumulationInput& input) {
  const std::size_t count = std::min(input.strain.size(), input.temperature.size());
  AccumulationCoreResult result;
  result.next.assign(count, 0.0);
  result.rate.assign(count, 0.0);
  const double strain_scale = std::max(MaxAbsValue(input.strain), 1.0);
  const auto [temp_min_it, temp_max_it] = std::minmax_element(input.temperature.begin(), input.temperature.end());
  const double temp_min = temp_min_it == input.temperature.end() ? 0.0 : *temp_min_it;
  const double temp_max = temp_max_it == input.temperature.end() ? temp_min + 1.0 : *temp_max_it;
  const double temp_range = std::max(std::abs(temp_max - temp_min), 1.0);
  for (std::size_t i = 0; i < count; ++i) {
    const double upstream_current = i < input.current_damage.size() ? input.current_damage[i] : 0.0;
    const double session_current = i < input.session_damage.size() ? input.session_damage[i] : upstream_current;
    const double current = std::max(upstream_current, session_current);
    const double strain_ratio = Clamp01(std::abs(input.strain[i]) / strain_scale);
    const double temp_ratio = Clamp01((input.temperature[i] - temp_min) / temp_range);
    result.rate[i] = 0.04 * strain_ratio + 0.03 * temp_ratio;
    result.next[i] = Clamp01(current + input.dt_s * result.rate[i]);
  }
  result.critical_index = ArgMaxValue(result.next);
  return result;
}

AccumulationCoreResult AccumulateTpsAblationTyped(
    const TpsAblationAccumulationInput& input) {
  const std::size_t count = std::min(input.heatflux.size(), input.current_ablation.size());
  AccumulationCoreResult result;
  result.next.assign(count, 0.0);
  result.rate.assign(count, 0.0);
  const double heatflux_scale = std::max(MaxAbsValue(input.heatflux), 1.0);
  for (std::size_t i = 0; i < count; ++i) {
    const double upstream_current = i < input.current_ablation.size() ? input.current_ablation[i] : 0.0;
    const double session_current = i < input.session_ablation.size() ? input.session_ablation[i] : upstream_current;
    const double current = std::max(upstream_current, session_current);
    const double heat_ratio = Clamp01(std::abs(input.heatflux[i]) / heatflux_scale);
    result.rate[i] = 0.05 * heat_ratio;
    result.next[i] = Clamp01(current + input.dt_s * result.rate[i]);
  }
  result.critical_index = ArgMaxValue(result.next);
  return result;
}

FailureDecisionCoreResult EvaluateShellFailureTyped(
    const FeOpReentryShellFailureDecisionAtomicV1Input&,
    const std::vector<double>& heatflux,
    const std::vector<double>& pressure,
    const std::vector<double>& ablation) {
  FailureDecisionCoreResult result;
  result.primary_a = MaxAbsValue(heatflux);
  result.primary_b = MaxAbsValue(pressure);
  result.primary_c = MaxValueOrZero(ablation);
  result.threshold_a = ThresholdForRisk(result.primary_a, 2.0e6);
  result.threshold_b = ThresholdForRisk(result.primary_b, 2.5e6);
  result.risk_a = Clamp01(result.primary_a / std::max(result.threshold_a, 1.0));
  result.risk_b = Clamp01(result.primary_b / std::max(result.threshold_b, 1.0));
  result.risk_c = Clamp01(result.primary_c);
  result.risk = result.risk_a;
  result.governing_metric = "max_heatflux";
  result.critical_index = ArgMaxAbsValue(heatflux);
  if (result.risk_b > result.risk) {
    result.risk = result.risk_b;
    result.governing_metric = "max_pressure";
    result.critical_index = ArgMaxAbsValue(pressure);
  }
  if (result.risk_c > result.risk) {
    result.risk = result.risk_c;
    result.governing_metric = "max_ablation";
    result.critical_index = ArgMaxValue(ablation);
  }
  result.failed = result.risk >= 1.0;
  return result;
}

FailureDecisionCoreResult EvaluateStructureFailureTyped(
    const FeOpReentryStructureFailureDecisionAtomicV1Input&,
    const std::vector<double>& strain,
    const std::vector<double>& temperature,
    const std::vector<double>& damage) {
  FailureDecisionCoreResult result;
  result.primary_a = MaxAbsValue(strain);
  result.primary_b = MaxValueOrZero(temperature);
  result.primary_c = MaxValueOrZero(damage);
  result.threshold_a = ThresholdForRisk(result.primary_a, 1.0e9);
  result.threshold_b = ThresholdForRisk(result.primary_b, 1600.0);
  result.risk_a = Clamp01(result.primary_a / std::max(result.threshold_a, 1.0));
  result.risk_b = Clamp01(result.primary_b / std::max(result.threshold_b, 1.0));
  result.risk_c = Clamp01(result.primary_c);
  result.risk = result.risk_a;
  result.governing_metric = "max_strain";
  result.critical_index = ArgMaxAbsValue(strain);
  if (result.risk_b > result.risk) {
    result.risk = result.risk_b;
    result.governing_metric = "max_temperature";
    result.critical_index = ArgMaxValue(temperature);
  }
  if (result.risk_c > result.risk) {
    result.risk = result.risk_c;
    result.governing_metric = "max_damage";
    result.critical_index = ArgMaxValue(damage);
  }
  result.failed = result.risk >= 1.0;
  return result;
}

RemainingLifeCoreResult EstimateRemainingLifeTyped(
    const RemainingLifeCoreInput& input) {
  RemainingLifeCoreResult result;
  const double qoi_risk = Clamp01(input.qoi_risk);
  const double ablation_risk = Clamp01(input.ablation_max);
  const double damage_risk = Clamp01(input.damage_max);
  result.state_risk = std::max(ablation_risk, damage_risk);
  result.risk = std::max(qoi_risk, result.state_risk);
  const double max_rate = std::max(input.max_rate_per_s, 1.0e-4);
  result.raw_remaining_life_s = result.risk >= 1.0 ? 0.0 : (1.0 - result.risk) / max_rate;
  result.remaining_life_s = result.raw_remaining_life_s;
  if (!input.reset_session && input.has_previous_remaining_life) {
    result.remaining_life_s = std::min(
        result.raw_remaining_life_s,
        std::max(0.0, input.previous_remaining_life_s - input.dt_s));
  }
  result.first_failure_time_s =
      result.remaining_life_s <= 0.0 ? input.now_s : input.now_s + result.remaining_life_s;
  result.governing_metric = "qoi_risk";
  if (result.state_risk >= qoi_risk) {
    result.governing_metric = damage_risk >= ablation_risk ? "structure_damage" : "tps_ablation";
  }
  result.failed = result.remaining_life_s <= 0.0;
  return result;
}

std::vector<double> EstimateRemainingLifeFieldTyped(
    const FeOpReentryVehicleRemainingLifeEstimatorAtomicV1Input&,
    const std::vector<double>& damage,
    double global_risk_floor,
    double max_rate_per_s) {
  const double rate = std::max(max_rate_per_s, 1.0e-4);
  std::vector<double> rul_values(damage.size(), 0.0);
  for (std::size_t i = 0; i < damage.size(); ++i) {
    const double local_risk = std::max(Clamp01(global_risk_floor), Clamp01(damage[i]));
    rul_values[i] = local_risk >= 1.0 ? 0.0 : (1.0 - local_risk) / rate;
  }
  return rul_values;
}

}  // namespace flightenv::reentry::algorithms
