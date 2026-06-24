#include "FlightEnvTrajectory/TrajectoryPredictor.h"
#include "FlightEnvTrajectory/TrajectorySession.h"
#include "ReentryBallisticTransitionAlgorithm.hpp"

#ifdef FLIGHTENV_BALLISTIC_ADAPTER_DLL
#include "FlightEnvPlatform/Adapter/AdapterAbi.hpp"
#endif

#include <algorithm>
#include <array>
#include <chrono>
#include <cstdlib>
#include <cctype>
#include <cmath>
#include <cstring>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <string>
#include <map>
#include <memory>
#include <vector>

#include <nlohmann/json.hpp>

namespace fs = std::filesystem;
namespace traj = flightenv::trajectory;
using json = nlohmann::json;
namespace reentry_alg = flightenv::reentry::algorithms;

namespace {

constexpr const char* kRealTrajectoryAdapterId =
    "adapter.reentry.ballistic_trajectory_cpp";
constexpr const char* kDbReplayAdapterId =
    "adapter.reentry.ballistic_db_replay_cpp";
#ifdef FLIGHTENV_BALLISTIC_ADAPTER_DLL
constexpr const char* kAdapterProtocol = "dll_abi.v1";
#else
constexpr const char* kAdapterProtocol = "json_file.v1";
#endif

std::string ReadAll(const fs::path& path) {
  std::ifstream input(path, std::ios::binary);
  if (!input) {
    throw std::runtime_error("failed to open input file: " + path.string());
  }
  std::ostringstream buffer;
  buffer << input.rdbuf();
  return buffer.str();
}

void WriteAll(const fs::path& path, const std::string& text) {
  if (path.has_parent_path()) {
    fs::create_directories(path.parent_path());
  }
  std::ofstream output(path, std::ios::binary);
  if (!output) {
    throw std::runtime_error("failed to open output file: " + path.string());
  }
  output << text << '\n';
}

json LoadJson(const fs::path& path) {
  return json::parse(ReadAll(path));
}

void WriteJson(const fs::path& path, const json& value) {
  WriteAll(path, value.dump(2));
}

std::string UtcNow() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  std::tm utc {};
  gmtime_s(&utc, &t);
  std::ostringstream os;
  os << std::put_time(&utc, "%Y-%m-%dT%H:%M:%SZ");
  return os.str();
}

std::string Digest64(const json& value) {
  const std::string text = value.dump(-1, ' ', false, json::error_handler_t::replace);
  std::uint64_t hash = 1469598103934665603ULL;
  for (const unsigned char c : text) {
    hash ^= c;
    hash *= 1099511628211ULL;
  }
  std::ostringstream os;
  os << "fnv64:" << std::hex << std::setw(16) << std::setfill('0') << hash;
  return os.str();
}

void DebugAdapter(const std::string& message) {
  const char* enabled = std::getenv("FLIGHTENV_BALLISTIC_ADAPTER_DEBUG");
  const char* log_path = std::getenv("FLIGHTENV_BALLISTIC_ADAPTER_DEBUG_LOG");
  if (enabled != nullptr && std::string(enabled) == "1") {
    std::cerr << "[BallisticAdapterDebug] " << message << '\n';
  }
  if (log_path != nullptr && std::string(log_path).size() > 0) {
    std::ofstream output(log_path, std::ios::app | std::ios::binary);
    if (output) {
      output << UtcNow() << " " << message << '\n';
    }
  }
}

std::array<double, 3> ReadArray3(const json& object,
                                 const char* key,
                                 std::array<double, 3> fallback) {
  if (!object.contains(key) || object.at(key).is_null()) {
    return fallback;
  }
  const json& value = object.at(key);
  if (!value.is_array() || value.size() != 3) {
    throw std::runtime_error(std::string(key) +
                             " must be an array with exactly 3 numbers");
  }
  return {value.at(0).get<double>(), value.at(1).get<double>(),
          value.at(2).get<double>()};
}

std::string ToLower(std::string value) {
  std::transform(value.begin(), value.end(), value.begin(), [](unsigned char c) {
    return static_cast<char>(std::tolower(c));
  });
  return value;
}

traj::VelocityFrame VelocityFrameFromJson(const json& object,
                                          const char* key,
                                          traj::VelocityFrame fallback) {
  if (!object.contains(key) || object.at(key).is_null()) {
    return fallback;
  }
  const std::string value = ToLower(object.at(key).get<std::string>());
  if (value == "ned") {
    return traj::VelocityFrame::Ned;
  }
  if (value == "ecef") {
    return traj::VelocityFrame::Ecef;
  }
  if (value == "body") {
    return traj::VelocityFrame::Body;
  }
  throw std::runtime_error("velocity_frame must be one of: Ned, Ecef, Body");
}

std::string VelocityFrameToString(const traj::VelocityFrame frame) {
  switch (frame) {
    case traj::VelocityFrame::Ned:
      return "Ned";
    case traj::VelocityFrame::Ecef:
      return "Ecef";
    case traj::VelocityFrame::Body:
      return "Body";
  }
  return "Unknown";
}

json Array3ToJson(const std::array<double, 3>& values) {
  return json::array({values[0], values[1], values[2]});
}

json TrajectoryStateToJson(const traj::TrajectoryState& state) {
  return json{{"time_s", state.time_s},
              {"lla_rad_m", Array3ToJson(state.lla_rad_m)},
              {"position_ned_m", Array3ToJson(state.position_ned_m)},
              {"velocity_mps", Array3ToJson(state.velocity_mps)},
              {"velocity_frame", VelocityFrameToString(state.velocity_frame)},
              {"attitude_rad", Array3ToJson(state.attitude_rad)},
              {"body_rates_radps", Array3ToJson(state.body_rates_radps)},
              {"phase_id", state.phase_id}};
}

traj::TrajectoryState ReadTrajectoryState(const json& state_json) {
  traj::TrajectoryState state;
  state.time_s = state_json.value("time_s", state.time_s);
  state.lla_rad_m = ReadArray3(state_json, "lla_rad_m", state.lla_rad_m);
  state.position_ned_m =
      ReadArray3(state_json, "position_ned_m", state.position_ned_m);
  state.velocity_mps =
      ReadArray3(state_json, "velocity_mps", state.velocity_mps);
  state.velocity_frame =
      VelocityFrameFromJson(state_json, "velocity_frame", state.velocity_frame);
  state.attitude_rad =
      ReadArray3(state_json, "attitude_rad", state.attitude_rad);
  state.body_rates_radps =
      ReadArray3(state_json, "body_rates_radps", state.body_rates_radps);
  state.phase_id = state_json.value("phase_id", state.phase_id);
  return state;
}

const json& RequireObject(const json& object, const char* key) {
  if (!object.contains(key) || !object.at(key).is_object()) {
    throw std::runtime_error(std::string("missing object: ") + key);
  }
  return object.at(key);
}

const json& FindResource(const json& request, const std::string& resource_id) {
  const json& locks = RequireObject(request, "resource_locks");
  if (!locks.contains(resource_id)) {
    throw std::runtime_error("resource is not locked: " + resource_id);
  }
  return locks.at(resource_id);
}

double JsonNumberOr(const json& object, const char* key, double fallback) {
  if (object.is_object() && object.contains(key) && object.at(key).is_number()) {
    return object.at(key).get<double>();
  }
  return fallback;
}

bool IsPositiveFinite(double value) {
  return value > 0.0 && std::isfinite(value);
}

int JsonIntOr(const json& object, const char* key, int fallback) {
  if (object.is_object() && object.contains(key) &&
      object.at(key).is_number()) {
    return object.at(key).get<int>();
  }
  return fallback;
}

double StateValueOr(const json& state, const char* key, double fallback) {
  if (!state.is_object()) {
    return fallback;
  }
  auto read_number = [](const json& object, const char* name, double current) {
    return object.contains(name) && object.at(name).is_number()
               ? object.at(name).get<double>()
               : current;
  };
  auto read_aliases = [&](const json& object, double current) {
    current = read_number(object, key, current);
    if (std::strcmp(key, "time") == 0) {
      current = read_number(object, "time_s", current);
      current = read_number(object, "state_time_s", current);
      current = read_number(object, "sample_time_s", current);
    } else if (std::strcmp(key, "h") == 0) {
      current = read_number(object, "altitude_m", current);
      current = read_number(object, "height_m", current);
    } else if (std::strcmp(key, "ma") == 0) {
      current = read_number(object, "mach", current);
      current = read_number(object, "Mach", current);
    } else if (std::strcmp(key, "alpha") == 0) {
      current = read_number(object, "alpha_deg", current);
    } else if (std::strcmp(key, "q") == 0) {
      current = read_number(object, "dynamic_pressure", current);
      current = read_number(object, "dynamic_pressure_pa", current);
    }
    return current;
  };
  double value = fallback;
  if (state.contains("values") && state.at("values").is_object()) {
    value = read_aliases(state.at("values"), value);
  }
  return read_aliases(state, value);
}

bool LooksLikeBallisticState(const json& value) {
  if (!value.is_object()) {
    return false;
  }
  const bool has_altitude =
      value.contains("h") || value.contains("altitude_m") || value.contains("height_m");
  const bool has_mach = value.contains("ma") || value.contains("mach") || value.contains("Mach");
  const bool has_alpha = value.contains("alpha") || value.contains("alpha_deg");
  return has_altitude && has_mach && has_alpha;
}

const json* FindStatePayloadRecursive(const json& value, int depth = 0) {
  if (depth > 12) {
    return nullptr;
  }
  if (value.is_object()) {
    if (value.contains("selected_state") && value.at("selected_state").is_object()) {
      return &value.at("selected_state");
    }
    if (LooksLikeBallisticState(value)) {
      return &value;
    }
    if (value.contains("state.current") && value.at("state.current").is_object()) {
      return &value.at("state.current");
    }
    if (value.contains("state.next") && value.at("state.next").is_object()) {
      return &value.at("state.next");
    }
    if (value.contains("outputs") && value.at("outputs").is_object()) {
      const json& outputs = value.at("outputs");
      if (outputs.contains("state.current") && outputs.at("state.current").is_object()) {
        return &outputs.at("state.current");
      }
      if (outputs.contains("state.next") && outputs.at("state.next").is_object()) {
        return &outputs.at("state.next");
      }
    }
    for (auto it = value.begin(); it != value.end(); ++it) {
      if (const json* found = FindStatePayloadRecursive(it.value(), depth + 1)) {
        return found;
      }
    }
  } else if (value.is_array()) {
    for (const json& item : value) {
      if (const json* found = FindStatePayloadRecursive(item, depth + 1)) {
        return found;
      }
    }
  }
  return nullptr;
}

const json* FindInputState(const json& request) {
  if (!request.contains("payload") || !request.at("payload").is_object()) {
    return nullptr;
  }
  const json& payload = request.at("payload");
  if (payload.contains("state.current") && payload.at("state.current").is_object()) {
    return &payload.at("state.current");
  }
  if (payload.contains("input") && payload.at("input").is_object()) {
    if (const json* found = FindStatePayloadRecursive(payload.at("input"))) {
      return found;
    }
  }
  if (payload.contains("upstream")) {
    if (const json* found = FindStatePayloadRecursive(payload.at("upstream"))) {
      return found;
    }
  }
  return nullptr;
}

const json* FindExternalSelectedStateRecursive(const json& value, int depth = 0) {
  if (depth > 12 || !value.is_object()) {
    return nullptr;
  }
  if (value.contains("__external_observation__") &&
      value.at("__external_observation__").is_object()) {
    const json& observation = value.at("__external_observation__");
    if (observation.contains("selected_state") &&
        observation.at("selected_state").is_object()) {
      return &observation.at("selected_state");
    }
  }
  if (value.contains("external_observation") &&
      value.at("external_observation").is_object()) {
    const json& external = value.at("external_observation");
    if (external.contains("frame") && external.at("frame").is_object()) {
      const json& frame = external.at("frame");
      if (frame.contains("selected_state") &&
          frame.at("selected_state").is_object()) {
        return &frame.at("selected_state");
      }
    }
  }
  for (auto it = value.begin(); it != value.end(); ++it) {
    if (it.value().is_object()) {
      if (const json* found =
              FindExternalSelectedStateRecursive(it.value(), depth + 1)) {
        return found;
      }
    }
  }
  return nullptr;
}

const json* FindExternalSelectedState(const json& request) {
  if (!request.contains("payload") || !request.at("payload").is_object()) {
    return nullptr;
  }
  const json& payload = request.at("payload");
  if (payload.contains("upstream") && payload.at("upstream").is_object()) {
    if (const json* found = FindExternalSelectedStateRecursive(payload.at("upstream"))) {
      return found;
    }
  }
  if (payload.contains("input") && payload.at("input").is_object()) {
    if (const json* found = FindExternalSelectedStateRecursive(payload.at("input"))) {
      return found;
    }
  }
  return nullptr;
}

double RuntimeDeltaT(const json& request, double fallback) {
  const json& node = RequireObject(request, "node");
  if (node.contains("runtime_time") && node.at("runtime_time").is_object()) {
    const json& runtime_time = node.at("runtime_time");
    const double effective_delta =
        JsonNumberOr(runtime_time, "effective_delta_t_s", fallback);
    if (IsPositiveFinite(effective_delta)) {
      return effective_delta;
    }
    const double delta = JsonNumberOr(runtime_time, "delta_t_s", fallback);
    if (IsPositiveFinite(delta)) {
      return delta;
    }
  }
  if (node.contains("time_policy") && node.at("time_policy").is_object()) {
    const double delta = JsonNumberOr(node.at("time_policy"), "fixed_dt_s", fallback);
    if (IsPositiveFinite(delta)) {
      return delta;
    }
  }
  return fallback;
}

double RuntimeOutputTime(const json& request, double fallback) {
  const json& node = RequireObject(request, "node");
  if (!node.contains("runtime_time") || !node.at("runtime_time").is_object()) {
    return fallback;
  }
  const json& runtime_time = node.at("runtime_time");
  if (runtime_time.contains("output_time_point") &&
      runtime_time.at("output_time_point").is_object()) {
    return JsonNumberOr(runtime_time.at("output_time_point"), "run_time_s", fallback);
  }
  return fallback;
}

struct InternalIntegrationPlan {
  double requested_delta_t_s = 0.0;
  double internal_dt_s = 0.0;
  double actual_internal_dt_s = 0.0;
  int substep_count = 1;
  double target_time_s = 0.0;
  double public_output_time_s = 0.0;
  std::string policy_kind = "none";
  std::string exposure = "evidence_only";
  bool policy_used = false;
  bool numerical_substeps = true;
};

json IntegrationPolicy(const json& request) {
  const json& node = RequireObject(request, "node");
  if (node.contains("integration_policy") &&
      node.at("integration_policy").is_object()) {
    return node.at("integration_policy");
  }
  if (node.contains("runtime_time") && node.at("runtime_time").is_object()) {
    const json& runtime_time = node.at("runtime_time");
    if (runtime_time.contains("integration_policy") &&
        runtime_time.at("integration_policy").is_object()) {
      return runtime_time.at("integration_policy");
    }
  }
  return json::object();
}

InternalIntegrationPlan BuildIntegrationPlan(const json& request,
                                             double input_time_s,
                                             double fallback_delta_t_s,
                                             bool numerical_substeps) {
  InternalIntegrationPlan plan;
  plan.requested_delta_t_s = RuntimeDeltaT(request, fallback_delta_t_s);
  if (!IsPositiveFinite(plan.requested_delta_t_s)) {
    plan.requested_delta_t_s = fallback_delta_t_s;
  }
  if (!IsPositiveFinite(plan.requested_delta_t_s)) {
    plan.requested_delta_t_s = 0.05;
  }
  plan.target_time_s = input_time_s + plan.requested_delta_t_s;
  plan.public_output_time_s = RuntimeOutputTime(request, plan.target_time_s);
  plan.numerical_substeps = numerical_substeps;

  const json policy = IntegrationPolicy(request);
  plan.policy_kind = policy.value("kind", std::string("none"));
  plan.exposure = policy.value("exposure", std::string("evidence_only"));
  const double internal_dt_s =
      JsonNumberOr(policy, "internal_dt_s", plan.requested_delta_t_s);
  const int declared_substeps = JsonIntOr(policy, "substeps_per_output", 0);
  const int max_substeps = JsonIntOr(policy, "max_substeps", 0);
  plan.policy_used = policy.is_object() && !policy.empty() &&
                     IsPositiveFinite(internal_dt_s);

  if (!numerical_substeps || !plan.policy_used) {
    plan.internal_dt_s = plan.requested_delta_t_s;
    plan.actual_internal_dt_s = plan.requested_delta_t_s;
    plan.substep_count = numerical_substeps ? 1 : 0;
    return plan;
  }

  plan.internal_dt_s = internal_dt_s;
  int substeps = 1;
  if (declared_substeps > 0 &&
      std::abs(internal_dt_s * static_cast<double>(declared_substeps) -
               plan.requested_delta_t_s) <=
          std::max(1.0e-9, plan.requested_delta_t_s * 1.0e-9)) {
    substeps = declared_substeps;
  } else {
    substeps = static_cast<int>(
        std::ceil(plan.requested_delta_t_s / internal_dt_s));
  }
  substeps = std::max(1, substeps);
  if (max_substeps > 0) {
    substeps = std::min(substeps, max_substeps);
  }
  plan.substep_count = substeps;
  plan.actual_internal_dt_s =
      plan.requested_delta_t_s / static_cast<double>(plan.substep_count);
  return plan;
}

json IntegrationEvidence(const InternalIntegrationPlan& plan,
                         double actual_final_time_s) {
  return json{{"policy_kind", plan.policy_kind},
              {"policy_used", plan.policy_used},
              {"requested_delta_t_s", plan.requested_delta_t_s},
              {"internal_dt_s", plan.internal_dt_s},
              {"actual_internal_dt_s", plan.actual_internal_dt_s},
              {"substep_count", plan.substep_count},
              {"target_time_s", plan.target_time_s},
              {"final_time_s", actual_final_time_s},
              {"public_output_time_s", plan.public_output_time_s},
              {"exposure", plan.exposure},
              {"numerical_substeps", plan.numerical_substeps}};
}

json CommonResult(const json& request, const std::string& state) {
  const json& node = RequireObject(request, "node");
  return json{{"state", state},
              {"adapter_id", node.value("adapter_id", "")},
              {"execution_kind", node.value("execution_kind", "")},
              {"operator_id", node.value("operator_id", "")},
              {"adapter_protocol", kAdapterProtocol},
              {"request_digest", Digest64(request)}};
}

json BuildSimpleLifecycleResult(const json& request, const std::string& event) {
  json result = CommonResult(request, event);
  const json& node = RequireObject(request, "node");
  if (event == "describe") {
    result["supported_operator_ids"] = json::array({node.value("operator_id", "")});
    result["payload_mode"] = "json_file_contract_snapshot";
    result["thread_safety"] = "process_isolated";
    result["implementation_language"] = "cpp";
  } else if (event == "resolve") {
    json locked = json::array();
    if (request.contains("resource_locks") && request.at("resource_locks").is_object()) {
      for (auto it = request.at("resource_locks").begin();
           it != request.at("resource_locks").end(); ++it) {
        locked.push_back(it.key());
      }
    }
    result["state"] = "resolved";
    result["locked_resource_ids"] = std::move(locked);
  } else if (event == "initialize") {
    result["state"] = "initialized";
  } else if (event == "warmup") {
    result["state"] = "warmed_up";
  } else if (event == "snapshot") {
    result["state"] = "snapshot";
    result["status"] = "ok";
  } else if (event == "flush") {
    result["state"] = "flushed";
  } else if (event == "shutdown") {
    result["state"] = "stopped";
  }
  return result;
}

traj::PredictionOptions ReadPredictionOptions(const json& resource) {
  traj::PredictionOptions options;
  const json options_json = resource.value("prediction_options", json::object());
  options.step_s = options_json.value("step_s", options.step_s);
  options.horizon_s = options_json.value("horizon_s", options.horizon_s);
  options.max_samples = options_json.value("max_samples", options.max_samples);
  options.include_descent =
      options_json.value("include_descent", options.include_descent);
  options.model_id = options_json.value("model_id", options.model_id);
  return options;
}

void ApplyIntegrationPlan(traj::PredictionOptions& options,
                          const InternalIntegrationPlan& plan) {
  if (IsPositiveFinite(plan.actual_internal_dt_s)) {
    options.step_s = plan.actual_internal_dt_s;
  }
  if (IsPositiveFinite(plan.requested_delta_t_s)) {
    options.horizon_s = plan.requested_delta_t_s;
  }
  if (plan.substep_count > 0) {
    options.max_samples = std::max(2, plan.substep_count + 1);
  }
}

void ApplyInternalStepPolicy(traj::PredictionOptions& options,
                             const json& request) {
  const json policy = IntegrationPolicy(request);
  const double internal_dt_s = JsonNumberOr(policy, "internal_dt_s", 0.0);
  if (IsPositiveFinite(internal_dt_s)) {
    options.step_s = internal_dt_s;
  }
}

traj::TrajectoryState ReadDefaultInitialState(const json& resource) {
  const json initial_state =
      resource.value("default_initial_state", json::object());
  return ReadTrajectoryState(initial_state);
}

void PatchTrajectoryStateFromBallisticState(const json& state,
                                            traj::TrajectoryState& target) {
  if (!state.is_object()) {
    return;
  }
  if (state.contains("trajectory_state") && state.at("trajectory_state").is_object()) {
    target = ReadTrajectoryState(state.at("trajectory_state"));
    return;
  }

  const double time_s = StateValueOr(state, "time", target.time_s);
  const double h_m = StateValueOr(state, "h", target.lla_rad_m[2]);
  const double pos_x = StateValueOr(state, "pos_x", target.position_ned_m[0]);
  const double pos_y = StateValueOr(state, "pos_y", target.position_ned_m[1]);
  const double pos_z = StateValueOr(state, "pos_z", target.position_ned_m[2]);

  target.time_s = time_s;
  target.lla_rad_m[2] = h_m;
  target.position_ned_m = {pos_x, pos_y, pos_z};
}

FeStringRef StringLiteralRef(const char* text) {
  return FeStringRef{text, static_cast<std::uint64_t>(std::strlen(text))};
}

FeFrameReentryBallisticStateV1 EmptyBallisticFrame(double time_s) {
  FeFrameReentryBallisticStateV1 frame{};
  frame.header.schema_id = StringLiteralRef("reentry.ballistic_state.v1");
  frame.header.contract_id = StringLiteralRef("reentry.ballistic_state.v1");
  frame.header.time_s = time_s;
  frame.value.time = time_s;
  frame.uncertainty.kind = FE_UNCERTAINTY_NONE;
  return frame;
}

FeFrameReentryBallisticStateV1 BallisticFrameFromTrajectoryState(
    const traj::TrajectoryState& state) {
  FeFrameReentryBallisticStateV1 frame = EmptyBallisticFrame(state.time_s);
  frame.value.h = state.lla_rad_m[2];
  frame.value.pos_x = state.position_ned_m[0];
  frame.value.pos_y = state.position_ned_m[1];
  frame.value.pos_z = state.position_ned_m[2];
  return frame;
}

FeFrameReentryBallisticStateV1 BallisticFrameFromSample(
    const traj::TrajectorySample& sample) {
  FeFrameReentryBallisticStateV1 frame =
      BallisticFrameFromTrajectoryState(sample.state);
  frame.value.ma = sample.mach;
  frame.value.alpha = sample.angle_of_attack_rad;
  frame.value.beta = sample.sideslip_rad;
  frame.value.q = sample.dynamic_pressure_pa;
  return frame;
}

FeFrameReentryBallisticStateV1 BallisticFrameFromJsonState(
    const json& state,
    const FeFrameReentryBallisticStateV1& fallback) {
  FeFrameReentryBallisticStateV1 frame = fallback;
  frame.value.time = StateValueOr(state, "time", frame.value.time);
  frame.value.h = StateValueOr(state, "h", frame.value.h);
  frame.value.ma = StateValueOr(state, "ma", frame.value.ma);
  frame.value.alpha = StateValueOr(state, "alpha", frame.value.alpha);
  frame.value.beta = StateValueOr(state, "beta", frame.value.beta);
  frame.value.q = StateValueOr(state, "q", frame.value.q);
  frame.value.pos_x = StateValueOr(state, "pos_x", frame.value.pos_x);
  frame.value.pos_y = StateValueOr(state, "pos_y", frame.value.pos_y);
  frame.value.pos_z = StateValueOr(state, "pos_z", frame.value.pos_z);
  frame.value.rudder1 = StateValueOr(state, "rudder1", frame.value.rudder1);
  frame.value.rudder2 = StateValueOr(state, "rudder2", frame.value.rudder2);
  frame.value.rudder3 = StateValueOr(state, "rudder3", frame.value.rudder3);
  frame.value.rudder4 = StateValueOr(state, "rudder4", frame.value.rudder4);
  frame.header.time_s = frame.value.time;
  return frame;
}

json BallisticStateJsonFromTypedFrame(
    const FeFrameReentryBallisticStateV1& frame,
    const std::string& object_id,
    const std::string& source,
    const json& trajectory_state) {
  const FeReentryBallisticStateV1& state = frame.value;
  json values = {{"time", state.time},
                 {"h", state.h},
                 {"ma", state.ma},
                 {"alpha", state.alpha},
                 {"beta", state.beta},
                 {"q", state.q},
                 {"pos_x", state.pos_x},
                 {"pos_y", state.pos_y},
                 {"pos_z", state.pos_z},
                 {"rudder1", state.rudder1},
                 {"rudder2", state.rudder2},
                 {"rudder3", state.rudder3},
                 {"rudder4", state.rudder4}};
  return json{{"contract_id", "reentry.ballistic_state.v1"},
              {"frame_contract", "StateSnapshot.v1"},
              {"object_id", object_id},
              {"source", source},
              {"time_id", static_cast<int>(std::llround(state.time * 1000.0))},
              {"variables",
               json::array({"time", "h", "ma", "alpha", "beta", "q", "pos_x",
                            "pos_y", "pos_z", "rudder1", "rudder2", "rudder3",
                            "rudder4"})},
              {"values", values},
              {"inline_values",
               json::array({state.time, state.h, state.ma, state.alpha,
                            state.beta, state.q, state.pos_x, state.pos_y,
                            state.pos_z, state.rudder1, state.rudder2,
                            state.rudder3, state.rudder4})},
              {"trajectory_state", trajectory_state}};
}

json TypedTransitionEvidence(
    const reentry_alg::BallisticTransitionStepOutput& typed_step) {
  return json{{"input_dto", "FeOpReentryBallisticTransitionAtomicV1Input"},
              {"output_dto", "FeOpReentryBallisticTransitionAtomicV1Output"},
              {"input_time_s", typed_step.input_time_s},
              {"output_time_s", typed_step.output_time_s},
              {"actual_delta_t_s", typed_step.actual_delta_t_s},
              {"requested_delta_t_s", typed_step.requested_delta_t_s},
              {"monotonic_time", typed_step.monotonic_time},
              {"finite_values", typed_step.finite_values},
              {"json_operator_io_forbidden", true}};
}

json BallisticStateFromSample(const traj::TrajectorySample& sample,
                              const std::string& object_id,
                              const std::string& source) {
  return BallisticStateJsonFromTypedFrame(
      BallisticFrameFromSample(sample), object_id, source,
      TrajectoryStateToJson(sample.state));
}

json BallisticStateFromReplaySample(const json& sample,
                                    const std::string& object_id,
                                    const std::string& source) {
  const double time_s = sample.value("time", 0.0);
  const double h_m = sample.value("h", 0.0);
  json values = {{"time", time_s},
                 {"h", h_m},
                 {"ma", sample.value("ma", 0.0)},
                 {"alpha", sample.value("alpha", 0.0)},
                 {"beta", sample.value("beta", 0.0)},
                 {"q", sample.value("q", 0.0)},
                 {"pos_x", sample.value("pos_x", 0.0)},
                 {"pos_y", sample.value("pos_y", 0.0)},
                 {"pos_z", sample.value("pos_z", -h_m)},
                 {"rudder1", sample.value("rudder1", 0.0)},
                 {"rudder2", sample.value("rudder2", 0.0)},
                 {"rudder3", sample.value("rudder3", 0.0)},
                 {"rudder4", sample.value("rudder4", 0.0)}};
  traj::TrajectoryState trajectory_state;
  trajectory_state.time_s = time_s;
  trajectory_state.lla_rad_m[2] = h_m;
  trajectory_state.position_ned_m = {
      values.at("pos_x").get<double>(), values.at("pos_y").get<double>(),
      values.at("pos_z").get<double>()};
  return json{{"contract_id", "reentry.ballistic_state.v1"},
              {"frame_contract", "StateSnapshot.v1"},
              {"object_id", object_id},
              {"source", source},
              {"time_id", static_cast<int>(std::llround(time_s * 1000.0))},
              {"variables",
               json::array({"time", "h", "ma", "alpha", "beta", "q", "pos_x",
                            "pos_y", "pos_z", "rudder1", "rudder2", "rudder3",
                            "rudder4"})},
              {"values", values},
              {"inline_values",
               json::array({values.at("time"), values.at("h"), values.at("ma"),
                            values.at("alpha"), values.at("beta"), values.at("q"),
                            values.at("pos_x"), values.at("pos_y"),
                            values.at("pos_z"), values.at("rudder1"),
                            values.at("rudder2"), values.at("rudder3"),
                            values.at("rudder4")})},
              {"trajectory_state", TrajectoryStateToJson(trajectory_state)}};
}

std::size_t SelectSampleAtOrAfter(
    const std::vector<traj::TrajectorySample>& samples,
    double target_time_s) {
  if (samples.empty()) {
    throw std::runtime_error("trajectory prediction produced no samples");
  }
  std::size_t selected_index = samples.size() - 1;
  for (std::size_t i = 0; i < samples.size(); ++i) {
    if (samples[i].state.time_s >= target_time_s - 1.0e-9) {
      selected_index = i;
      break;
    }
  }
  return selected_index;
}

json PublicSampleToJson(const traj::TrajectorySample& sample,
                        const std::string& object_id,
                        const std::string& source) {
  json samples = json::array();
  samples.push_back(BallisticStateFromSample(sample, object_id, source));
  return samples;
}

std::vector<traj::NamedScalar> ReadModelParameters(const json& resource) {
  std::vector<traj::NamedScalar> result;
  if (!resource.contains("model_parameters") ||
      !resource.at("model_parameters").is_array()) {
    return result;
  }
  for (const json& item : resource.at("model_parameters")) {
    traj::NamedScalar scalar;
    scalar.name = item.value("name", "");
    scalar.value = item.value("value", 0.0);
    if (!scalar.name.empty()) {
      result.push_back(std::move(scalar));
    }
  }
  return result;
}

json ExecuteRealTrajectory(const json& request) {
  const json& resource = FindResource(request, "model.relation.ballistic_transition");
  traj::PredictionRequest prediction_request;
  prediction_request.initial_state = ReadDefaultInitialState(resource);
  prediction_request.options = ReadPredictionOptions(resource);
  prediction_request.vehicle_profile = resource.value("vehicle_profile", "");
  prediction_request.environment_profile = resource.value("environment_profile", "");
  prediction_request.model_parameters = ReadModelParameters(resource);

  const json* input_state = FindInputState(request);
  const bool used_previous_state = input_state != nullptr;
  if (input_state) {
    PatchTrajectoryStateFromBallisticState(*input_state, prediction_request.initial_state);
  }
  FeFrameReentryBallisticStateV1 typed_input =
      BallisticFrameFromTrajectoryState(prediction_request.initial_state);
  if (input_state) {
    typed_input = BallisticFrameFromJsonState(*input_state, typed_input);
  }
  const double input_time_s = prediction_request.initial_state.time_s;
  const InternalIntegrationPlan integration_plan =
      BuildIntegrationPlan(request, input_time_s, 0.05, true);
  ApplyIntegrationPlan(prediction_request.options, integration_plan);

  auto predictor = traj::CreateTrajectoryPredictor();
  const traj::PredictionResult prediction_result =
      predictor->Predict(prediction_request);
  if (!prediction_result.ok || prediction_result.samples.empty()) {
    throw std::runtime_error("trajectory prediction failed: " +
                             prediction_result.diagnostic);
  }

  const std::size_t selected_index = SelectSampleAtOrAfter(
      prediction_result.samples, integration_plan.target_time_s);
  const traj::TrajectorySample& selected = prediction_result.samples[selected_index];
  const double output_time_s = selected.state.time_s;
  const std::string object_id = request.value("object_id", "reentry_vehicle");
  FeOpReentryBallisticTransitionAtomicV1Input operator_input{};
  operator_input.state_current = typed_input;
  const auto typed_step = reentry_alg::BuildBallisticTransitionStep(
      reentry_alg::BallisticTransitionStepInput{
          operator_input, integration_plan.requested_delta_t_s},
      BallisticFrameFromSample(selected));
  json state_next = BallisticStateJsonFromTypedFrame(
      typed_step.io.state_next, object_id, "FlightEnvTrajectory.lib",
      TrajectoryStateToJson(selected.state));
  json typed_transition = TypedTransitionEvidence(typed_step);
  const json integration_evidence =
      IntegrationEvidence(integration_plan, output_time_s);
  typed_transition["internal_integration"] = integration_evidence;

  json result = CommonResult(request, "executed");
  result.update(json{{"source", "FlightEnvTrajectory.lib"},
                     {"adapter_backend", "cpp_direct_trajectory_library"},
                     {"model_id", prediction_request.options.model_id},
                     {"legacy_model_id", resource.value("legacy_model_id", "")},
                     {"input_time_s", input_time_s},
                     {"output_time_s", output_time_s},
                     {"delta_t_s", output_time_s - input_time_s},
                     {"requested_delta_t_s", integration_plan.requested_delta_t_s},
                     {"internal_integration", integration_evidence},
                     {"used_previous_state", used_previous_state},
                     {"selected_sample_index", selected_index},
                     {"trajectory_sample_count", prediction_result.samples.size()},
                     {"trajectory_diagnostic", prediction_result.diagnostic},
                     {"typed_transition", typed_transition},
                     {"outputs",
                      json{{"state.next", state_next},
                           {"trajectory.samples",
                            PublicSampleToJson(selected, object_id,
                                               "FlightEnvTrajectory.lib")}}}});
  return result;
}

fs::path ResolveObjectUri(const std::string& uri) {
  constexpr const char* prefix = "object://";
  const std::string prefix_value(prefix);
  if (uri.rfind(prefix_value, 0) == 0) {
    const fs::path workspace_root = fs::current_path();
    return workspace_root / "flightenv-object-reentry-vehicle" /
           uri.substr(prefix_value.size());
  }
  return fs::path(uri);
}

json InterpolateReplaySample(const std::vector<json>& samples, double target_time_s) {
  if (samples.empty()) {
    throw std::runtime_error("trajectory replay has no samples");
  }
  if (samples.size() == 1 || target_time_s <= samples.front().value("time", 0.0)) {
    return samples.front();
  }
  const double last_time = samples.back().value("time", 0.0);
  if (target_time_s >= last_time) {
    return samples.back();
  }
  for (std::size_t i = 1; i < samples.size(); ++i) {
    const double t0 = samples[i - 1].value("time", 0.0);
    const double t1 = samples[i].value("time", t0);
    if (target_time_s > t1) {
      continue;
    }
    const double span = t1 - t0;
    const double r = span > 0.0 ? (target_time_s - t0) / span : 0.0;
    json out = samples[i - 1];
    out["time"] = target_time_s;
    static const char* keys[] = {"h",      "ma",      "alpha", "beta",  "q",
                                 "pos_x",  "pos_y",   "pos_z", "rudder1",
                                 "rudder2", "rudder3", "rudder4"};
    for (const char* key : keys) {
      const double v0 = samples[i - 1].value(key, 0.0);
      const double v1 = samples[i].value(key, v0);
      out[key] = v0 + (v1 - v0) * r;
    }
    out["interpolation"] = json{{"kind", "linear"},
                                {"bracket_start_time_s", t0},
                                {"bracket_end_time_s", t1},
                                {"ratio", r}};
    return out;
  }
  return samples.back();
}

json ExecuteDbReplay(const json& request) {
  const json& dataset = FindResource(request, "dataset.trajectory.replay.primary");
  const std::string uri =
      dataset.value("uri", "object://fixtures/ballistic_replay_trajectory.json");
  const fs::path replay_path = ResolveObjectUri(uri);
  const json replay = LoadJson(replay_path);
  if (!replay.contains("samples") || !replay.at("samples").is_array()) {
    throw std::runtime_error("trajectory replay samples must be an array: " +
                             replay_path.string());
  }
  std::vector<json> samples;
  for (const json& item : replay.at("samples")) {
    samples.push_back(item);
  }
  std::sort(samples.begin(), samples.end(), [](const json& lhs, const json& rhs) {
    return lhs.value("time", 0.0) < rhs.value("time", 0.0);
  });
  if (samples.empty()) {
    throw std::runtime_error("trajectory replay has no samples: " +
                             replay_path.string());
  }

  const double delta_t_s = RuntimeDeltaT(request, 0.05);
  const json* input_state = FindInputState(request);
  const bool used_previous_state = input_state != nullptr;
  const double fallback_input_time = samples.front().value("time", 0.0);
  const double input_time_s =
      input_state ? StateValueOr(*input_state, "time", fallback_input_time)
                  : fallback_input_time;
  const double fallback_output_time = RuntimeOutputTime(request, input_time_s + delta_t_s);
  const double output_time_s =
      input_state ? input_time_s + delta_t_s : fallback_output_time;
  InternalIntegrationPlan integration_plan =
      BuildIntegrationPlan(request, input_time_s, delta_t_s, false);
  integration_plan.target_time_s = output_time_s;
  integration_plan.public_output_time_s = output_time_s;

  const json selected = InterpolateReplaySample(samples, output_time_s);
  const std::string object_id = request.value("object_id", "reentry_vehicle");
  json state_next =
      BallisticStateFromReplaySample(selected, object_id, "database_replay");
  const json integration_evidence =
      IntegrationEvidence(integration_plan, output_time_s);

  json compact_samples = json::array();
  const std::size_t compact_count = std::min<std::size_t>(samples.size(), 256);
  for (std::size_t i = 0; i < compact_count; ++i) {
    compact_samples.push_back(
        BallisticStateFromReplaySample(samples[i], object_id, "database_replay"));
  }

  json result = CommonResult(request, "executed");
  result.update(json{{"source", "database_replay"},
                     {"adapter_backend", "cpp_database_replay"},
                     {"trajectory_id", replay.value("trajectory_id", dataset.value("trajectory_id", ""))},
                     {"dataset_resource_id", dataset.value("resource_id", "dataset.trajectory.replay.primary")},
                     {"replay_ref", replay_path.string()},
                     {"input_time_s", input_time_s},
                     {"output_time_s", output_time_s},
                     {"delta_t_s", output_time_s - input_time_s},
                     {"requested_delta_t_s", delta_t_s},
                     {"internal_integration", integration_evidence},
                     {"used_previous_state", used_previous_state},
                     {"sample_count", samples.size()},
                     {"interpolation", selected.value("interpolation", json{{"kind", "sample_or_clamp"}})},
                     {"outputs",
                      json{{"state.next", state_next},
                           {"trajectory.samples", std::move(compact_samples)}}}});
  return result;
}

#ifdef FLIGHTENV_BALLISTIC_ADAPTER_DLL

struct AdapterHandle {
  bool initialized = false;
  std::string adapter_id;
  std::string operator_id;
  std::map<std::string, int> counters;
  std::vector<std::string> locked_resource_ids;

  std::unique_ptr<traj::ITrajectorySession> trajectory_session;
  bool trajectory_session_initialized = false;
  bool trajectory_initialized_from_input = false;
  std::vector<traj::TrajectorySample> trajectory_recent_samples;

  std::vector<json> replay_samples;
  std::string replay_ref;
  std::string replay_id;
  double replay_current_time_s = 0.0;
  bool replay_loaded = false;
  bool replay_initialized_from_input = false;
};

json ParseRequest(const char* request_json) {
  if (request_json == nullptr) {
    throw std::runtime_error("request_json is null");
  }
  return json::parse(request_json);
}

json Ok(json result) {
  return json{{"schema_version", "flightenv.platform.adapter_response.v1"},
              {"status", "ok"},
              {"generated_at_utc", UtcNow()},
              {"result", std::move(result)}};
}

json AdapterFail(const std::string& reason) {
  return json{{"schema_version", "flightenv.platform.adapter_response.v1"},
              {"status", "failed"},
              {"generated_at_utc", UtcNow()},
              {"reason", reason}};
}

int WriteResponse(const json& response,
                  char* response_json,
                  std::uint64_t* response_json_size) {
  if (response_json_size == nullptr) {
    return static_cast<int>(flightenv::platform::AdapterAbiStatus::FatalError);
  }
  const std::string text = response.dump(-1, ' ', false,
                                         json::error_handler_t::replace);
  const std::uint64_t required =
      static_cast<std::uint64_t>(text.size());
  if (response_json == nullptr || *response_json_size < required) {
    *response_json_size = required;
    return static_cast<int>(
        flightenv::platform::AdapterAbiStatus::BufferTooSmall);
  }
  std::memcpy(response_json, text.data(), text.size());
  *response_json_size = required;
  return static_cast<int>(flightenv::platform::AdapterAbiStatus::Ok);
}

std::vector<std::string> ResourceRefs(const json& request) {
  std::vector<std::string> refs;
  if (!request.contains("node") || !request.at("node").is_object()) {
    return refs;
  }
  const json& node = request.at("node");
  if (!node.contains("resource_refs") || !node.at("resource_refs").is_array()) {
    return refs;
  }
  for (const json& item : node.at("resource_refs")) {
    if (item.is_string()) {
      refs.push_back(item.get<std::string>());
    }
  }
  return refs;
}

void EnsureResourcesLocked(const json& request,
                           const std::vector<std::string>& refs) {
  const json& locks = RequireObject(request, "resource_locks");
  for (const std::string& ref : refs) {
    if (!locks.contains(ref)) {
      throw std::runtime_error("resource is not locked: " + ref);
    }
  }
}

void AddModelParameter(std::vector<traj::NamedScalar>& parameters,
                       const std::string& name,
                       double value) {
  traj::NamedScalar scalar;
  scalar.name = name;
  scalar.value = value;
  parameters.push_back(std::move(scalar));
}

traj::PredictionRequest BuildRealSessionRequest(const json& request,
                                                bool prefer_input_state,
                                                bool* used_input_state) {
  DebugAdapter("BuildRealSessionRequest: begin");
  const json& resource = FindResource(request, "model.relation.ballistic_transition");
  traj::PredictionRequest prediction_request;
  prediction_request.initial_state = ReadDefaultInitialState(resource);
  prediction_request.options = ReadPredictionOptions(resource);
  ApplyInternalStepPolicy(prediction_request.options, request);
  prediction_request.vehicle_profile = resource.value("vehicle_profile", "");
  prediction_request.environment_profile = resource.value("environment_profile", "");
  prediction_request.model_parameters = ReadModelParameters(resource);

  if (resource.value("phase_sequence", "") == "full") {
    AddModelParameter(prediction_request.model_parameters,
                      "legacy.full_phase_sequence", 1.0);
  }
  if (resource.value("force_legacy_full_phase", false)) {
    AddModelParameter(prediction_request.model_parameters,
                      "legacy.full_phase_sequence", 1.0);
  }

  const std::string init_uri =
      resource.value("legacy_input_file",
                     resource.value("initialization_resource_uri", ""));
  if (!init_uri.empty()) {
    prediction_request.initialization_resource_uri =
        ResolveObjectUri(init_uri).string();
  }
  DebugAdapter("BuildRealSessionRequest: model_id=" +
               prediction_request.options.model_id + " init_uri=" +
               prediction_request.initialization_resource_uri);

  const json* input_state = FindInputState(request);
  const bool has_input_state = input_state != nullptr;
  if (prefer_input_state && input_state) {
    PatchTrajectoryStateFromBallisticState(*input_state,
                                           prediction_request.initial_state);
  }
  if (used_input_state != nullptr) {
    *used_input_state = has_input_state && prefer_input_state;
  }
  DebugAdapter("BuildRealSessionRequest: ok used_input_state=" +
               std::to_string(has_input_state && prefer_input_state));
  return prediction_request;
}

json SnapshotToJson(const traj::TrajectorySessionSnapshot& snapshot) {
  return json{{"initialized", snapshot.initialized},
              {"finished", snapshot.finished},
              {"diagnostic", snapshot.diagnostic},
              {"phase_id", snapshot.phase_id},
              {"step_index", snapshot.step_index},
              {"current_state",
               TrajectoryStateToJson(snapshot.current_sample.state)}};
}

void InitializeRealTrajectorySession(AdapterHandle* handle,
                                     const json& request,
                                     bool prefer_input_state) {
  DebugAdapter("InitializeRealTrajectorySession: begin");
  bool used_input_state = false;
  traj::PredictionRequest prediction_request =
      BuildRealSessionRequest(request, prefer_input_state, &used_input_state);
  DebugAdapter("InitializeRealTrajectorySession: create session");
  handle->trajectory_session =
      traj::CreateTrajectorySession(prediction_request.options.model_id);
  if (!handle->trajectory_session) {
    throw std::runtime_error("unknown trajectory session model_id: " +
                             prediction_request.options.model_id);
  }
  DebugAdapter("InitializeRealTrajectorySession: session initialize");
  const traj::PredictionResult init =
      handle->trajectory_session->Initialize(prediction_request);
  DebugAdapter("InitializeRealTrajectorySession: session initialize returned ok=" +
               std::to_string(init.ok) + " samples=" +
               std::to_string(init.samples.size()) + " diagnostic=" +
               init.diagnostic);
  if (!init.ok || init.samples.empty()) {
    throw std::runtime_error("trajectory session initialize failed: " +
                             init.diagnostic);
  }
  handle->trajectory_recent_samples = init.samples;
  handle->trajectory_session_initialized = true;
  handle->trajectory_initialized_from_input = used_input_state;
  DebugAdapter("InitializeRealTrajectorySession: ok");
}

json ExecuteRealTrajectorySession(AdapterHandle* handle, const json& request) {
  DebugAdapter("ExecuteRealTrajectorySession: begin");
  const json* external_selected_state = FindExternalSelectedState(request);
  const json* input_state = FindInputState(request);
  if (external_selected_state != nullptr) {
    input_state = external_selected_state;
  }
  const bool has_input_state = input_state != nullptr;
  bool rebased_from_input_state = false;
  if (!handle->trajectory_session_initialized) {
    DebugAdapter("ExecuteRealTrajectorySession: initialize before step");
    InitializeRealTrajectorySession(handle, request, has_input_state);
  } else if (has_input_state) {
    bool used_input_state = false;
    traj::PredictionRequest rebase_request =
        BuildRealSessionRequest(request, true, &used_input_state);
    if (used_input_state) {
      const traj::PredictionResult rebase =
          handle->trajectory_session->Rebase(rebase_request.initial_state);
      if (!rebase.ok || rebase.samples.empty()) {
        throw std::runtime_error("trajectory session rebase failed: " +
                                 rebase.diagnostic);
      }
      handle->trajectory_recent_samples.push_back(rebase.samples.front());
      handle->trajectory_initialized_from_input = true;
      rebased_from_input_state = true;
    }
  }

  const traj::TrajectorySessionSnapshot before_step =
      handle->trajectory_session->Snapshot();
  const double input_time_s = before_step.current_sample.state.time_s;
  const InternalIntegrationPlan integration_plan =
      BuildIntegrationPlan(request, input_time_s, 0.05, true);
  traj::TrajectoryStepOptions step_options;
  step_options.delta_t_s = integration_plan.requested_delta_t_s;
  step_options.max_internal_steps = 200000;
  step_options.stop_at_impact = true;
  FeFrameReentryBallisticStateV1 typed_input =
      BallisticFrameFromSample(before_step.current_sample);
  if (input_state) {
    typed_input = BallisticFrameFromJsonState(*input_state, typed_input);
  }
  DebugAdapter("ExecuteRealTrajectorySession: step dt=" +
               std::to_string(step_options.delta_t_s));
  const traj::TrajectoryStepResult step =
      handle->trajectory_session->Step(step_options);
  DebugAdapter("ExecuteRealTrajectorySession: step returned ok=" +
               std::to_string(step.ok) + " diagnostic=" + step.diagnostic);
  if (!step.ok) {
    throw std::runtime_error("trajectory session step failed: " +
                             step.diagnostic);
  }
  handle->trajectory_recent_samples.push_back(step.sample);
  const std::string object_id = request.value("object_id", "reentry_vehicle");
  json compact_samples = json::array();
  const std::size_t start =
      handle->trajectory_recent_samples.size() > 256
          ? handle->trajectory_recent_samples.size() - 256
          : 0;
  for (std::size_t i = start; i < handle->trajectory_recent_samples.size(); ++i) {
    compact_samples.push_back(BallisticStateFromSample(
        handle->trajectory_recent_samples[i], object_id,
        "FlightEnvTrajectory.session"));
  }

  const traj::TrajectorySessionSnapshot snapshot =
      handle->trajectory_session->Snapshot();
  FeOpReentryBallisticTransitionAtomicV1Input operator_input{};
  operator_input.state_current = typed_input;
  FeFrameReentryBallisticStateV1 output_candidate =
      BallisticFrameFromSample(step.sample);
  traj::TrajectoryState output_trajectory_state = step.sample.state;
  bool output_rebased_to_external_state = false;
  if (external_selected_state != nullptr &&
      LooksLikeBallisticState(*external_selected_state)) {
    output_candidate =
        BallisticFrameFromJsonState(*external_selected_state, output_candidate);
    PatchTrajectoryStateFromBallisticState(*external_selected_state,
                                           output_trajectory_state);
    output_rebased_to_external_state = true;
  }
  const auto typed_step = reentry_alg::BuildBallisticTransitionStep(
      reentry_alg::BallisticTransitionStepInput{operator_input,
                                                integration_plan.requested_delta_t_s},
      output_candidate);
  json state_next = BallisticStateJsonFromTypedFrame(
      typed_step.io.state_next, object_id, "FlightEnvTrajectory.session",
      TrajectoryStateToJson(output_trajectory_state));
  json typed_transition = TypedTransitionEvidence(typed_step);
  const json integration_evidence =
      IntegrationEvidence(integration_plan, typed_step.output_time_s);
  typed_transition["internal_integration"] = integration_evidence;
  json result = CommonResult(request, "executed");
  result.update(json{
      {"source", "FlightEnvTrajectory.lib"},
      {"adapter_backend", "cpp_stateful_trajectory_session"},
      {"session_initialized", handle->trajectory_session_initialized},
      {"initialized_from_input_state", handle->trajectory_initialized_from_input},
      {"rebased_from_input_state", rebased_from_input_state},
      {"step_mode",
       rebased_from_input_state ? "input_driven_step" : "free_run_step"},
      {"execute_count", handle->counters["execute"]},
      {"input_time_s", input_time_s},
      {"output_time_s", typed_step.output_time_s},
      {"delta_t_s", typed_step.output_time_s - input_time_s},
      {"requested_delta_t_s", integration_plan.requested_delta_t_s},
      {"internal_integration", integration_evidence},
      {"output_rebased_to_external_state", output_rebased_to_external_state},
      {"phase_id", step.phase_id},
      {"step_index", step.step_index},
      {"finished", step.finished},
      {"trajectory_diagnostic", step.diagnostic},
      {"typed_transition", typed_transition},
      {"session_snapshot", SnapshotToJson(snapshot)},
      {"outputs",
       json{{"state.next", std::move(state_next)},
            {"trajectory.samples", std::move(compact_samples)}}}});
  return result;
}

void LoadReplayDataset(AdapterHandle* handle, const json& request) {
  const json& dataset = FindResource(request, "dataset.trajectory.replay.primary");
  const std::string uri =
      dataset.value("uri", "object://fixtures/ballistic_replay_trajectory.json");
  const fs::path replay_path = ResolveObjectUri(uri);
  const json replay = LoadJson(replay_path);
  if (!replay.contains("samples") || !replay.at("samples").is_array()) {
    throw std::runtime_error("trajectory replay samples must be an array: " +
                             replay_path.string());
  }
  handle->replay_samples.clear();
  for (const json& item : replay.at("samples")) {
    handle->replay_samples.push_back(item);
  }
  std::sort(handle->replay_samples.begin(), handle->replay_samples.end(),
            [](const json& lhs, const json& rhs) {
              return lhs.value("time", 0.0) < rhs.value("time", 0.0);
            });
  if (handle->replay_samples.empty()) {
    throw std::runtime_error("trajectory replay has no samples: " +
                             replay_path.string());
  }
  handle->replay_ref = replay_path.string();
  handle->replay_id =
      replay.value("trajectory_id", dataset.value("trajectory_id", ""));
  handle->replay_current_time_s =
      handle->replay_samples.front().value("time", 0.0);
  handle->replay_loaded = true;
  handle->replay_initialized_from_input = false;
}

json ExecuteDbReplaySession(AdapterHandle* handle, const json& request) {
  if (!handle->replay_loaded) {
    LoadReplayDataset(handle, request);
  }
  const double delta_t_s = RuntimeDeltaT(request, 0.05);
  const json* input_state = FindInputState(request);
  bool rebased_from_input_state = false;
  if (input_state) {
    handle->replay_current_time_s =
        StateValueOr(*input_state, "time", handle->replay_current_time_s);
    handle->replay_initialized_from_input = true;
    rebased_from_input_state = true;
  }
  const double input_time_s = handle->replay_current_time_s;
  const double output_time_s = input_time_s + delta_t_s;
  InternalIntegrationPlan integration_plan =
      BuildIntegrationPlan(request, input_time_s, delta_t_s, false);
  integration_plan.target_time_s = output_time_s;
  integration_plan.public_output_time_s = output_time_s;
  const json selected = InterpolateReplaySample(handle->replay_samples,
                                                output_time_s);
  handle->replay_current_time_s = selected.value("time", output_time_s);

  const std::string object_id = request.value("object_id", "reentry_vehicle");
  json compact_samples = json::array();
  const std::size_t compact_count =
      std::min<std::size_t>(handle->replay_samples.size(), 256);
  for (std::size_t i = 0; i < compact_count; ++i) {
    compact_samples.push_back(BallisticStateFromReplaySample(
        handle->replay_samples[i], object_id, "database_replay.session"));
  }

  const json integration_evidence =
      IntegrationEvidence(integration_plan, handle->replay_current_time_s);
  json result = CommonResult(request, "executed");
  result.update(json{
      {"source", "database_replay"},
      {"adapter_backend", "cpp_stateful_database_replay_session"},
      {"trajectory_id", handle->replay_id},
      {"replay_ref", handle->replay_ref},
      {"session_initialized", handle->replay_loaded},
      {"initialized_from_input_state", handle->replay_initialized_from_input},
      {"rebased_from_input_state", rebased_from_input_state},
      {"step_mode",
       rebased_from_input_state ? "input_driven_step" : "free_run_step"},
      {"execute_count", handle->counters["execute"]},
      {"input_time_s", input_time_s},
      {"output_time_s", handle->replay_current_time_s},
      {"delta_t_s", handle->replay_current_time_s - input_time_s},
      {"requested_delta_t_s", delta_t_s},
      {"internal_integration", integration_evidence},
      {"sample_count", handle->replay_samples.size()},
      {"interpolation",
       selected.value("interpolation", json{{"kind", "sample_or_clamp"}})},
      {"outputs",
       json{{"state.next",
             BallisticStateFromReplaySample(selected, object_id,
                                            "database_replay.session")},
            {"trajectory.samples", std::move(compact_samples)}}}});
  return result;
}

json LifecycleResult(AdapterHandle* handle,
                     const json& request,
                     const std::string& event) {
  DebugAdapter("LifecycleResult: event=" + event);
  ++handle->counters[event];
  const json& node = RequireObject(request, "node");
  handle->adapter_id = node.value("adapter_id", "");
  handle->operator_id = node.value("operator_id", "");
  if (event == "describe") {
    return json{{"adapter_id", handle->adapter_id},
                {"execution_kind", "plugin_dll"},
                {"adapter_protocol", "dll_abi.v1"},
                {"supported_operator_ids",
                 json::array({"reentry.ballistic_transition.atomic.v1",
                              "reentry.ballistic_db_replay_transition.atomic.v1"})},
                {"thread_safety", "host_serialized_shared_context"},
                {"initialization_scope", "adapter_handle_session"}};
  }
  if (event == "resolve") {
    handle->locked_resource_ids = ResourceRefs(request);
    EnsureResourcesLocked(request, handle->locked_resource_ids);
    return json{{"state", "resolved"},
                {"adapter_id", handle->adapter_id},
                {"locked_resource_ids", handle->locked_resource_ids}};
  }
  if (event == "initialize") {
    if (handle->adapter_id == kRealTrajectoryAdapterId) {
      InitializeRealTrajectorySession(handle, request, false);
    } else if (handle->adapter_id == kDbReplayAdapterId) {
      LoadReplayDataset(handle, request);
    } else {
      throw std::runtime_error("unsupported ballistic adapter_id: " +
                               handle->adapter_id);
    }
    handle->initialized = true;
    return json{{"state", "initialized"},
                {"adapter_id", handle->adapter_id},
                {"initialization_scope", "adapter_handle_session"},
                {"session_initialized", true},
                {"counters", handle->counters}};
  }
  if (event == "warmup") {
    if (!handle->initialized) {
      throw std::runtime_error("warmup called before initialize");
    }
    return json{{"state", "warmed_up"},
                {"adapter_id", handle->adapter_id},
                {"operator_id", handle->operator_id}};
  }
  if (event == "execute") {
    if (!handle->initialized) {
      throw std::runtime_error("execute called before initialize");
    }
    if (handle->adapter_id == kRealTrajectoryAdapterId) {
      return ExecuteRealTrajectorySession(handle, request);
    }
    if (handle->adapter_id == kDbReplayAdapterId) {
      return ExecuteDbReplaySession(handle, request);
    }
    throw std::runtime_error("unsupported ballistic adapter_id: " +
                             handle->adapter_id);
  }
  if (event == "snapshot") {
    json snapshot = json{{"state", handle->initialized ? "ready" : "created"},
                         {"status", "ok"},
                         {"adapter_id", handle->adapter_id},
                         {"operator_id", handle->operator_id},
                         {"locked_resource_ids", handle->locked_resource_ids},
                         {"counters", handle->counters}};
    if (handle->trajectory_session) {
      snapshot["trajectory_session"] =
          SnapshotToJson(handle->trajectory_session->Snapshot());
    }
    if (handle->replay_loaded) {
      snapshot["replay_session"] =
          json{{"replay_ref", handle->replay_ref},
               {"trajectory_id", handle->replay_id},
               {"current_time_s", handle->replay_current_time_s},
               {"sample_count", handle->replay_samples.size()}};
    }
    return snapshot;
  }
  if (event == "flush") {
    return json{{"state", "flushed"}, {"adapter_id", handle->adapter_id}};
  }
  if (event == "shutdown") {
    handle->trajectory_session.reset();
    handle->trajectory_session_initialized = false;
    handle->replay_samples.clear();
    handle->replay_loaded = false;
    handle->initialized = false;
    return json{{"state", "stopped"},
                {"adapter_id", handle->adapter_id},
                {"counters", handle->counters}};
  }
  throw std::runtime_error("unsupported adapter event: " + event);
}

int Call(AdapterHandle* handle,
         const char* request_json,
         char* response_json,
         std::uint64_t* response_json_size,
         const std::string& event) {
  try {
    DebugAdapter("Call: begin event=" + event);
    if (handle == nullptr) {
      throw std::runtime_error("null adapter handle");
    }
    const json request = ParseRequest(request_json);
    DebugAdapter("Call: parsed request event=" + event);
    const json lifecycle_result = LifecycleResult(handle, request, event);
    DebugAdapter("Call: lifecycle returned event=" + event);
    return WriteResponse(Ok(lifecycle_result), response_json,
                         response_json_size);
  } catch (const std::exception& ex) {
    DebugAdapter(std::string("Call: failed event=") + event + " reason=" +
                 ex.what());
    return WriteResponse(AdapterFail(ex.what()), response_json,
                         response_json_size);
  }
}

char* DuplicateCString(const std::string& text) {
  char* out = new char[text.size() + 1];
  std::memcpy(out, text.c_str(), text.size() + 1);
  return out;
}

std::string CompactJsonText(const json& value) {
  return value.dump(-1, ' ', false, json::error_handler_t::replace);
}

FeFrameReentryBallisticStateV1 ExtractStateNextFrame(const json& result) {
  if (!result.contains("outputs") || !result.at("outputs").is_object() ||
      !result.at("outputs").contains("state.next") ||
      !result.at("outputs").at("state.next").is_object()) {
    throw std::runtime_error("typed ABI v2 requires object output port state.next");
  }
  const double output_time_s = result.value("output_time_s", 0.0);
  return BallisticFrameFromJsonState(result.at("outputs").at("state.next"),
                                     EmptyBallisticFrame(output_time_s));
}

json TypedStateNextPlaceholder(const json& result) {
  return json{{"representation", "typed_buffer_ref"},
              {"port_id", "state.next"},
              {"contract_id", "reentry.ballistic_state.v1"},
              {"frame_contract", "StateSnapshot.v1"},
              {"typed_schema_id", "reentry.ballistic_state.v1"},
              {"typed_dto_name", "FeFrameReentryBallisticStateV1"},
              {"typed_buffer_format", "fe_frame_reentry_ballistic_state_v1.binary.v1"},
              {"output_time_s", result.value("output_time_s", 0.0)}};
}

bool TryReadTypedBallisticInput(
    const flightenv::platform::AdapterTypedExecuteRequestV2* typed_request,
    FeFrameReentryBallisticStateV1* out,
    std::string* buffer_id) {
  if (!typed_request || !out || !typed_request->inputs) {
    return false;
  }
  for (std::uint64_t i = 0; i < typed_request->input_count; ++i) {
    const flightenv::platform::AdapterTypedBufferView& input = typed_request->inputs[i];
    const std::string schema = input.schema_id ? input.schema_id : "";
    const std::string dto = input.dto_name ? input.dto_name : "";
    if (schema != "reentry.ballistic_state.v1" ||
        dto != "FeFrameReentryBallisticStateV1" ||
        input.data == nullptr ||
        input.byte_size < sizeof(FeFrameReentryBallisticStateV1)) {
      continue;
    }
    std::memcpy(out, input.data, sizeof(FeFrameReentryBallisticStateV1));
    if (buffer_id) {
      *buffer_id = input.buffer_id ? input.buffer_id : "";
    }
    return true;
  }
  return false;
}

flightenv::platform::AdapterAbiStatus CallTypedExecute(
    AdapterHandle* handle,
    const flightenv::platform::AdapterTypedExecuteRequestV2* typed_request,
    flightenv::platform::AdapterTypedExecuteResultV2* typed_result) {
  try {
    if (handle == nullptr || typed_request == nullptr || typed_result == nullptr) {
      throw std::runtime_error("typed ABI v2 execute received null handle or request");
    }
    if (typed_request->abi_version == nullptr ||
        std::string(typed_request->abi_version) != flightenv::platform::kAdapterTypedAbiVersion) {
      throw std::runtime_error("unsupported typed ABI version");
    }
    if (!typed_request->allocator.allocate) {
      throw std::runtime_error("typed ABI v2 requires runtime output allocator");
    }
    json request = ParseRequest(typed_request->request_json);
    if (request.value("event", "") != "execute") {
      throw std::runtime_error("typed ABI v2 currently supports execute event only");
    }
    FeFrameReentryBallisticStateV1 typed_state_input{};
    std::string typed_state_input_buffer_id;
    const bool used_typed_state_input =
        TryReadTypedBallisticInput(
            typed_request, &typed_state_input, &typed_state_input_buffer_id);
    if (used_typed_state_input) {
      if (!request.contains("payload") || !request.at("payload").is_object()) {
        request["payload"] = json::object();
      }
      json state_current = BallisticStateJsonFromTypedFrame(
          typed_state_input,
          request.value("object_id", "reentry_vehicle"),
          "typed_buffer_input",
          json::object());
      state_current["typed_buffer_input"] =
          json{{"buffer_id", typed_state_input_buffer_id},
               {"schema_id", "reentry.ballistic_state.v1"},
               {"dto_name", "FeFrameReentryBallisticStateV1"}};
      request["payload"]["state.current"] = std::move(state_current);
    }

    const json lifecycle_result = LifecycleResult(handle, request, "execute");
    const FeFrameReentryBallisticStateV1 state_next =
        ExtractStateNextFrame(lifecycle_result);

    const json& node = RequireObject(request, "node");
    const std::string node_id = node.value("node_id", "");
    flightenv::platform::AdapterTypedBufferView allocation_request{};
    allocation_request.node_id = node_id.c_str();
    allocation_request.port_id = "state.next";
    allocation_request.byte_size = sizeof(FeFrameReentryBallisticStateV1);
    allocation_request.dtype = flightenv::platform::AdapterScalarDType::UInt8;
    allocation_request.rank = 1;
    allocation_request.shape[0] = sizeof(FeFrameReentryBallisticStateV1);
    allocation_request.schema_id = "reentry.ballistic_state.v1";
    allocation_request.dto_name = "FeFrameReentryBallisticStateV1";
    allocation_request.layout_id = "reentry.ballistic_state.v1";
    allocation_request.format = "fe_frame_reentry_ballistic_state_v1.binary.v1";

    flightenv::platform::AdapterTypedBufferView allocated{};
    const flightenv::platform::AdapterAbiStatus allocation_status =
        typed_request->allocator.allocate(
            typed_request->allocator.user, &allocation_request, &allocated);
    if (allocation_status != flightenv::platform::AdapterAbiStatus::Ok ||
        allocated.data == nullptr ||
        allocated.byte_size < sizeof(FeFrameReentryBallisticStateV1)) {
      throw std::runtime_error("runtime typed output allocation failed");
    }
    std::memcpy(allocated.data, &state_next, sizeof(FeFrameReentryBallisticStateV1));

    json result = lifecycle_result;
    result["outputs"]["state.next"] = TypedStateNextPlaceholder(result);
    result["adapter_typed_abi_v2"] = true;
    result["adapter_typed_input_count"] = typed_request->input_count;
    result["adapter_typed_state_input_used"] = used_typed_state_input;
    result["adapter_typed_state_input_buffer_id"] = typed_state_input_buffer_id;
    result["adapter_typed_output_count"] = 1;

    json response = Ok(std::move(result));
    typed_result->abi_version = flightenv::platform::kAdapterTypedAbiVersion;
    typed_result->response_json = DuplicateCString(CompactJsonText(response));
    typed_result->outputs = new flightenv::platform::AdapterTypedBufferView[1];
    typed_result->outputs[0] = allocated;
    typed_result->outputs[0].buffer_id =
        DuplicateCString(allocated.buffer_id ? allocated.buffer_id : "");
    typed_result->outputs[0].node_id = nullptr;
    typed_result->outputs[0].port_id = "state.next";
    typed_result->outputs[0].schema_id = "reentry.ballistic_state.v1";
    typed_result->outputs[0].dto_name = "FeFrameReentryBallisticStateV1";
    typed_result->outputs[0].layout_id = "reentry.ballistic_state.v1";
    typed_result->outputs[0].format = "fe_frame_reentry_ballistic_state_v1.binary.v1";
    typed_result->outputs[0].flags =
        flightenv::platform::AdapterTypedBufferFlagRuntimeOwned |
        flightenv::platform::AdapterTypedBufferFlagReadOnly |
        flightenv::platform::AdapterTypedBufferFlagHasShadowArtifact;
    typed_result->output_count = 1;
    return flightenv::platform::AdapterAbiStatus::Ok;
  } catch (const std::exception& ex) {
    if (typed_result != nullptr) {
      typed_result->abi_version = flightenv::platform::kAdapterTypedAbiVersion;
      typed_result->response_json = DuplicateCString(CompactJsonText(AdapterFail(ex.what())));
      typed_result->outputs = nullptr;
      typed_result->output_count = 0;
    }
    return flightenv::platform::AdapterAbiStatus::FatalError;
  }
}

flightenv::platform::AdapterAbiStatus ReleaseTypedResult(
    flightenv::platform::AdapterTypedExecuteResultV2* result) {
  if (result == nullptr) {
    return flightenv::platform::AdapterAbiStatus::Ok;
  }
  delete[] const_cast<char*>(result->response_json);
  if (result->outputs != nullptr) {
    for (std::uint64_t i = 0; i < result->output_count; ++i) {
      delete[] const_cast<char*>(result->outputs[i].buffer_id);
    }
    delete[] result->outputs;
  }
  result->response_json = nullptr;
  result->outputs = nullptr;
  result->output_count = 0;
  return flightenv::platform::AdapterAbiStatus::Ok;
}

#endif  // FLIGHTENV_BALLISTIC_ADAPTER_DLL

#ifndef FLIGHTENV_BALLISTIC_ADAPTER_DLL
json BuildExecuteResult(const json& request) {
  const std::string adapter_id =
      RequireObject(request, "node").value("adapter_id", "");
  if (adapter_id == kRealTrajectoryAdapterId) {
    return ExecuteRealTrajectory(request);
  }
  if (adapter_id == kDbReplayAdapterId) {
    return ExecuteDbReplay(request);
  }
  throw std::runtime_error("unsupported reentry adapter_id: " + adapter_id);
}

json BuildResult(const json& request) {
  const std::string event = request.value("event", "");
  if (event == "execute") {
    return BuildExecuteResult(request);
  }
  if (event == "describe" || event == "resolve" || event == "initialize" ||
      event == "warmup" || event == "snapshot" || event == "flush" ||
      event == "shutdown") {
    return BuildSimpleLifecycleResult(request, event);
  }
  throw std::runtime_error("unsupported adapter event: " + event);
}
int Run(const fs::path& request_path, const fs::path& response_path) {
  try {
    const json request = LoadJson(request_path);
    const json response = {{"schema_version", "flightenv.platform.adapter_response.v1"},
                           {"status", "ok"},
                           {"generated_at_utc", UtcNow()},
                           {"result", BuildResult(request)}};
    WriteJson(response_path, response);
    return 0;
  } catch (const std::exception& ex) {
    const json response = {{"schema_version", "flightenv.platform.adapter_response.v1"},
                           {"status", "failed"},
                           {"generated_at_utc", UtcNow()},
                           {"reason", ex.what()}};
    WriteJson(response_path, response);
    return 0;
  }
}
#endif  // FLIGHTENV_BALLISTIC_ADAPTER_DLL

}  // namespace

#ifdef FLIGHTENV_BALLISTIC_ADAPTER_DLL

extern "C" __declspec(dllexport) int flightenv_adapter_create_v1(void** handle) {
  if (handle == nullptr) {
    return static_cast<int>(flightenv::platform::AdapterAbiStatus::FatalError);
  }
  *handle = new AdapterHandle();
  return static_cast<int>(flightenv::platform::AdapterAbiStatus::Ok);
}

extern "C" __declspec(dllexport) int flightenv_adapter_destroy_v1(void* handle) {
  delete static_cast<AdapterHandle*>(handle);
  return static_cast<int>(flightenv::platform::AdapterAbiStatus::Ok);
}

extern "C" __declspec(dllexport) int flightenv_adapter_describe_v1(
    void* handle,
    const char* request_json,
    char* response_json,
    std::uint64_t* response_json_size) {
  return Call(static_cast<AdapterHandle*>(handle), request_json, response_json,
              response_json_size, "describe");
}

extern "C" __declspec(dllexport) int flightenv_adapter_resolve_v1(
    void* handle,
    const char* request_json,
    char* response_json,
    std::uint64_t* response_json_size) {
  return Call(static_cast<AdapterHandle*>(handle), request_json, response_json,
              response_json_size, "resolve");
}

extern "C" __declspec(dllexport) int flightenv_adapter_initialize_v1(
    void* handle,
    const char* request_json,
    char* response_json,
    std::uint64_t* response_json_size) {
  return Call(static_cast<AdapterHandle*>(handle), request_json, response_json,
              response_json_size, "initialize");
}

extern "C" __declspec(dllexport) int flightenv_adapter_warmup_v1(
    void* handle,
    const char* request_json,
    char* response_json,
    std::uint64_t* response_json_size) {
  return Call(static_cast<AdapterHandle*>(handle), request_json, response_json,
              response_json_size, "warmup");
}

extern "C" __declspec(dllexport) int flightenv_adapter_execute_v1(
    void* handle,
    const char* request_json,
    char* response_json,
    std::uint64_t* response_json_size) {
  return Call(static_cast<AdapterHandle*>(handle), request_json, response_json,
              response_json_size, "execute");
}

extern "C" __declspec(dllexport) flightenv::platform::AdapterAbiStatus
flightenv_adapter_execute_typed_v2(
    void* handle,
    const flightenv::platform::AdapterTypedExecuteRequestV2* request,
    flightenv::platform::AdapterTypedExecuteResultV2* result) {
  return CallTypedExecute(static_cast<AdapterHandle*>(handle), request, result);
}

extern "C" __declspec(dllexport) flightenv::platform::AdapterAbiStatus
flightenv_adapter_release_typed_result_v2(
    void*,
    flightenv::platform::AdapterTypedExecuteResultV2* result) {
  return ReleaseTypedResult(result);
}

extern "C" __declspec(dllexport) int flightenv_adapter_snapshot_v1(
    void* handle,
    const char* request_json,
    char* response_json,
    std::uint64_t* response_json_size) {
  return Call(static_cast<AdapterHandle*>(handle), request_json, response_json,
              response_json_size, "snapshot");
}

extern "C" __declspec(dllexport) int flightenv_adapter_flush_v1(
    void* handle,
    const char* request_json,
    char* response_json,
    std::uint64_t* response_json_size) {
  return Call(static_cast<AdapterHandle*>(handle), request_json, response_json,
              response_json_size, "flush");
}

extern "C" __declspec(dllexport) int flightenv_adapter_shutdown_v1(
    void* handle,
    const char* request_json,
    char* response_json,
    std::uint64_t* response_json_size) {
  return Call(static_cast<AdapterHandle*>(handle), request_json, response_json,
              response_json_size, "shutdown");
}

#else

int main(int argc, char** argv) {
  if (argc != 3) {
    std::cerr << "usage: ReentryBallisticAdapters.exe <request.json> <response.json>\n";
    return 2;
  }
  return Run(fs::path(argv[1]), fs::path(argv[2]));
}

#endif  // FLIGHTENV_BALLISTIC_ADAPTER_DLL
