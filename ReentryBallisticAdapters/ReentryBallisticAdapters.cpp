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

double StateValueOr(const json& state, const char* key, double fallback) {
  if (!state.is_object()) {
    return fallback;
  }
  if (state.contains("values") && state.at("values").is_object()) {
    const json& values = state.at("values");
    if (values.contains(key) && values.at(key).is_number()) {
      return values.at(key).get<double>();
    }
  }
  if (state.contains(key) && state.at(key).is_number()) {
    return state.at(key).get<double>();
  }
  return fallback;
}

const json* FindStatePayloadRecursive(const json& value, int depth = 0) {
  if (depth > 12) {
    return nullptr;
  }
  if (value.is_object()) {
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

double RuntimeDeltaT(const json& request, double fallback) {
  const json& node = RequireObject(request, "node");
  if (node.contains("runtime_time") && node.at("runtime_time").is_object()) {
    const double delta = JsonNumberOr(node.at("runtime_time"), "delta_t_s", fallback);
    if (delta > 0.0 && std::isfinite(delta)) {
      return delta;
    }
  }
  if (node.contains("time_policy") && node.at("time_policy").is_object()) {
    const double delta = JsonNumberOr(node.at("time_policy"), "fixed_dt_s", fallback);
    if (delta > 0.0 && std::isfinite(delta)) {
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

traj::PredictionOptions ReadPredictionOptions(const json& resource,
                                              double delta_t_s) {
  traj::PredictionOptions options;
  const json options_json = resource.value("prediction_options", json::object());
  options.step_s = options_json.value("step_s", options.step_s);
  options.horizon_s = options_json.value("horizon_s", options.horizon_s);
  options.max_samples = options_json.value("max_samples", options.max_samples);
  options.include_descent =
      options_json.value("include_descent", options.include_descent);
  options.model_id = options_json.value("model_id", options.model_id);
  if (delta_t_s > 0.0 && std::isfinite(delta_t_s)) {
    options.step_s = delta_t_s;
    options.horizon_s = std::max(options.horizon_s, delta_t_s);
    options.max_samples = std::max(options.max_samples, 2);
  }
  return options;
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

json SamplesToJson(const traj::PredictionResult& result,
                   const std::string& object_id,
                   std::size_t max_count) {
  json samples = json::array();
  const std::size_t count = std::min(max_count, result.samples.size());
  for (std::size_t i = 0; i < count; ++i) {
    samples.push_back(BallisticStateFromSample(result.samples[i], object_id,
                                               "FlightEnvTrajectory.lib"));
  }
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
  const double delta_t_s = RuntimeDeltaT(request, 0.05);
  traj::PredictionRequest prediction_request;
  prediction_request.initial_state = ReadDefaultInitialState(resource);
  prediction_request.options = ReadPredictionOptions(resource, delta_t_s);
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

  auto predictor = traj::CreateTrajectoryPredictor();
  const traj::PredictionResult prediction_result =
      predictor->Predict(prediction_request);
  if (!prediction_result.ok || prediction_result.samples.empty()) {
    throw std::runtime_error("trajectory prediction failed: " +
                             prediction_result.diagnostic);
  }

  std::size_t selected_index = 0;
  for (std::size_t i = 0; i < prediction_result.samples.size(); ++i) {
    if (prediction_result.samples[i].state.time_s > input_time_s + 1.0e-9) {
      selected_index = i;
      break;
    }
  }
  const traj::TrajectorySample& selected = prediction_result.samples[selected_index];
  const double output_time_s = selected.state.time_s;
  const std::string object_id = request.value("object_id", "reentry_vehicle");
  FeOpReentryBallisticTransitionAtomicV1Input operator_input{};
  operator_input.state_current = typed_input;
  const auto typed_step = reentry_alg::BuildBallisticTransitionStep(
      reentry_alg::BallisticTransitionStepInput{operator_input, delta_t_s},
      BallisticFrameFromSample(selected));
  json state_next = BallisticStateJsonFromTypedFrame(
      typed_step.io.state_next, object_id, "FlightEnvTrajectory.lib",
      TrajectoryStateToJson(selected.state));

  json result = CommonResult(request, "executed");
  result.update(json{{"source", "FlightEnvTrajectory.lib"},
                     {"adapter_backend", "cpp_direct_trajectory_library"},
                     {"model_id", prediction_request.options.model_id},
                     {"legacy_model_id", resource.value("legacy_model_id", "")},
                     {"input_time_s", input_time_s},
                     {"output_time_s", output_time_s},
                     {"delta_t_s", output_time_s - input_time_s},
                     {"requested_delta_t_s", delta_t_s},
                     {"used_previous_state", used_previous_state},
                     {"selected_sample_index", selected_index},
                     {"trajectory_sample_count", prediction_result.samples.size()},
                     {"trajectory_diagnostic", prediction_result.diagnostic},
                     {"typed_transition", TypedTransitionEvidence(typed_step)},
                     {"outputs",
                      json{{"state.next", state_next},
                           {"trajectory.samples",
                            SamplesToJson(prediction_result, object_id, 256)}}}});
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

  const json selected = InterpolateReplaySample(samples, output_time_s);
  const std::string object_id = request.value("object_id", "reentry_vehicle");
  json state_next =
      BallisticStateFromReplaySample(selected, object_id, "database_replay");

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
  prediction_request.options = ReadPredictionOptions(resource, 0.0);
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
  const json* input_state = FindInputState(request);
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

  traj::TrajectoryStepOptions step_options;
  step_options.delta_t_s = RuntimeDeltaT(request, 0.05);
  step_options.max_internal_steps = 200000;
  step_options.stop_at_impact = true;
  const traj::TrajectorySessionSnapshot before_step =
      handle->trajectory_session->Snapshot();
  const double input_time_s = before_step.current_sample.state.time_s;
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
  const auto typed_step = reentry_alg::BuildBallisticTransitionStep(
      reentry_alg::BallisticTransitionStepInput{operator_input,
                                                step_options.delta_t_s},
      BallisticFrameFromSample(step.sample));
  json state_next = BallisticStateJsonFromTypedFrame(
      typed_step.io.state_next, object_id, "FlightEnvTrajectory.session",
      TrajectoryStateToJson(step.sample.state));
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
      {"output_time_s", step.sample.state.time_s},
      {"delta_t_s", step.sample.state.time_s - input_time_s},
      {"requested_delta_t_s", step_options.delta_t_s},
      {"phase_id", step.phase_id},
      {"step_index", step.step_index},
      {"finished", step.finished},
      {"trajectory_diagnostic", step.diagnostic},
      {"typed_transition", TypedTransitionEvidence(typed_step)},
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
