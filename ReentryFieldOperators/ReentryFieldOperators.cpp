#include "FlightEnvPlatform/Adapter/AdapterAbi.hpp"
#include "ReentryFieldOperatorCatalog.hpp"
#include "ReentryFieldOperatorDispatch.hpp"
#include "ReentryFieldTypedInputBridge.hpp"
#include "ReentryFieldOperatorAlgorithms.hpp"

#include <algorithm>
#include <array>
#include <cctype>
#include <cstring>
#include <cstdlib>
#include <chrono>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <functional>
#include <limits>
#include <map>
#include <cmath>
#include <numeric>
#include <optional>
#include <random>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include <nlohmann/json.hpp>

namespace fs = std::filesystem;
using json = nlohmann::json;
namespace field_alg = flightenv::reentry::algorithms;
namespace field_ops = flightenv::reentry::operators;

namespace {

constexpr const char* kBundleAdapterId = field_ops::kBundleAdapterId;

struct FieldSpec {
  std::string field_name;
  std::string model_dir_name;
  std::string contract_id;
  std::string layout_ref;
  std::string basis_resource_id;
  std::string reconstruction_resource_id;
  std::string predictor_model_stem;
  int expected_node_count = 0;
};

struct PodModel {
  FieldSpec spec;
  int node_count = 0;
  int component_count = 0;
  int base_order = 0;
  int fieldnodeset_id = 0;
  fs::path model_dir;
  fs::path meta_path;
  fs::path mean_path;
  fs::path basis_path;
  fs::path node_id_path;
  fs::path nodeset_id_path;
  std::vector<double> mean;
  std::vector<double> basis_row_major;
  std::vector<int> node_ids;
  std::vector<int> nodeset_ids;
};

struct LegacyBpnnModel {
  std::string model_name;
  fs::path nn_path;
  fs::path config_path;
  json config;
  int train_number = 0;
  std::vector<double> input_max;
  std::vector<double> input_min;
  std::vector<double> output_max;
  std::vector<double> output_min;
  std::vector<int> layers;
  std::vector<double> weights_by_layer;
  std::vector<std::size_t> layer_weight_offsets;

  std::size_t input_dim() const {
    return input_max.size();
  }

  std::size_t output_dim() const {
    return output_max.size();
  }
};

struct LegacyModelPackage {
  bool loaded = false;
  fs::path package_root;
  fs::path pod_text_dump_dir;
  fs::path pred_train_model_dir;
  std::map<std::string, PodModel> pod_models;
  std::map<std::string, std::vector<std::string>> predictor_files_by_field;
  std::map<std::string, LegacyBpnnModel> bpnn_models_by_name;
  std::map<std::string, std::string> predictor_model_by_field;
  std::map<std::string, std::string> observation_model_by_field;
};

LegacyModelPackage LoadLegacyModelPackageFromRequest(const json& request);
bool SameModelPackageRoot(const LegacyModelPackage& lhs, const LegacyModelPackage& rhs);
json LegacyPackageSnapshot(const LegacyModelPackage& package);
field_alg::BpnnModelCore BpnnCoreView(const LegacyBpnnModel& model);
field_alg::PodScalarFieldCore PodCoreView(const PodModel& model);

struct FieldBundleContext {
  bool initialized = false;
  int initialize_count = 0;
  int active_handles = 0;
  std::vector<std::string> shared_resource_ids;
  std::map<std::string, std::string> resource_checksums;
  LegacyModelPackage model_package;
  field_alg::LocalParticleFilterSession pf_session;
  std::string rul_run_id;
  double last_remaining_life_s = -1.0;
  std::string damage_session_key;
  std::vector<double> last_damage_values;
  int last_damage_loop_iteration = -1;
  std::string ablation_session_key;
  std::vector<double> last_ablation_values;
  int last_ablation_loop_iteration = -1;

  json EnsureInitialized(const json& request) {
    ++active_handles;
    LegacyModelPackage discovered_package = LoadLegacyModelPackageFromRequest(request);
    if (!initialized) {
      initialized = true;
      ++initialize_count;
    }
    if (!model_package.loaded || !SameModelPackageRoot(model_package, discovered_package)) {
      model_package = std::move(discovered_package);
    }
    const json locks = request.value("resource_locks", json::object());
    for (auto it = locks.begin(); it != locks.end(); ++it) {
      if (std::find(shared_resource_ids.begin(), shared_resource_ids.end(), it.key()) ==
          shared_resource_ids.end()) {
        shared_resource_ids.push_back(it.key());
      }
      resource_checksums[it.key()] =
          it.value().value("checksum", std::string());
    }
    std::sort(shared_resource_ids.begin(), shared_resource_ids.end());
    return SnapshotLocked();
  }

  void ReleaseHandle() {
    if (active_handles > 0) {
      --active_handles;
    }
  }

  json Snapshot() {
    return SnapshotLocked();
  }

  json SnapshotLocked() const {
    return json{{"bundle_id", "reentry.field_operators.bundle.v1"},
                {"initialized", initialized},
                {"initialize_count", initialize_count},
                {"active_handles", active_handles},
                {"shared_resource_ids", shared_resource_ids},
                {"resource_checksums", resource_checksums},
                {"pf_session",
                 {{"initialized", pf_session.initialized()},
                  {"step_index", pf_session.step_index()}}},
                {"remaining_life_session",
                 {{"run_id", rul_run_id},
                  {"last_remaining_life_s", last_remaining_life_s}}},
                {"accumulation_sessions",
                 {{"damage",
                   {{"session_key", damage_session_key},
                    {"last_loop_iteration", last_damage_loop_iteration},
                    {"value_count", last_damage_values.size()}}},
                  {"ablation",
                   {{"session_key", ablation_session_key},
                    {"last_loop_iteration", last_ablation_loop_iteration},
                    {"value_count", last_ablation_values.size()}}}}},
                {"model_package", LegacyPackageSnapshot(model_package)}};
  }
};

FieldBundleContext g_bundle_context;

struct AdapterHandle {
  std::string adapter_id;
  std::string operator_id;
  std::vector<std::string> locked_resource_ids;
  std::map<std::string, int> counters;
  bool initialized = false;
};

using TypedInputContext = flightenv::reentry::adapter::TypedInputContext;
using field_ops::PredictionResult;

json LifecycleResult(AdapterHandle* handle,
                     const json& request,
                     const std::string& event,
                     const TypedInputContext* typed_inputs = nullptr);

std::string UtcNow() {
  const auto now = std::chrono::system_clock::now();
  const std::time_t t = std::chrono::system_clock::to_time_t(now);
  std::tm utc {};
  gmtime_s(&utc, &t);
  std::ostringstream os;
  os << std::put_time(&utc, "%Y-%m-%dT%H:%M:%SZ");
  return os.str();
}

std::uint64_t DigestValue(const json& value) {
  const std::string text = value.dump(-1, ' ', false, json::error_handler_t::replace);
  std::uint64_t hash = 1469598103934665603ULL;
  for (const unsigned char c : text) {
    hash ^= c;
    hash *= 1099511628211ULL;
  }
  return hash;
}

std::string Digest64(const json& value) {
  std::ostringstream os;
  os << "fnv64:" << std::hex << std::setw(16) << std::setfill('0')
     << DigestValue(value);
  return os.str();
}

json Ok(json result) {
  if (!result.contains("generated_at_utc")) {
    result["generated_at_utc"] = UtcNow();
  }
  return json{{"status", "ok"}, {"result", std::move(result)}};
}

json Fail(const std::string& reason) {
  return json{{"status", "failed"}, {"reason", reason}};
}

int WriteResponse(const json& response, char* buffer, std::uint64_t* size) {
  if (size == nullptr) {
    return static_cast<int>(flightenv::platform::AdapterAbiStatus::FatalError);
  }
  const std::string text = response.dump(-1, ' ', false, json::error_handler_t::replace);
  const std::uint64_t required = static_cast<std::uint64_t>(text.size());
  if (buffer == nullptr || *size <= required) {
    *size = required;
    return static_cast<int>(flightenv::platform::AdapterAbiStatus::BufferTooSmall);
  }
  std::copy(text.begin(), text.end(), buffer);
  buffer[required] = '\0';
  *size = required;
  return static_cast<int>(flightenv::platform::AdapterAbiStatus::Ok);
}

char* DuplicateCString(const std::string& text) {
  char* out = new char[text.size() + 1];
  std::memcpy(out, text.c_str(), text.size() + 1);
  return out;
}

std::string CompactJsonText(const json& value) {
  return value.dump(-1, ' ', false, json::error_handler_t::replace);
}

FeStringRef StringLiteralRef(const char* text) {
  return FeStringRef{text, static_cast<std::uint64_t>(std::strlen(text))};
}

json ParseRequest(const char* request_json) {
  if (request_json == nullptr || request_json[0] == '\0') {
    return json::object();
  }
  return json::parse(request_json);
}

std::string NodeString(const json& request, const char* key, const std::string& fallback = "") {
  if (!request.contains("node") || !request.at("node").is_object()) {
    return fallback;
  }
  return request.at("node").value(key, fallback);
}

std::vector<std::string> ResourceRefs(const json& request) {
  std::vector<std::string> ids;
  if (!request.contains("node") || !request.at("node").is_object()) {
    return ids;
  }
  const json refs = request.at("node").value("resource_refs", json::array());
  if (!refs.is_array()) {
    return ids;
  }
  for (const json& ref : refs) {
    if (ref.is_string()) {
      ids.push_back(ref.get<std::string>());
    }
  }
  return ids;
}

void EnsureResourcesLocked(const json& request, const std::vector<std::string>& refs) {
  const json locks = request.value("resource_locks", json::object());
  for (const std::string& ref : refs) {
    if (!locks.contains(ref)) {
      throw std::runtime_error("resource is not locked: " + ref);
    }
  }
}

double NumberOr(const json& value, const std::string& key, double fallback) {
  if (value.is_object() && value.contains(key) && value.at(key).is_number()) {
    return value.at(key).get<double>();
  }
  return fallback;
}

double FindNumberRecursive(const json& value, const std::vector<std::string>& keys, int depth = 0) {
  if (depth > 12) {
    return 0.0;
  }
  if (value.is_object()) {
    for (const std::string& key : keys) {
      if (value.contains(key) && value.at(key).is_number()) {
        return value.at(key).get<double>();
      }
    }
    if (value.contains("values") && value.at("values").is_object()) {
      for (const std::string& key : keys) {
        if (value.at("values").contains(key) && value.at("values").at(key).is_number()) {
          return value.at("values").at(key).get<double>();
        }
      }
    }
    for (auto it = value.begin(); it != value.end(); ++it) {
      const double found = FindNumberRecursive(it.value(), keys, depth + 1);
      if (found != 0.0) {
        return found;
      }
    }
  } else if (value.is_array()) {
    for (const json& item : value) {
      const double found = FindNumberRecursive(item, keys, depth + 1);
      if (found != 0.0) {
        return found;
      }
    }
  }
  return 0.0;
}

double FindNumberOr(const json& value,
                    const std::vector<std::string>& keys,
                    double fallback) {
  const double found = FindNumberRecursive(value, keys);
  return found == 0.0 ? fallback : found;
}

std::optional<double> FindOptionalNumberRecursive(const json& value,
                                                  const std::vector<std::string>& keys,
                                                  int depth = 0) {
  if (depth > 12) {
    return std::nullopt;
  }
  if (value.is_object()) {
    for (const std::string& key : keys) {
      if (value.contains(key) && value.at(key).is_number()) {
        return value.at(key).get<double>();
      }
    }
    if (value.contains("values") && value.at("values").is_object()) {
      for (const std::string& key : keys) {
        if (value.at("values").contains(key) && value.at("values").at(key).is_number()) {
          return value.at("values").at(key).get<double>();
        }
      }
    }
    for (auto it = value.begin(); it != value.end(); ++it) {
      if (auto found = FindOptionalNumberRecursive(it.value(), keys, depth + 1)) {
        return found;
      }
    }
  } else if (value.is_array()) {
    for (const json& item : value) {
      if (auto found = FindOptionalNumberRecursive(item, keys, depth + 1)) {
        return found;
      }
    }
  }
  return std::nullopt;
}

std::vector<double> FindCoefficientsRecursive(const json& value,
                                              const std::vector<std::string>& port_names,
                                              int depth = 0) {
  if (depth > 12) {
    return {};
  }
  if (value.is_object()) {
    for (const std::string& port : port_names) {
      if (value.contains(port)) {
        const json& state = value.at(port);
        if (state.is_object() && state.contains("coefficients") &&
            state.at("coefficients").is_array()) {
          return state.at("coefficients").get<std::vector<double>>();
        }
        if (state.is_array()) {
          bool all_numbers = true;
          for (const json& item : state) {
            all_numbers = all_numbers && item.is_number();
          }
          if (all_numbers) {
            return state.get<std::vector<double>>();
          }
        }
      }
    }
    if (value.contains("outputs") && value.at("outputs").is_object()) {
      if (auto found = FindCoefficientsRecursive(value.at("outputs"), port_names, depth + 1);
          !found.empty()) {
        return found;
      }
    }
    if (value.contains("coefficients") && value.at("coefficients").is_array()) {
      return value.at("coefficients").get<std::vector<double>>();
    }
    for (auto it = value.begin(); it != value.end(); ++it) {
      if (auto found = FindCoefficientsRecursive(it.value(), port_names, depth + 1);
          !found.empty()) {
        return found;
      }
    }
  } else if (value.is_array()) {
    for (const json& item : value) {
      if (auto found = FindCoefficientsRecursive(item, port_names, depth + 1);
          !found.empty()) {
        return found;
      }
    }
  }
  return {};
}

std::vector<double> JsonNumberArray(const json& value) {
  if (!value.is_array()) {
    return {};
  }
  std::vector<double> numbers;
  numbers.reserve(value.size());
  for (const json& item : value) {
    if (!item.is_number()) {
      return {};
    }
    numbers.push_back(item.get<double>());
  }
  return numbers;
}

bool FieldNameMatches(const json& value, const std::string& field_name) {
  if (!value.is_object() || !value.contains("field_name") || !value.at("field_name").is_string()) {
    return true;
  }
  return value.at("field_name").get<std::string>() == field_name;
}

std::vector<double> CoefficientsFromFieldValue(const json& value,
                                               const std::string& field_name) {
  if (auto numbers = JsonNumberArray(value); !numbers.empty()) {
    return numbers;
  }
  if (!value.is_object()) {
    return {};
  }

  const std::string component_key = field_name + "_coefficients";
  if (value.contains(component_key)) {
    if (auto numbers = JsonNumberArray(value.at(component_key)); !numbers.empty()) {
      return numbers;
    }
  }
  if (value.contains("components") && value.at("components").is_object() &&
      value.at("components").contains(component_key)) {
    if (auto numbers = JsonNumberArray(value.at("components").at(component_key)); !numbers.empty()) {
      return numbers;
    }
  }
  if (value.contains("coefficients") && FieldNameMatches(value, field_name)) {
    if (auto numbers = JsonNumberArray(value.at("coefficients")); !numbers.empty()) {
      return numbers;
    }
  }
  return {};
}

std::vector<double> FindCoefficientsForFieldRecursive(const json& value,
                                                      const std::string& field_name,
                                                      const std::vector<std::string>& port_names,
                                                      int depth = 0) {
  if (depth > 12) {
    return {};
  }
  if (value.is_object()) {
    for (const std::string& port : port_names) {
      if (value.contains(port)) {
        if (auto found = CoefficientsFromFieldValue(value.at(port), field_name); !found.empty()) {
          return found;
        }
      }
    }
    if (value.contains("outputs") && value.at("outputs").is_object()) {
      if (auto found = FindCoefficientsForFieldRecursive(
              value.at("outputs"), field_name, port_names, depth + 1);
          !found.empty()) {
        return found;
      }
    }
    if (auto found = CoefficientsFromFieldValue(value, field_name); !found.empty()) {
      return found;
    }
    for (auto it = value.begin(); it != value.end(); ++it) {
      if (auto found = FindCoefficientsForFieldRecursive(
              it.value(), field_name, port_names, depth + 1);
          !found.empty()) {
        return found;
      }
    }
  } else if (value.is_array()) {
    for (const json& item : value) {
      if (auto found = FindCoefficientsForFieldRecursive(
              item, field_name, port_names, depth + 1);
          !found.empty()) {
        return found;
      }
    }
  }
  return {};
}

const json* FindValueByKeyRecursive(const json& value,
                                    const std::string& key,
                                    int depth = 0) {
  if (depth > 12) {
    return nullptr;
  }
  if (value.is_object()) {
    if (value.contains(key)) {
      return &value.at(key);
    }
    for (auto it = value.begin(); it != value.end(); ++it) {
      if (const json* found = FindValueByKeyRecursive(it.value(), key, depth + 1)) {
        return found;
      }
    }
  } else if (value.is_array()) {
    for (const json& item : value) {
      if (const json* found = FindValueByKeyRecursive(item, key, depth + 1)) {
        return found;
      }
    }
  }
  return nullptr;
}

std::vector<double> FindCoefficientsInCurrentDependencies(const json& upstream,
                                                          const std::vector<std::string>& port_names,
                                                          std::string* source_key) {
  if (!upstream.is_object()) {
    return {};
  }
  for (auto it = upstream.begin(); it != upstream.end(); ++it) {
    const std::string key = it.key();
    if (key.rfind("__", 0) == 0 || key == "external_observation") {
      continue;
    }
    if (auto found = FindCoefficientsRecursive(it.value(), port_names); !found.empty()) {
      if (source_key != nullptr) {
        *source_key = key;
      }
      return found;
    }
  }
  return {};
}

std::vector<double> FindCoefficientsForFieldInCurrentDependencies(
    const json& upstream,
    const std::string& field_name,
    const std::vector<std::string>& port_names,
    std::string* source_key) {
  if (!upstream.is_object()) {
    return {};
  }
  for (auto it = upstream.begin(); it != upstream.end(); ++it) {
    const std::string key = it.key();
    if (key.rfind("__", 0) == 0 || key == "external_observation") {
      continue;
    }
    if (auto found = FindCoefficientsForFieldRecursive(it.value(), field_name, port_names);
        !found.empty()) {
      if (source_key != nullptr) {
        *source_key = key;
      }
      return found;
    }
  }
  return {};
}

const std::vector<FieldSpec>& FieldSpecs() {
  static const std::vector<FieldSpec> specs = {
      {"pressure",
       "model_0",
       "reentry.aero_pressure_field.v1",
       "mesh.shell.surface",
       "basis.aero_pressure",
       "model.reconstruction.aero_pressure",
       "predP",
       9006},
      {"heatflux",
       "model_1",
       "reentry.aero_heatflux_field.v1",
       "mesh.shell.surface",
       "basis.aero_heatflux",
       "model.reconstruction.aero_heatflux",
       "predK",
       9006},
      {"strain",
       "model_2",
       "reentry.structure_strain_field.v1",
       "mesh.structure.full",
       "basis.structure_strain",
       "model.reconstruction.structure_strain",
       "predST",
       24385},
      {"temperature",
       "model_3",
       "reentry.structure_temperature_field.v1",
       "mesh.structure.full",
       "basis.structure_temperature",
       "model.reconstruction.structure_temperature",
       "predST",
       24385}};
  return specs;
}

const FieldSpec& FieldSpecForName(const std::string& field_name) {
  for (const FieldSpec& spec : FieldSpecs()) {
    if (spec.field_name == field_name) {
      return spec;
    }
  }
  throw std::runtime_error("unsupported field name: " + field_name);
}

std::string UnitForField(const std::string& field_name) {
  if (field_name == "pressure") {
    return "Pa";
  }
  if (field_name == "heatflux") {
    return "W/m2";
  }
  if (field_name == "strain") {
    return "Pa";
  }
  if (field_name == "temperature") {
    return "K";
  }
  if (field_name == "damage" || field_name == "ablation") {
    return "ratio";
  }
  if (field_name == "rul" || field_name == "remaining_life") {
    return "s";
  }
  return "";
}

std::string ComponentIdForLayout(const std::string& layout_ref) {
  if (layout_ref.find("shell") != std::string::npos) {
    return "shell";
  }
  if (layout_ref.find("structure") != std::string::npos) {
    return "structure";
  }
  return "";
}

std::string PathText(const fs::path& path) {
  std::string text = path.generic_string();
  constexpr const char* generic_long_drive_prefix = "//?/";
  if (text.rfind(generic_long_drive_prefix, 0) == 0 && text.size() > 6 &&
      std::isalpha(static_cast<unsigned char>(text[4])) && text[5] == ':') {
    text = text.substr(4);
  }
  return text;
}

fs::path WorkspaceRootFromCurrentPath() {
  fs::path current = fs::current_path();
  for (fs::path cursor = current; !cursor.empty(); cursor = cursor.parent_path()) {
    if (fs::exists(cursor / "flightenv-platform-pdk") &&
        fs::exists(cursor / "flightenv-reentry-operators")) {
      return cursor;
    }
    if (fs::exists(cursor / "_deps") && fs::exists(cursor / "flightenv-object-reentry-vehicle")) {
      return cursor;
    }
    if (cursor == cursor.parent_path()) {
      break;
    }
  }
  return current;
}

void CollectStringValues(const json& value, std::vector<std::string>& values, int depth = 0) {
  if (depth > 16) {
    return;
  }
  if (value.is_string()) {
    values.push_back(value.get<std::string>());
    return;
  }
  if (value.is_object()) {
    for (auto it = value.begin(); it != value.end(); ++it) {
      CollectStringValues(it.value(), values, depth + 1);
    }
    return;
  }
  if (value.is_array()) {
    for (const json& item : value) {
      CollectStringValues(item, values, depth + 1);
    }
  }
}

std::string ReplaceAll(std::string text,
                       const std::string& needle,
                       const std::string& replacement) {
  std::size_t pos = 0;
  while ((pos = text.find(needle, pos)) != std::string::npos) {
    text.replace(pos, needle.size(), replacement);
    pos += replacement.size();
  }
  return text;
}

std::optional<fs::path> LocalPathFromString(const std::string& raw_text,
                                           const fs::path& workspace_root) {
  if (raw_text.empty()) {
    return std::nullopt;
  }
  std::string text = raw_text;
  text = ReplaceAll(text, "{workspace_root}", workspace_root.string());
  text = ReplaceAll(text, "${workspace_root}", workspace_root.string());
  constexpr const char* file_prefix = "file://";
  if (text.rfind(file_prefix, 0) == 0) {
    text = text.substr(std::string(file_prefix).size());
  }
  constexpr const char* generic_long_drive_prefix = "//?/";
  if (text.rfind(generic_long_drive_prefix, 0) == 0 && text.size() > 6 &&
      std::isalpha(static_cast<unsigned char>(text[4])) && text[5] == ':') {
    text = text.substr(4);
  }
  constexpr const char* win_long_drive_prefix = R"(\\?\)";
  if (text.rfind(win_long_drive_prefix, 0) == 0 && text.size() > 6 &&
      std::isalpha(static_cast<unsigned char>(text[4])) && text[5] == ':') {
    text = text.substr(4);
  }
  if (text.rfind("catalog://", 0) == 0 || text.rfind("object://", 0) == 0) {
    return std::nullopt;
  }
  const bool looks_like_path =
      text.find('\\') != std::string::npos || text.find('/') != std::string::npos ||
      text.find(':') != std::string::npos || text.find(".json") != std::string::npos ||
      text.find("pod_text_dump") != std::string::npos ||
      text.find("pred_train_model") != std::string::npos;
  if (!looks_like_path) {
    return std::nullopt;
  }
  fs::path path(text);
  if (path.is_relative()) {
    path = workspace_root / path;
  }
  try {
    return fs::weakly_canonical(path);
  } catch (const std::exception&) {
    return fs::absolute(path).lexically_normal();
  }
}

fs::path WindowsLongPath(const fs::path& path) {
#ifdef _WIN32
  const fs::path absolute = fs::absolute(path).lexically_normal();
  const std::wstring wide = absolute.wstring();
  if (wide.rfind(LR"(\\?\)", 0) == 0) {
    return absolute;
  }
  if (wide.rfind(LR"(\\)", 0) == 0) {
    return fs::path(LR"(\\?\UNC\)" + wide.substr(2));
  }
  return fs::path(LR"(\\?\)" + wide);
#else
  return path;
#endif
}

struct ModelPackageDirs {
  fs::path package_root;
  fs::path pod_text_dump_dir;
  fs::path pred_train_model_dir;
};

std::optional<ModelPackageDirs> TryResolveModelPackageDirs(const fs::path& candidate) {
  if (candidate.empty() || !fs::exists(candidate)) {
    return std::nullopt;
  }
  const fs::path path = fs::weakly_canonical(candidate);
  auto make_if_valid = [](const fs::path& root,
                          const fs::path& pod_dir,
                          const fs::path& pred_dir) -> std::optional<ModelPackageDirs> {
    if (fs::exists(pod_dir) && fs::is_directory(pod_dir) &&
        fs::exists(pred_dir) && fs::is_directory(pred_dir)) {
      return ModelPackageDirs{fs::weakly_canonical(root),
                              fs::weakly_canonical(pod_dir),
                              fs::weakly_canonical(pred_dir)};
    }
    return std::nullopt;
  };

  if (fs::is_directory(path)) {
    if (auto resolved = make_if_valid(path, path / "legacy_model" / "pod_text_dump",
                                      path / "legacy_model" / "pred_train_model")) {
      return resolved;
    }
    if (auto resolved = make_if_valid(path, path / "pod_text_dump", path / "pred_train_model")) {
      return resolved;
    }
    if (path.filename() == "legacy_model") {
      if (auto resolved = make_if_valid(path.parent_path(), path / "pod_text_dump",
                                        path / "pred_train_model")) {
        return resolved;
      }
    }
    if (path.filename() == "pod_text_dump") {
      if (auto resolved = make_if_valid(path.parent_path(), path,
                                        path.parent_path() / "pred_train_model")) {
        return resolved;
      }
      if (path.parent_path().filename() == "legacy_model") {
        if (auto resolved = make_if_valid(path.parent_path().parent_path(), path,
                                          path.parent_path() / "pred_train_model")) {
          return resolved;
        }
      }
    }
    if (path.filename() == "pred_train_model") {
      if (auto resolved = make_if_valid(path.parent_path(),
                                        path.parent_path() / "pod_text_dump", path)) {
        return resolved;
      }
      if (path.parent_path().filename() == "legacy_model") {
        if (auto resolved = make_if_valid(path.parent_path().parent_path(),
                                          path.parent_path() / "pod_text_dump", path)) {
          return resolved;
        }
      }
    }
  }
  return std::nullopt;
}

std::vector<fs::path> ModelPackageCandidates(const json& request) {
  const fs::path workspace_root = WorkspaceRootFromCurrentPath();
  std::vector<fs::path> candidates;
  std::set<std::string> seen;
  auto add_candidate = [&](const fs::path& path) {
    if (path.empty()) {
      return;
    }
    const fs::path normalized = fs::weakly_canonical(path);
    const std::string key = normalized.string();
    if (seen.insert(key).second) {
      candidates.push_back(normalized);
    }
  };

  const char* env_names[] = {"FLIGHTENV_REENTRY_MODEL_PACKAGE_ROOT",
                             "FLIGHTENV_REENTRY_LEGACY_MODEL_ROOT",
                             "FLIGHTENV_FIELD_MODEL_PACKAGE_ROOT"};
  for (const char* env_name : env_names) {
    if (const char* value = std::getenv(env_name)) {
      if (auto path = LocalPathFromString(value, workspace_root)) {
        add_candidate(*path);
      }
    }
  }

  std::vector<std::string> request_strings;
  CollectStringValues(request, request_strings);
  for (const std::string& value : request_strings) {
    if (auto path = LocalPathFromString(value, workspace_root)) {
      add_candidate(*path);
    }
  }

  const fs::path trained_package_parent =
      workspace_root / "_local_artifacts" / "flightenv-runtime-private" /
      "original_cfg_field_training_check";
  if (fs::exists(trained_package_parent) && fs::is_directory(trained_package_parent)) {
    for (const fs::directory_entry& entry : fs::directory_iterator(trained_package_parent)) {
      if (entry.is_directory()) {
        add_candidate(entry.path());
      }
    }
  }
  add_candidate(workspace_root / "_deps" / "example");
  return candidates;
}

ModelPackageDirs ResolveModelPackageDirs(const json& request) {
  const std::vector<fs::path> candidates = ModelPackageCandidates(request);
  for (const fs::path& candidate : candidates) {
    if (auto resolved = TryResolveModelPackageDirs(candidate)) {
      return *resolved;
    }
  }
  throw std::runtime_error(
      "legacy field model package not found: expected pod_text_dump and pred_train_model");
}

std::vector<double> ReadDoubleCsv(const fs::path& path) {
  std::ifstream in(path);
  if (!in) {
    throw std::runtime_error("failed to read csv: " + path.string());
  }
  std::vector<double> values;
  std::string line;
  while (std::getline(in, line)) {
    for (char& ch : line) {
      if (ch == ',' || ch == ';' || ch == '\t') {
        ch = ' ';
      }
    }
    std::istringstream row(line);
    std::string token;
    while (row >> token) {
      values.push_back(std::stod(token));
    }
  }
  return values;
}

std::vector<int> ReadOptionalIntCsv(const fs::path& path) {
  if (!fs::exists(path)) {
    return {};
  }
  const std::vector<double> values = ReadDoubleCsv(path);
  std::vector<int> ints;
  ints.reserve(values.size());
  for (const double value : values) {
    ints.push_back(static_cast<int>(value));
  }
  return ints;
}

json ReadJsonFile(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("failed to read json: " + path.string());
  }
  json value;
  in >> value;
  return value;
}

std::string ReadTextFile(const fs::path& path) {
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw std::runtime_error("failed to read text file: " + path.string());
  }
  std::ostringstream ss;
  ss << in.rdbuf();
  return ss.str();
}

std::string Trim(std::string text) {
  auto not_space = [](unsigned char c) { return !std::isspace(c); };
  text.erase(text.begin(), std::find_if(text.begin(), text.end(), not_space));
  text.erase(std::find_if(text.rbegin(), text.rend(), not_space).base(), text.end());
  return text;
}

std::string ConfigSection(const std::string& text, const std::string& marker) {
  const std::size_t marker_pos = text.find(marker);
  if (marker_pos == std::string::npos) {
    throw std::runtime_error("BPNN config section missing: " + marker);
  }
  std::size_t start = marker_pos + marker.size();
  while (start < text.size() && (text[start] == '\r' || text[start] == '\n')) {
    ++start;
  }
  std::size_t end = std::string::npos;
  const std::vector<std::string> markers = {
      "[CONFIG]", "[INPUT_MIN]", "[INPUT_MAX]", "[OUTPUT_MIN]", "[OUTPUT_MAX]",
      "[TRAIN_NUMBER]"};
  for (const std::string& next_marker : markers) {
    const std::size_t pos = text.find(next_marker, start);
    if (pos != std::string::npos && pos < end) {
      end = pos;
    }
  }
  return Trim(text.substr(start, end == std::string::npos ? end : end - start));
}

std::vector<double> ParseDoubleList(const std::string& text) {
  std::istringstream in(text);
  std::vector<double> values;
  std::string token;
  while (in >> token) {
    values.push_back(std::stod(token));
  }
  return values;
}

LegacyBpnnModel LoadLegacyBpnnModel(const fs::path& pred_dir, const std::string& model_name) {
  LegacyBpnnModel model;
  model.model_name = model_name;
  model.nn_path = fs::weakly_canonical(pred_dir / (model_name + ".nn"));
  model.config_path = fs::weakly_canonical(pred_dir / (model_name + ".config"));
  const std::string config_text = ReadTextFile(model.config_path);

  model.config = json::parse(ConfigSection(config_text, "[CONFIG]"));
  // Keep the legacy loader semantics exactly: saveCombinedData writes max values
  // under INPUT_MIN/OUTPUT_MIN and min values under INPUT_MAX/OUTPUT_MAX.
  model.input_max = ParseDoubleList(ConfigSection(config_text, "[INPUT_MIN]"));
  model.input_min = ParseDoubleList(ConfigSection(config_text, "[INPUT_MAX]"));
  model.output_max = ParseDoubleList(ConfigSection(config_text, "[OUTPUT_MIN]"));
  model.output_min = ParseDoubleList(ConfigSection(config_text, "[OUTPUT_MAX]"));
  const std::vector<double> train_numbers = ParseDoubleList(ConfigSection(config_text, "[TRAIN_NUMBER]"));
  if (train_numbers.empty()) {
    throw std::runtime_error("BPNN config missing train number: " + model.config_path.string());
  }
  model.train_number = static_cast<int>(train_numbers.front());
  if (model.input_max.empty() || model.input_max.size() != model.input_min.size()) {
    throw std::runtime_error("BPNN input normalization stats mismatch: " + model.config_path.string());
  }
  if (model.output_max.empty() || model.output_max.size() != model.output_min.size()) {
    throw std::runtime_error("BPNN output normalization stats mismatch: " + model.config_path.string());
  }

  std::ifstream nn(model.nn_path, std::ios::binary);
  if (!nn) {
    throw std::runtime_error("failed to read BPNN network: " + model.nn_path.string());
  }
  int layer_count = 0;
  nn >> layer_count;
  if (layer_count < 2) {
    throw std::runtime_error("invalid BPNN layer count: " + model.nn_path.string());
  }
  model.layers.resize(static_cast<std::size_t>(layer_count));
  for (int i = 0; i < layer_count; ++i) {
    nn >> model.layers[static_cast<std::size_t>(i)];
  }
  int node_count = 0;
  int link_count = 0;
  nn >> node_count >> link_count;
  for (int i = 0; i < node_count; ++i) {
    int id = 0;
    double lr = 0.0;
    double mt = 0.0;
    double value = 0.0;
    double error = 0.0;
    nn >> id >> lr >> mt >> value >> error;
  }
  model.weights_by_layer.reserve(static_cast<std::size_t>(link_count));
  for (int i = 0; i < link_count; ++i) {
    int id = 0;
    int in_node_id = 0;
    int out_node_id = 0;
    double weight = 0.0;
    double delta = 0.0;
    nn >> id >> weight >> delta >> in_node_id >> out_node_id;
    model.weights_by_layer.push_back(weight);
  }
  if (!nn.good() && !nn.eof()) {
    throw std::runtime_error("failed while parsing BPNN network: " + model.nn_path.string());
  }
  std::size_t expected_links = 0;
  model.layer_weight_offsets.clear();
  for (std::size_t layer = 0; layer + 1 < model.layers.size(); ++layer) {
    model.layer_weight_offsets.push_back(expected_links);
    expected_links += static_cast<std::size_t>(model.layers[layer] * model.layers[layer + 1]);
  }
  if (model.weights_by_layer.size() != expected_links) {
    std::ostringstream os;
    os << "BPNN link count mismatch for " << model_name << ": expected "
       << expected_links << ", actual " << model.weights_by_layer.size();
    throw std::runtime_error(os.str());
  }
  if (static_cast<std::size_t>(model.layers.front()) != model.input_dim() ||
      static_cast<std::size_t>(model.layers.back()) != model.output_dim()) {
    std::ostringstream os;
    os << "BPNN dimension mismatch for " << model_name << ": layers input/output="
       << model.layers.front() << "/" << model.layers.back()
       << ", config input/output=" << model.input_dim() << "/" << model.output_dim();
    throw std::runtime_error(os.str());
  }
  return model;
}

std::vector<double> PredictWithBpnn(const LegacyBpnnModel& model,
                                    const std::vector<double>& input) {
  return field_alg::RunBpnnTyped(BpnnCoreView(model), input);
}

json BpnnEvidence(const LegacyBpnnModel& model) {
  json traj_features = json::array();
  if (model.config.contains("traj_features")) {
    traj_features = model.config.at("traj_features");
  }
  return json{{"model_name", model.model_name},
              {"nn_path", PathText(model.nn_path)},
              {"config_path", PathText(model.config_path)},
              {"input_dim", model.input_dim()},
              {"output_dim", model.output_dim()},
              {"layers", model.layers},
              {"train_number", model.train_number},
              {"traj_features", traj_features}};
}

std::vector<std::string> PredictorFilesForField(const fs::path& pred_dir,
                                                const FieldSpec& spec) {
  std::vector<std::string> required = {spec.predictor_model_stem + ".config",
                                       spec.predictor_model_stem + ".nn"};
  if (spec.field_name == "pressure") {
    required.push_back("obs_0.config");
    required.push_back("obs_0.nn");
  } else if (spec.field_name == "heatflux") {
    required.push_back("obs_1.config");
    required.push_back("obs_1.nn");
  } else if (spec.field_name == "strain") {
    required.push_back("obs_2.config");
    required.push_back("obs_2.nn");
  } else if (spec.field_name == "temperature") {
    required.push_back("obs_3.config");
    required.push_back("obs_3.nn");
  }

  std::vector<std::string> files;
  std::vector<std::string> missing;
  for (const std::string& name : required) {
    const fs::path file = pred_dir / name;
    if (fs::exists(file) && fs::is_regular_file(file)) {
      files.push_back(PathText(fs::weakly_canonical(file)));
    } else {
      missing.push_back(name);
    }
  }
  if (!missing.empty()) {
    std::ostringstream os;
    os << "pred_train_model missing required files for " << spec.field_name << ": ";
    for (std::size_t i = 0; i < missing.size(); ++i) {
      if (i != 0) {
        os << ", ";
      }
      os << missing[i];
    }
    throw std::runtime_error(os.str());
  }
  return files;
}

PodModel LoadPodModel(const ModelPackageDirs& dirs, const FieldSpec& spec) {
  PodModel model;
  model.spec = spec;
  model.model_dir = dirs.pod_text_dump_dir / spec.model_dir_name;
  model.meta_path = model.model_dir / "pod_meta.json";
  model.mean_path = model.model_dir / "mean.csv";
  model.basis_path = model.model_dir / "basis_comp_0.csv";
  model.node_id_path = model.model_dir / "node_id.csv";
  model.nodeset_id_path = model.model_dir / "nodeset_id.csv";
  if (!fs::exists(model.model_dir) || !fs::is_directory(model.model_dir)) {
    throw std::runtime_error("POD model directory not found: " + model.model_dir.string());
  }

  const json meta = ReadJsonFile(model.meta_path);
  model.node_count = meta.value("N1", 0);
  model.component_count = meta.value("N_F", 0);
  model.base_order = meta.value("base_order", 0);
  model.fieldnodeset_id = meta.value("fieldnodeset_id", 0);
  if (model.node_count != spec.expected_node_count) {
    std::ostringstream os;
    os << "POD node count mismatch for " << spec.field_name << ": expected "
       << spec.expected_node_count << ", actual " << model.node_count;
    throw std::runtime_error(os.str());
  }
  if (model.component_count != 1) {
    throw std::runtime_error("only scalar POD fields are supported by ReentryFieldOperators.dll");
  }
  if (model.base_order <= 0) {
    throw std::runtime_error("invalid POD base_order for " + spec.field_name);
  }

  model.mean = ReadDoubleCsv(model.mean_path);
  model.basis_row_major = ReadDoubleCsv(model.basis_path);
  model.node_ids = ReadOptionalIntCsv(model.node_id_path);
  model.nodeset_ids = ReadOptionalIntCsv(model.nodeset_id_path);

  const std::size_t expected_mean =
      static_cast<std::size_t>(model.node_count * model.component_count);
  const std::size_t expected_basis =
      static_cast<std::size_t>(model.node_count * model.base_order);
  if (model.mean.size() != expected_mean) {
    std::ostringstream os;
    os << "POD mean size mismatch for " << spec.field_name << ": expected "
       << expected_mean << ", actual " << model.mean.size();
    throw std::runtime_error(os.str());
  }
  if (model.basis_row_major.size() != expected_basis) {
    std::ostringstream os;
    os << "POD basis size mismatch for " << spec.field_name << ": expected "
       << expected_basis << ", actual " << model.basis_row_major.size();
    throw std::runtime_error(os.str());
  }
  if (model.node_ids.empty()) {
    model.node_ids.reserve(static_cast<std::size_t>(model.node_count));
    for (int i = 0; i < model.node_count; ++i) {
      model.node_ids.push_back(i + 1);
    }
  }
  return model;
}

LegacyModelPackage LoadLegacyModelPackageFromRequest(const json& request) {
  const ModelPackageDirs dirs = ResolveModelPackageDirs(request);
  LegacyModelPackage package;
  package.loaded = true;
  package.package_root = dirs.package_root;
  package.pod_text_dump_dir = dirs.pod_text_dump_dir;
  package.pred_train_model_dir = dirs.pred_train_model_dir;
  package.bpnn_models_by_name["predP"] = LoadLegacyBpnnModel(dirs.pred_train_model_dir, "predP");
  package.bpnn_models_by_name["predK"] = LoadLegacyBpnnModel(dirs.pred_train_model_dir, "predK");
  package.bpnn_models_by_name["predST"] = LoadLegacyBpnnModel(dirs.pred_train_model_dir, "predST");
  package.bpnn_models_by_name["obs_0"] = LoadLegacyBpnnModel(dirs.pred_train_model_dir, "obs_0");
  package.bpnn_models_by_name["obs_1"] = LoadLegacyBpnnModel(dirs.pred_train_model_dir, "obs_1");
  package.bpnn_models_by_name["obs_2"] = LoadLegacyBpnnModel(dirs.pred_train_model_dir, "obs_2");
  package.bpnn_models_by_name["obs_3"] = LoadLegacyBpnnModel(dirs.pred_train_model_dir, "obs_3");
  package.predictor_model_by_field = {{"pressure", "predP"},
                                      {"heatflux", "predK"},
                                      {"strain", "predST"},
                                      {"temperature", "predST"}};
  package.observation_model_by_field = {{"pressure", "obs_0"},
                                        {"heatflux", "obs_1"},
                                        {"strain", "obs_2"},
                                        {"temperature", "obs_3"}};
  for (const FieldSpec& spec : FieldSpecs()) {
    package.pod_models[spec.field_name] = LoadPodModel(dirs, spec);
    package.predictor_files_by_field[spec.field_name] =
        PredictorFilesForField(dirs.pred_train_model_dir, spec);
  }
  return package;
}

bool SameModelPackageRoot(const LegacyModelPackage& lhs, const LegacyModelPackage& rhs) {
  return lhs.loaded == rhs.loaded &&
         fs::weakly_canonical(lhs.package_root) == fs::weakly_canonical(rhs.package_root);
}

json LegacyPackageSnapshot(const LegacyModelPackage& package) {
  if (!package.loaded) {
    return json{{"loaded", false}};
  }
  json fields = json::object();
  for (const auto& item : package.pod_models) {
    const PodModel& model = item.second;
    const std::string predictor_model =
        package.predictor_model_by_field.count(item.first) != 0
            ? package.predictor_model_by_field.at(item.first)
            : "";
    const std::string observation_model =
        package.observation_model_by_field.count(item.first) != 0
            ? package.observation_model_by_field.at(item.first)
            : "";
    fields[item.first] = json{{"model_dir", PathText(model.model_dir)},
                              {"pod_meta", PathText(model.meta_path)},
                              {"basis", PathText(model.basis_path)},
                              {"mean", PathText(model.mean_path)},
                              {"node_count", model.node_count},
                              {"component_count", model.component_count},
                              {"base_order", model.base_order},
                              {"fieldnodeset_id", model.fieldnodeset_id},
                              {"layout_ref", model.spec.layout_ref},
                              {"contract_id", model.spec.contract_id},
                              {"predictor_model", predictor_model},
                              {"observation_model", observation_model},
                              {"predictor_files",
                               package.predictor_files_by_field.at(item.first)}};
  }
  json bpnn_models = json::object();
  for (const auto& item : package.bpnn_models_by_name) {
    bpnn_models[item.first] = BpnnEvidence(item.second);
  }
  return json{{"loaded", true},
              {"package_root", PathText(package.package_root)},
              {"pod_text_dump_dir", PathText(package.pod_text_dump_dir)},
              {"pred_train_model_dir", PathText(package.pred_train_model_dir)},
              {"bpnn_models", bpnn_models},
              {"fields", fields}};
}

const PodModel& RequirePodModel(const std::string& field_name) {
  if (!g_bundle_context.model_package.loaded) {
    throw std::runtime_error("legacy field model package is not loaded");
  }
  const auto it = g_bundle_context.model_package.pod_models.find(field_name);
  if (it == g_bundle_context.model_package.pod_models.end()) {
    throw std::runtime_error("POD model not loaded for field: " + field_name);
  }
  return it->second;
}

const LegacyBpnnModel& RequireBpnnModel(const std::string& model_name) {
  if (!g_bundle_context.model_package.loaded) {
    throw std::runtime_error("legacy field model package is not loaded");
  }
  const auto it = g_bundle_context.model_package.bpnn_models_by_name.find(model_name);
  if (it == g_bundle_context.model_package.bpnn_models_by_name.end()) {
    throw std::runtime_error("BPNN model not loaded: " + model_name);
  }
  return it->second;
}

field_alg::BpnnModelCore BpnnCoreView(const LegacyBpnnModel& model) {
  field_alg::BpnnModelCore core;
  core.model_name = model.model_name;
  core.input_max = model.input_max;
  core.input_min = model.input_min;
  core.output_max = model.output_max;
  core.output_min = model.output_min;
  core.layers = model.layers;
  core.weights_by_layer = model.weights_by_layer;
  core.layer_weight_offsets = model.layer_weight_offsets;
  return core;
}

field_alg::PodScalarFieldCore PodCoreView(const PodModel& model) {
  field_alg::PodScalarFieldCore core;
  core.node_count = model.node_count;
  core.component_count = model.component_count;
  core.base_order = model.base_order;
  core.mean = model.mean;
  core.basis_row_major = model.basis_row_major;
  return core;
}

int CoefficientCountForField(const std::string& field_name) {
  if (g_bundle_context.model_package.loaded) {
    const auto it = g_bundle_context.model_package.pod_models.find(field_name);
    if (it != g_bundle_context.model_package.pod_models.end()) {
      return it->second.base_order * it->second.component_count;
    }
  }
  return 3;
}

std::vector<double> NormalizeVectorSize(std::vector<double> values,
                                        std::size_t expected_count) {
  return field_alg::NormalizeVectorSizeTyped(std::move(values), expected_count);
}

std::vector<double> NormalizeCoefficients(std::vector<double> coefficients,
                                          const PodModel& model) {
  return field_alg::NormalizePodCoefficientsTyped(std::move(coefficients),
                                                  PodCoreView(model));
}

std::vector<double> ReconstructScalarField(const PodModel& model,
                                           const std::vector<double>& coefficients) {
  field_alg::PodReconstructionCoreInput typed_input;
  typed_input.model = PodCoreView(model);
  typed_input.coefficients = coefficients;
  const field_alg::PodReconstructionCoreResult result =
      field_alg::ReconstructScalarFieldTyped(typed_input);
  return result.values;
}

std::vector<double> PreviewValues(const std::vector<double>& values, std::size_t count = 16) {
  return std::vector<double>(values.begin(),
                             values.begin() + static_cast<std::ptrdiff_t>(
                                                  std::min(count, values.size())));
}

json FieldStatistics(const std::vector<double>& values) {
  if (values.empty()) {
    return json{{"min", 0.0}, {"max", 0.0}, {"mean", 0.0}};
  }
  const auto [min_it, max_it] = std::minmax_element(values.begin(), values.end());
  double sum = 0.0;
  for (const double value : values) {
    sum += value;
  }
  return json{{"min", *min_it},
              {"max", *max_it},
              {"mean", sum / static_cast<double>(values.size())}};
}

double VectorCorrelation(const std::vector<double>& lhs,
                         const std::vector<double>& rhs) {
  const std::size_t count = std::min(lhs.size(), rhs.size());
  if (count < 2) {
    return 1.0;
  }
  double lhs_sum = 0.0;
  double rhs_sum = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    lhs_sum += lhs[i];
    rhs_sum += rhs[i];
  }
  const double lhs_mean = lhs_sum / static_cast<double>(count);
  const double rhs_mean = rhs_sum / static_cast<double>(count);
  double covariance = 0.0;
  double lhs_var = 0.0;
  double rhs_var = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    const double lhs_delta = lhs[i] - lhs_mean;
    const double rhs_delta = rhs[i] - rhs_mean;
    covariance += lhs_delta * rhs_delta;
    lhs_var += lhs_delta * lhs_delta;
    rhs_var += rhs_delta * rhs_delta;
  }
  const double denominator = std::sqrt(lhs_var * rhs_var);
  return denominator <= 1.0e-12 ? 1.0 : covariance / denominator;
}

json StabilizeTemperatureReconstruction(const PodModel& model,
                                        std::vector<double>& coefficients,
                                        std::vector<double>& values) {
  if (model.spec.field_name != "temperature" || coefficients.empty() ||
      model.mean.empty() || values.empty()) {
    return json{{"applied", false}, {"policy", "none"}};
  }

  const json before_stats = FieldStatistics(values);
  const double before_min = before_stats.value("min", 0.0);
  const double before_correlation = VectorCorrelation(model.mean, values);
  const bool negative_primary_mode = coefficients.front() < 0.0;
  const bool below_kelvin_floor = before_min < 273.15;
  const bool topology_inverted = before_correlation < 0.20;
  if (!negative_primary_mode && !below_kelvin_floor && !topology_inverted) {
    return json{{"applied", false},
                {"policy", "temperature_primary_mode_guard"},
                {"correlation_to_pod_mean", before_correlation},
                {"statistics_before", before_stats}};
  }

  const std::vector<double> original_coefficients = coefficients;
  std::vector<std::string> reasons;
  if (negative_primary_mode) {
    reasons.push_back("negative_primary_temperature_pod_coefficient");
    coefficients.front() = 0.0;
  }
  if (below_kelvin_floor) {
    reasons.push_back("temperature_below_kelvin_floor");
  }
  if (topology_inverted) {
    reasons.push_back("temperature_topology_inverted_against_pod_mean");
  }

  values = ReconstructScalarField(model, coefficients);
  for (double& value : values) {
    if (!std::isfinite(value) || value < 273.15) {
      value = 273.15;
    }
  }
  if (VectorCorrelation(model.mean, values) < 0.20) {
    reasons.push_back("fallback_to_pod_temperature_mean_topology");
    std::fill(coefficients.begin(), coefficients.end(), 0.0);
    values = model.mean;
    for (double& value : values) {
      if (!std::isfinite(value) || value < 273.15) {
        value = 273.15;
      }
    }
  }

  return json{{"applied", true},
              {"policy", "temperature_primary_mode_guard"},
              {"reasons", reasons},
              {"original_coefficients", original_coefficients},
              {"adjusted_coefficients", coefficients},
              {"correlation_to_pod_mean_before", before_correlation},
              {"correlation_to_pod_mean_after", VectorCorrelation(model.mean, values)},
              {"statistics_before", before_stats},
              {"statistics_after", FieldStatistics(values)}};
}

json PayloadUpstream(const json& request) {
  if (!request.contains("payload") || !request.at("payload").is_object()) {
    return json::object();
  }
  return request.at("payload").value("upstream", json::object());
}

std::vector<double> TypedFieldCoefficients(const TypedInputContext* context,
                                           const std::string& field_name,
                                           const std::vector<std::string>& accepted_ports,
                                           std::string* source_key) {
  return flightenv::reentry::adapter::FieldCoefficients(
      context,
      field_name,
      accepted_ports,
      [](const std::string& name) { return CoefficientCountForField(name); },
      source_key);
}

std::vector<double> TypedObservationValues(const TypedInputContext* context,
                                           const std::vector<std::string>& accepted_ports) {
  return flightenv::reentry::adapter::ObservationValues(context, accepted_ports);
}

std::optional<std::array<double, 5>> TypedBallisticState(
    const TypedInputContext* context,
    const std::vector<std::string>& accepted_ports = {
        "state.next",
        "state.ballistic.next",
        "state.current",
        "state.ballistic",
        "state.posterior",
        "state.prior"}) {
  return flightenv::reentry::adapter::BallisticState(context, accepted_ports);
}

json TypedInputEvidence(const TypedInputContext& context) {
  const auto snapshot = flightenv::reentry::adapter::Evidence(context);
  return json{{"decoded_count", snapshot.decoded_ports.size()},
              {"decoded_ports", snapshot.decoded_ports},
              {"consumed_count", snapshot.consumed_ports.size()},
              {"consumed_ports", snapshot.consumed_ports}};
}

std::string StripChunkSuffix(std::string value) {
  const std::size_t pos = value.find(".chunk_");
  if (pos != std::string::npos) {
    value = value.substr(0, pos);
  }
  return value;
}

int RequestLoopIterationIndex(const json& request) {
  if (request.contains("loop_iteration_index") && request.at("loop_iteration_index").is_number_integer()) {
    return request.at("loop_iteration_index").get<int>();
  }
  if (request.contains("node") && request.at("node").is_object() &&
      request.at("node").contains("loop_iteration_index") &&
      request.at("node").at("loop_iteration_index").is_number_integer()) {
    return request.at("node").at("loop_iteration_index").get<int>();
  }
  return 0;
}

std::string AccumulationSessionKey(const json& request, const std::string& field_name) {
  const json upstream = PayloadUpstream(request);
  std::string branch_id;
  if (const json* branch_manager = FindValueByKeyRecursive(upstream, "branch_manager")) {
    if (branch_manager->is_object() && branch_manager->contains("branch_id") &&
        branch_manager->at("branch_id").is_string()) {
      branch_id = branch_manager->at("branch_id").get<std::string>();
    }
  }
  if (branch_id.empty() && request.contains("branch_id") && request.at("branch_id").is_string()) {
    branch_id = request.at("branch_id").get<std::string>();
  }
  const std::string run_id =
      StripChunkSuffix(request.value("run_id", std::string("unknown_run")));
  return field_name + "|" + (branch_id.empty() ? run_id : branch_id);
}

double MaxValueOrZero(const std::vector<double>& values);

void ResetAccumulationSessionIfNeeded(const std::string& key,
                                      int loop_iteration,
                                      const std::vector<double>& baseline,
                                      std::string& session_key,
                                      std::vector<double>& session_values,
                                      int& session_loop) {
  if (session_key != key || loop_iteration == 0 || session_values.size() != baseline.size()) {
    session_key = key;
    session_values = baseline;
    session_loop = loop_iteration;
  }
}

std::string PredictorModelNameForField(const std::string& field_name) {
  const auto it = g_bundle_context.model_package.predictor_model_by_field.find(field_name);
  if (it == g_bundle_context.model_package.predictor_model_by_field.end()) {
    throw std::runtime_error("predictor model binding missing for field: " + field_name);
  }
  return it->second;
}

std::string ObservationModelNameForField(const std::string& field_name) {
  const auto it = g_bundle_context.model_package.observation_model_by_field.find(field_name);
  if (it == g_bundle_context.model_package.observation_model_by_field.end()) {
    throw std::runtime_error("observation model binding missing for field: " + field_name);
  }
  return it->second;
}

std::vector<double> TrajectoryFeaturesForBpnn(const json& request,
                                              const LegacyBpnnModel& model,
                                              const TypedInputContext* typed_inputs = nullptr) {
  if (model.input_dim() != 3) {
    std::ostringstream os;
    os << "BPNN model '" << model.model_name
       << "' requires non-trajectory input_dim=" << model.input_dim()
       << "; this operator currently expects h/ma/alpha only for relation prediction";
    throw std::runtime_error(os.str());
  }
  if (auto typed_state = TypedBallisticState(typed_inputs)) {
    return {(*typed_state)[1], (*typed_state)[2], (*typed_state)[3]};
  }
  const json upstream = PayloadUpstream(request);
  const double altitude_m =
      FindOptionalNumberRecursive(upstream, {"h", "altitude_m", "height_m"}).value_or(25000.0);
  const double mach =
      FindOptionalNumberRecursive(upstream, {"ma", "mach", "Mach"}).value_or(1.5);
  double alpha =
      FindOptionalNumberRecursive(upstream, {"alpha", "alpha_deg"}).value_or(
          std::numeric_limits<double>::quiet_NaN());
  if (std::isnan(alpha)) {
    constexpr double kRadToDeg = 57.2957795130823208768;
    alpha = FindOptionalNumberRecursive(upstream, {"alpha_rad"}).value_or(0.0) * kRadToDeg;
  }
  return {altitude_m, mach, alpha};
}

json VectorSummaryEvidence(const std::vector<double>& input,
                           const std::vector<double>& output) {
  return json{{"input", input},
              {"output_count", output.size()},
              {"output_preview", PreviewValues(output)}};
}

PredictionResult PredictRelationCoefficients(const json& request,
                                             const std::string& field_name,
                                             const TypedInputContext* typed_inputs = nullptr) {
  const std::string model_name = PredictorModelNameForField(field_name);
  const LegacyBpnnModel& model = RequireBpnnModel(model_name);
  const std::vector<double> input = TrajectoryFeaturesForBpnn(request, model, typed_inputs);
  const std::size_t expected =
      static_cast<std::size_t>(CoefficientCountForField(field_name));
  field_alg::FieldCoefficientPredictionCoreInput typed_input;
  typed_input.model = BpnnCoreView(model);
  typed_input.trajectory_features = input;
  typed_input.expected_coefficient_count = expected;
  typed_input.raw_output_offset =
      model_name == "predST" && field_name == "temperature" ? expected : 0U;
  const field_alg::FieldCoefficientPredictionCoreResult prediction =
      field_alg::PredictFieldCoefficientsTyped(typed_input);
  return PredictionResult{
      prediction.coefficients,
      json{{"source", "legacy_bpnn"},
           {"role", "coefficient_prediction"},
           {"field_name", field_name},
           {"model", BpnnEvidence(model)},
           {"vector", VectorSummaryEvidence(input, prediction.coefficients)}}};
}

PredictionResult PredictRelationCoefficientsFromTrajectory(const std::string& field_name,
                                                           double altitude_m,
                                                           double mach,
                                                           double alpha) {
  const std::string model_name = PredictorModelNameForField(field_name);
  const LegacyBpnnModel& model = RequireBpnnModel(model_name);
  if (model.input_dim() != 3) {
    std::ostringstream os;
    os << "BPNN model '" << model.model_name
       << "' requires input_dim=" << model.input_dim()
       << "; online measurement source expects h/ma/alpha features";
    throw std::runtime_error(os.str());
  }
  const std::vector<double> input = {altitude_m, mach, alpha};
  const std::size_t expected =
      static_cast<std::size_t>(CoefficientCountForField(field_name));
  field_alg::FieldCoefficientPredictionCoreInput typed_input;
  typed_input.model = BpnnCoreView(model);
  typed_input.trajectory_features = input;
  typed_input.expected_coefficient_count = expected;
  typed_input.raw_output_offset =
      model_name == "predST" && field_name == "temperature" ? expected : 0U;
  const field_alg::FieldCoefficientPredictionCoreResult prediction =
      field_alg::PredictFieldCoefficientsTyped(typed_input);
  return PredictionResult{
      prediction.coefficients,
      json{{"source", "legacy_bpnn"},
           {"role", "coefficient_prediction"},
           {"field_name", field_name},
           {"model", BpnnEvidence(model)},
           {"vector", VectorSummaryEvidence(input, prediction.coefficients)}}};
}

json CoefficientState(const std::string& port_id,
                      const std::string& contract_id,
                      const std::string& field_name,
                      const std::vector<double>& coefficients,
                      const json& request,
                      const json& model_evidence = json::object()) {
  return json{{"frame_contract", "StateSnapshot.v1"},
              {"contract_id", contract_id},
              {"port_id", port_id},
              {"field_name", field_name},
              {"basis", "pod_coefficients"},
              {"coefficients", coefficients},
              {"coefficient_count", coefficients.size()},
              {"source_operator_id", NodeString(request, "operator_id")},
              {"model_evidence", model_evidence},
              {"asset_evidence", {{"resource_refs", ResourceRefs(request)},
                                   {"resource_hash", Digest64(request.value("resource_locks", json::object()))}}}};
}

json SensorObservation(const json& request,
                       const std::string& field_name,
                       const std::string& input_port,
                       const std::string& output_port,
                       const std::string& contract_id,
                       const TypedInputContext* typed_inputs = nullptr) {
  const std::vector<std::string> accepted_ports = {
      input_port,
      "state." + field_name + ".next",
      "state." + field_name,
      "state." + field_name + ".coef",
      "state.posterior",
      field_name + "_coefficients"};
  std::string typed_source;
  std::vector<double> coefficients =
      TypedFieldCoefficients(typed_inputs, field_name, accepted_ports, &typed_source);
  json coefficient_source_evidence = json{{"source", "upstream"},
                                          {"input_port", input_port}};
  if (!coefficients.empty()) {
    coefficient_source_evidence =
        json{{"source", "typed_input_buffer"},
             {"input_port", input_port},
             {"typed_source", typed_source}};
  }
  if (coefficients.empty()) {
    coefficients = FindCoefficientsForFieldRecursive(
        PayloadUpstream(request), field_name, {input_port, field_name + "_coefficients"});
  }
  if (coefficients.empty()) {
    PredictionResult predicted = PredictRelationCoefficients(request, field_name, typed_inputs);
    coefficients = std::move(predicted.values);
    coefficient_source_evidence = predicted.evidence;
  }
  const std::string obs_model_name = ObservationModelNameForField(field_name);
  const LegacyBpnnModel& obs_model = RequireBpnnModel(obs_model_name);
  coefficients = NormalizeVectorSize(std::move(coefficients), obs_model.input_dim());
  const std::vector<double> observation_values = PredictWithBpnn(obs_model, coefficients);
  const int sensor_count = static_cast<int>(observation_values.size());
  json sensor_ids = json::array();
  json values = json::array();
  for (int i = 0; i < sensor_count; ++i) {
    std::ostringstream sensor_id;
    sensor_id << field_name << "_sensor_" << std::setw(2) << std::setfill('0') << (i + 1);
    sensor_ids.push_back(sensor_id.str());
    values.push_back(observation_values[static_cast<std::size_t>(i)]);
  }
  return json{{"frame_contract", "ObservationSnapshot.v1"},
              {"contract_id", contract_id},
              {"port_id", output_port},
              {"field_name", field_name},
              {"representation", "inline_sensor_vector"},
              {"sensor_ids", sensor_ids},
              {"values", values},
              {"sensor_count", sensor_count},
              {"source_state_port", input_port},
              {"source_operator_id", NodeString(request, "operator_id")},
              {"model_evidence",
               {{"source", "legacy_bpnn"},
                {"role", "sensor_projection"},
                {"field_name", field_name},
                {"model", BpnnEvidence(obs_model)},
                {"coefficient_source", coefficient_source_evidence},
                {"vector", VectorSummaryEvidence(coefficients, observation_values)}}},
              {"asset_evidence", {{"resource_refs", ResourceRefs(request)},
                                   {"resource_hash", Digest64(request.value("resource_locks", json::object()))}}}};
}

fs::path ArtifactPath(const json& request, const std::string& node_id, const std::string& field_name) {
  fs::path run_dir = request.value("run_dir", std::string("."));
  int loop_iteration = 0;
  if (request.contains("loop_iteration_index") && request.at("loop_iteration_index").is_number_integer()) {
    loop_iteration = request.at("loop_iteration_index").get<int>();
  }
  if (request.contains("node") && request.at("node").is_object() &&
      request.at("node").contains("loop_iteration_index") &&
      request.at("node").at("loop_iteration_index").is_number_integer()) {
    loop_iteration = request.at("node").at("loop_iteration_index").get<int>();
  }
  std::ostringstream step_dir;
  step_dir << "step_" << std::setw(6) << std::setfill('0') << std::max(0, loop_iteration);
  return run_dir / "field_artifacts" / step_dir.str() / (node_id + "." + field_name + ".json");
}

void WriteJsonFile(const fs::path& path, const json& value) {
  fs::create_directories(path.parent_path());
  std::ofstream out(path, std::ios::binary);
  if (!out) {
    throw std::runtime_error("failed to write artifact: " + path.string());
  }
  out << value.dump(2) << '\n';
}

json ReconstructField(const json& request,
                      const std::string& field_name,
                      const std::string& input_port,
                      const std::string& output_port,
                      const std::string& contract_id,
                      const TypedInputContext* typed_inputs = nullptr) {
  const PodModel& model = RequirePodModel(field_name);
  const json upstream = PayloadUpstream(request);
  std::string coefficient_source = input_port;
  std::string source_node;
  std::vector<double> coefficients;
  const std::vector<std::string> accepted_ports = {
      input_port,
      "state." + field_name + ".coef",
      "state." + field_name + ".next",
      "state." + field_name,
      "state.posterior",
      field_name + "_coefficients"};
  if (auto typed = TypedFieldCoefficients(
          typed_inputs, field_name, accepted_ports, &source_node);
      !typed.empty()) {
    coefficients = std::move(typed);
    coefficient_source = source_node;
  } else if (auto current = FindCoefficientsForFieldInCurrentDependencies(
          upstream, field_name, accepted_ports, &source_node);
      !current.empty()) {
    coefficients = std::move(current);
    coefficient_source = source_node + "." + field_name + "_coefficients";
  } else if (const json* posterior = FindValueByKeyRecursive(upstream, "state.posterior")) {
    coefficients = FindCoefficientsForFieldRecursive(
        *posterior, field_name, {field_name + "_coefficients"});
    if (!coefficients.empty()) {
      coefficient_source = "state.posterior." + field_name + "_coefficients";
      source_node = "__previous_posterior_state__";
    }
  }
  if (coefficients.empty()) {
    coefficients = FindCoefficientsForFieldInCurrentDependencies(
        upstream, field_name, accepted_ports, &source_node);
  }
  if (coefficients.empty()) {
    coefficients = FindCoefficientsForFieldRecursive(upstream, field_name, accepted_ports);
    source_node = "recursive_fallback";
  }
  const std::size_t input_coefficient_count = coefficients.size();
  json source_model_evidence = json{{"source", "upstream"},
                                    {"input_port", coefficient_source},
                                    {"source_node", source_node}};
  if (coefficient_source.find("@typed-buffer") != std::string::npos) {
    source_model_evidence =
        json{{"source", "typed_input_buffer"},
             {"input_port", input_port},
             {"source_node", source_node},
             {"typed_source", coefficient_source}};
  }
  if (coefficients.empty()) {
    PredictionResult predicted = PredictRelationCoefficients(request, field_name, typed_inputs);
    coefficients = std::move(predicted.values);
    source_model_evidence = predicted.evidence;
  }
  coefficients = NormalizeCoefficients(std::move(coefficients), model);
  std::vector<double> values = ReconstructScalarField(model, coefficients);
  const json stabilization_evidence =
      StabilizeTemperatureReconstruction(model, coefficients, values);
  const std::vector<double> preview = PreviewValues(values);
  const json statistics = FieldStatistics(values);
  const std::string unit = UnitForField(field_name);
  const std::string component_id = ComponentIdForLayout(model.spec.layout_ref);
  const std::string node_id = NodeString(request, "node_id", "field_node");
  const fs::path path = ArtifactPath(request, node_id, field_name);
  const json model_evidence =
      json{{"model_package_root", PathText(g_bundle_context.model_package.package_root)},
           {"pod_text_dump_dir", PathText(g_bundle_context.model_package.pod_text_dump_dir)},
           {"pred_train_model_dir", PathText(g_bundle_context.model_package.pred_train_model_dir)},
           {"pod_model_dir", PathText(model.model_dir)},
           {"pod_meta", PathText(model.meta_path)},
           {"mean", PathText(model.mean_path)},
           {"basis", PathText(model.basis_path)},
           {"predictor_files",
            g_bundle_context.model_package.predictor_files_by_field[model.spec.field_name]}};
  const json coefficient_evidence =
      json{{"source", source_model_evidence.value("source", std::string("upstream"))},
           {"input_coefficient_count", input_coefficient_count},
           {"used_coefficient_count", coefficients.size()},
           {"expected_coefficient_count",
            static_cast<int>(model.base_order * model.component_count)},
           {"normalization",
            input_coefficient_count == 0
                ? "fallback_generated"
                : (input_coefficient_count == coefficients.size()
                       ? "none"
                       : (input_coefficient_count > coefficients.size() ? "truncate" : "pad_zero"))},
           {"source_model", source_model_evidence},
           {"stabilization", stabilization_evidence}};
  const json artifact = {
      {"schema_version", "reentry.field_artifact.full.v1"},
      {"field_name", field_name},
      {"contract_id", contract_id},
      {"frame_contract", "FieldTensor.v1"},
      {"representation", "dense_scalar_field"},
      {"dtype", "float64"},
      {"shape", json::array({model.node_count})},
      {"node_count", model.node_count},
      {"component_count", model.component_count},
      {"fieldnodeset_id", model.fieldnodeset_id},
      {"layout_ref", model.spec.layout_ref},
      {"mesh_ref", model.spec.layout_ref},
      {"component_id", component_id},
      {"unit", unit},
      {"basis_resource_id", model.spec.basis_resource_id},
      {"reconstruction_resource_id", model.spec.reconstruction_resource_id},
      {"coefficient_count", coefficients.size()},
      {"coefficients", coefficients},
      {"statistics", statistics},
      {"preview_count", preview.size()},
      {"preview_values", preview},
      {"node_ids", model.node_ids},
      {"nodeset_ids", model.nodeset_ids},
      {"values", values},
      {"model_package_evidence", model_evidence},
      {"coefficient_evidence", coefficient_evidence},
      {"asset_evidence", {{"resource_refs", ResourceRefs(request)},
                           {"resource_hash", Digest64(request.value("resource_locks", json::object()))}}},
      {"generated_at_utc", UtcNow()}};
  WriteJsonFile(path, artifact);
  const std::string checksum = Digest64(artifact);
  const json artifact_ref =
      json{{"resource_id", node_id + "." + field_name},
           {"uri", PathText(path)},
           {"representation", "artifact_ref"},
           {"schema_version", "reentry.field_artifact.full.v1"},
           {"checksum", checksum},
           {"dtype", "float64"},
           {"shape", json::array({model.node_count})},
           {"node_count", model.node_count},
           {"layout_ref", model.spec.layout_ref},
           {"mesh_ref", model.spec.layout_ref},
           {"component_id", component_id},
           {"unit", unit},
           {"statistics", statistics},
           {"model_package_root", PathText(g_bundle_context.model_package.package_root)}};
  return json{{"frame_contract", "FieldTensor.v1"},
              {"contract_id", contract_id},
              {"port_id", output_port},
              {"field_name", field_name},
              {"representation", "artifact_ref"},
              {"artifact_ref", artifact_ref},
              {"artifact_uri", PathText(path)},
              {"checksum", checksum},
              {"shape", json::array({model.node_count})},
              {"node_count", model.node_count},
              {"component_count", model.component_count},
              {"layout_ref", model.spec.layout_ref},
              {"mesh_ref", model.spec.layout_ref},
              {"component_id", component_id},
              {"unit", unit},
              {"statistics", statistics},
              {"preview", preview},
              {"model_package_evidence", model_evidence},
              {"coefficient_evidence", coefficient_evidence},
              {"source_operator_id", NodeString(request, "operator_id")}};
}

double Clamp01(double value) {
  if (!std::isfinite(value)) {
    return 0.0;
  }
  return std::clamp(value, 0.0, 1.0);
}

double PositiveFiniteOr(double value, double fallback) {
  return std::isfinite(value) && value > 0.0 ? value : fallback;
}

std::optional<double> OptionalPositiveNumber(const json& value, const char* key) {
  if (!value.is_object() || !value.contains(key) || !value.at(key).is_number()) {
    return std::nullopt;
  }
  const double number = value.at(key).get<double>();
  if (!std::isfinite(number) || number <= 0.0) {
    return std::nullopt;
  }
  return number;
}

double RuntimeDeltaT(const json& request, double fallback) {
  if (request.contains("node") && request.at("node").is_object()) {
    const json& node = request.at("node");
    if (node.contains("runtime_time") && node.at("runtime_time").is_object()) {
      const json& runtime_time = node.at("runtime_time");
      if (const auto effective = OptionalPositiveNumber(runtime_time, "effective_delta_t_s")) {
        return *effective;
      }
      if (const auto delta = OptionalPositiveNumber(runtime_time, "delta_t_s")) {
        return *delta;
      }
    }
    if (node.contains("time_policy") && node.at("time_policy").is_object()) {
      const json& time_policy = node.at("time_policy");
      if (const auto fixed = OptionalPositiveNumber(time_policy, "fixed_dt_s")) {
        return *fixed;
      }
      if (const auto sample = OptionalPositiveNumber(time_policy, "sample_period_s")) {
        return *sample;
      }
    }
  }
  return PositiveFiniteOr(fallback, 0.0);
}

json RuntimeTimeEvidence(const json& request) {
  if (request.contains("node") && request.at("node").is_object() &&
      request.at("node").contains("runtime_time")) {
    return request.at("node").at("runtime_time");
  }
  return json::object();
}

json RuntimeIntegrationEvidence(const json& request, double effective_dt_s) {
  const json runtime_time = RuntimeTimeEvidence(request);
  json evidence = json{{"effective_delta_t_s", effective_dt_s},
                       {"runtime_time", runtime_time}};
  if (runtime_time.is_object()) {
    for (const char* key : {"delta_t_s",
                            "output_period_s",
                            "public_output_time_s",
                            "next_due_time_s"}) {
      if (runtime_time.contains(key) && runtime_time.at(key).is_number()) {
        evidence[key] = runtime_time.at(key);
      }
    }
    for (const char* key : {"held", "dispatch_reason"}) {
      if (runtime_time.contains(key)) {
        evidence[key] = runtime_time.at(key);
      }
    }
    if (runtime_time.contains("output_time_point") && runtime_time.at("output_time_point").is_object()) {
      evidence["output_time_point"] = runtime_time.at("output_time_point");
    }
    if (runtime_time.contains("public_tick") && runtime_time.at("public_tick").is_object()) {
      evidence["public_tick"] = runtime_time.at("public_tick");
    }
  }
  return evidence;
}

double MaxValueOrZero(const std::vector<double>& values) {
  if (values.empty()) {
    return 0.0;
  }
  const auto it = std::max_element(values.begin(), values.end());
  return it == values.end() ? 0.0 : *it;
}

std::vector<int> SequentialNodeIds(std::size_t count) {
  std::vector<int> node_ids;
  node_ids.reserve(count);
  for (std::size_t i = 0; i < count; ++i) {
    node_ids.push_back(static_cast<int>(i + 1));
  }
  return node_ids;
}

std::vector<int> JsonIntArrayOrSequential(const json& value, std::size_t count) {
  if (value.is_object() && value.contains("node_ids") && value.at("node_ids").is_array()) {
    std::vector<int> node_ids;
    node_ids.reserve(value.at("node_ids").size());
    for (const json& item : value.at("node_ids")) {
      if (item.is_number_integer()) {
        node_ids.push_back(item.get<int>());
      } else if (item.is_number()) {
        node_ids.push_back(static_cast<int>(item.get<double>()));
      }
    }
    if (node_ids.size() == count) {
      return node_ids;
    }
  }
  return SequentialNodeIds(count);
}

std::vector<double> JsonDoubleArray(const json& value, const std::string& key) {
  if (!value.is_object() || !value.contains(key) || !value.at(key).is_array()) {
    return {};
  }
  std::vector<double> values;
  values.reserve(value.at(key).size());
  for (const json& item : value.at(key)) {
    if (item.is_number()) {
      values.push_back(item.get<double>());
    }
  }
  return values;
}

bool ContainsAny(const std::vector<std::string>& haystack, const std::string& needle) {
  return std::find(haystack.begin(), haystack.end(), needle) != haystack.end();
}

bool ArtifactCandidateMatches(const json& value,
                              const std::vector<std::string>& field_names,
                              const std::vector<std::string>& contract_ids,
                              const std::vector<std::string>& port_ids) {
  if (!value.is_object()) {
    return false;
  }
  bool constrained = false;
  bool matched = false;
  if (!field_names.empty() && value.contains("field_name") && value.at("field_name").is_string()) {
    constrained = true;
    matched = matched || ContainsAny(field_names, value.at("field_name").get<std::string>());
  }
  if (!contract_ids.empty() && value.contains("contract_id") && value.at("contract_id").is_string()) {
    constrained = true;
    matched = matched || ContainsAny(contract_ids, value.at("contract_id").get<std::string>());
  }
  if (!port_ids.empty() && value.contains("port_id") && value.at("port_id").is_string()) {
    constrained = true;
    matched = matched || ContainsAny(port_ids, value.at("port_id").get<std::string>());
  }
  return constrained && matched;
}

std::optional<fs::path> ExistingPathFromArtifactText(const std::string& text) {
  const fs::path workspace_root = WorkspaceRootFromCurrentPath();
  try {
    if (auto path = LocalPathFromString(text, workspace_root)) {
      if (fs::exists(*path) && fs::is_regular_file(*path)) {
        return *path;
      }
      const fs::path long_path = WindowsLongPath(*path);
      if (fs::exists(long_path) && fs::is_regular_file(long_path)) {
        return long_path;
      }
    }
  } catch (const std::exception&) {
    return std::nullopt;
  }
  return std::nullopt;
}

std::optional<fs::path> DirectArtifactPath(const json& value) {
  if (!value.is_object()) {
    return std::nullopt;
  }
  if (value.contains("artifact_uri") && value.at("artifact_uri").is_string()) {
    if (auto path = ExistingPathFromArtifactText(value.at("artifact_uri").get<std::string>())) {
      return path;
    }
  }
  if (value.contains("artifact_ref")) {
    const json& ref = value.at("artifact_ref");
    if (ref.is_string()) {
      if (auto path = ExistingPathFromArtifactText(ref.get<std::string>())) {
        return path;
      }
    } else if (ref.is_object()) {
      if (ref.contains("uri") && ref.at("uri").is_string()) {
        if (auto path = ExistingPathFromArtifactText(ref.at("uri").get<std::string>())) {
          return path;
        }
      }
    }
  }
  if (value.contains("uri") && value.at("uri").is_string()) {
    if (auto path = ExistingPathFromArtifactText(value.at("uri").get<std::string>())) {
      return path;
    }
  }
  return std::nullopt;
}

json ObjectKeys(const json& value, std::size_t limit = 32) {
  json keys = json::array();
  if (!value.is_object()) {
    return keys;
  }
  std::size_t count = 0;
  for (auto it = value.begin(); it != value.end() && count < limit; ++it, ++count) {
    keys.push_back(it.key());
  }
  return keys;
}

std::optional<fs::path> FindDirectPortArtifactPath(const json& upstream,
                                                   const std::vector<std::string>& port_ids) {
  if (!upstream.is_object()) {
    return std::nullopt;
  }
  auto try_ports = [&](const json& ports) -> std::optional<fs::path> {
    if (!ports.is_object()) {
      return std::nullopt;
    }
    for (const std::string& port_id : port_ids) {
      if (port_id.empty() || !ports.contains(port_id)) {
        continue;
      }
      if (auto path = DirectArtifactPath(ports.at(port_id))) {
        return path;
      }
    }
    return std::nullopt;
  };
  if (auto path = try_ports(upstream.value("input_ports", json::object()))) {
    return path;
  }
  if (auto path = try_ports(upstream)) {
    return path;
  }
  return std::nullopt;
}

std::optional<fs::path> FindArtifactPathRecursive(const json& value,
                                                  const std::vector<std::string>& field_names,
                                                  const std::vector<std::string>& contract_ids,
                                                  const std::vector<std::string>& port_ids,
                                                  int depth = 0) {
  if (depth > 16) {
    return std::nullopt;
  }
  if (value.is_object()) {
    if (ArtifactCandidateMatches(value, field_names, contract_ids, port_ids)) {
      if (auto path = DirectArtifactPath(value)) {
        return path;
      }
    }
    for (auto it = value.begin(); it != value.end(); ++it) {
      if (auto path = FindArtifactPathRecursive(it.value(), field_names, contract_ids, port_ids, depth + 1)) {
        return path;
      }
    }
  } else if (value.is_array()) {
    for (const json& item : value) {
      if (auto path = FindArtifactPathRecursive(item, field_names, contract_ids, port_ids, depth + 1)) {
        return path;
      }
    }
  }
  return std::nullopt;
}

struct FieldTensorData {
  std::string field_name;
  std::string contract_id;
  std::string layout_ref;
  std::vector<double> values;
  std::vector<int> node_ids;
  bool synthetic_zero = false;
  fs::path source_path;
  json source_evidence = json::object();
};

FieldTensorData LoadFieldArtifact(const fs::path& path,
                                  const std::string& fallback_field_name,
                                  const std::string& fallback_contract_id,
                                  const std::string& fallback_layout_ref) {
  const json artifact = ReadJsonFile(path);
  FieldTensorData field;
  field.field_name = artifact.value("field_name", fallback_field_name);
  field.contract_id = artifact.value("contract_id", fallback_contract_id);
  field.layout_ref = artifact.value("layout_ref", fallback_layout_ref);
  field.values = JsonDoubleArray(artifact, "values");
  if (field.values.empty()) {
    field.values = JsonDoubleArray(artifact, "preview_values");
  }
  if (field.values.empty()) {
    field.values = JsonDoubleArray(artifact, "preview");
  }
  field.node_ids = JsonIntArrayOrSequential(artifact, field.values.size());
  field.source_path = path;
  field.source_evidence = json{{"source", "artifact_ref"}, {"path", PathText(path)}};
  return field;
}

bool ResourceMatchesField(const json& resource,
                          const std::vector<std::string>& field_names,
                          const std::vector<std::string>& contract_ids,
                          const std::string& fallback_field_name,
                          const std::string& fallback_contract_id) {
  if (!resource.is_object()) {
    return false;
  }
  const std::string resource_id = resource.value("resource_id", std::string());
  const std::string output_contract = resource.value("output_contract_id", std::string());
  const std::string contract_id = resource.value("contract_id", std::string());
  const std::string field_name = resource.value("field_name", std::string());
  if (!field_name.empty() &&
      (field_name == fallback_field_name || ContainsAny(field_names, field_name))) {
    return true;
  }
  if (!output_contract.empty() &&
      (output_contract == fallback_contract_id || ContainsAny(contract_ids, output_contract))) {
    return true;
  }
  if (!contract_id.empty() &&
      (contract_id == fallback_contract_id || ContainsAny(contract_ids, contract_id))) {
    return true;
  }
  if (!resource_id.empty()) {
    if (resource_id.find(fallback_field_name) != std::string::npos) {
      return true;
    }
    for (const std::string& field : field_names) {
      if (!field.empty() && resource_id.find(field) != std::string::npos) {
        return true;
      }
    }
  }
  return false;
}

std::optional<FieldTensorData> LoadFieldFromLockedResource(const json& request,
                                                           const std::vector<std::string>& field_names,
                                                           const std::vector<std::string>& contract_ids,
                                                           const std::string& fallback_field_name,
                                                           const std::string& fallback_contract_id,
                                                           const std::string& fallback_layout_ref,
                                                           std::size_t fallback_node_count) {
  const json locks = request.value("resource_locks", json::object());
  if (!locks.is_object()) {
    return std::nullopt;
  }
  for (auto it = locks.begin(); it != locks.end(); ++it) {
    const json& resource = it.value();
    if (!ResourceMatchesField(resource, field_names, contract_ids,
                              fallback_field_name, fallback_contract_id)) {
      continue;
    }
    const std::string resource_type = resource.value("resource_type", std::string());
    const bool initial_state_resource =
        resource_type == "initial_state_field" ||
        resource.value("state_role", std::string()) == "initial_current_state";
    if (!initial_state_resource && resource_type != "state_accumulation_model") {
      continue;
    }
    if (resource.contains("uri") && resource.at("uri").is_string()) {
      const std::string uri = resource.at("uri").get<std::string>();
      if (auto path = ExistingPathFromArtifactText(uri)) {
        FieldTensorData loaded =
            LoadFieldArtifact(*path, fallback_field_name, fallback_contract_id, fallback_layout_ref);
        if (!loaded.values.empty()) {
          loaded.source_evidence =
              json{{"source", "locked_initial_state_artifact"},
                   {"resource_id", resource.value("resource_id", it.key())},
                   {"path", PathText(*path)}};
          return loaded;
        }
      }
    }
    if (initial_state_resource) {
      const std::size_t node_count =
          static_cast<std::size_t>(std::max(1, resource.value("node_count", static_cast<int>(fallback_node_count))));
      const double default_value = resource.value("default_value", 0.0);
      FieldTensorData field;
      field.field_name = resource.value("field_name", fallback_field_name);
      field.contract_id = resource.value("output_contract_id", fallback_contract_id);
      field.layout_ref = resource.value("layout_ref", fallback_layout_ref);
      field.values.assign(node_count, Clamp01(default_value));
      field.node_ids = SequentialNodeIds(node_count);
      field.synthetic_zero = false;
      field.source_evidence =
          json{{"source", "locked_initial_state_resource"},
               {"resource_id", resource.value("resource_id", it.key())},
               {"resource_type", resource_type},
               {"default_value", default_value},
               {"node_count", static_cast<int>(node_count)},
               {"layout_ref", field.layout_ref}};
      return field;
    }
  }
  return std::nullopt;
}

FieldTensorData LoadFieldFromUpstream(const json& request,
                                      const std::vector<std::string>& field_names,
                                      const std::vector<std::string>& contract_ids,
                                      const std::vector<std::string>& port_ids,
                                      const std::string& fallback_field_name,
                                      const std::string& fallback_contract_id,
                                      const std::string& fallback_layout_ref,
                                      std::size_t fallback_node_count) {
  const json upstream = PayloadUpstream(request);
  if (auto path = FindDirectPortArtifactPath(upstream, port_ids)) {
    FieldTensorData loaded =
        LoadFieldArtifact(*path, fallback_field_name, fallback_contract_id, fallback_layout_ref);
    if (!loaded.values.empty()) {
      return loaded;
    }
  }
  if (auto path = FindArtifactPathRecursive(upstream, field_names, contract_ids, port_ids)) {
    FieldTensorData loaded =
        LoadFieldArtifact(*path, fallback_field_name, fallback_contract_id, fallback_layout_ref);
    if (!loaded.values.empty()) {
      return loaded;
    }
  }

  if (auto field = LoadFieldFromLockedResource(request, field_names, contract_ids,
                                               fallback_field_name, fallback_contract_id,
                                               fallback_layout_ref, fallback_node_count)) {
    return *field;
  }

  FieldTensorData field;
  field.field_name = fallback_field_name;
  field.contract_id = fallback_contract_id;
  field.layout_ref = fallback_layout_ref;
  field.values.assign(fallback_node_count, 0.0);
  field.node_ids = SequentialNodeIds(fallback_node_count);
  field.synthetic_zero = true;
  field.source_evidence =
      json{{"source", "synthetic_zero_initial_state"},
           {"reason", "no upstream artifact_ref was available for the requested field"},
           {"fallback_node_count", fallback_node_count},
           {"requested_ports", port_ids},
           {"upstream_keys", ObjectKeys(upstream)},
           {"input_port_keys", ObjectKeys(upstream.value("input_ports", json::object()))}};
  return field;
}

json WriteDerivedField(const json& request,
                       const std::string& field_name,
                       const std::string& output_port,
                       const std::string& contract_id,
                       const std::string& layout_ref,
                       const std::vector<double>& values,
                       const std::vector<int>& input_node_ids,
                       const json& model_evidence,
                       const json& extra_evidence = json::object()) {
  std::vector<int> node_ids = input_node_ids;
  if (node_ids.size() != values.size()) {
    node_ids = SequentialNodeIds(values.size());
  }
  const json statistics = FieldStatistics(values);
  const std::vector<double> preview = PreviewValues(values);
  const std::string unit = UnitForField(field_name);
  const std::string component_id = ComponentIdForLayout(layout_ref);
  const std::string node_id = NodeString(request, "node_id", "derived_field_node");
  const fs::path path = ArtifactPath(request, node_id, field_name);
  json artifact = {
      {"schema_version", "reentry.field_artifact.full.v1"},
      {"field_name", field_name},
      {"contract_id", contract_id},
      {"frame_contract", "FieldTensor.v1"},
      {"representation", "dense_scalar_field"},
      {"dtype", "float64"},
      {"shape", json::array({static_cast<int>(values.size())})},
      {"node_count", static_cast<int>(values.size())},
      {"component_count", 1},
      {"layout_ref", layout_ref},
      {"mesh_ref", layout_ref},
      {"component_id", component_id},
      {"unit", unit},
      {"statistics", statistics},
      {"preview_count", preview.size()},
      {"preview_values", preview},
      {"node_ids", node_ids},
      {"values", values},
      {"model_evidence", model_evidence},
      {"asset_evidence", {{"resource_refs", ResourceRefs(request)},
                           {"resource_hash", Digest64(request.value("resource_locks", json::object()))}}},
      {"generated_at_utc", UtcNow()}};
  if (!extra_evidence.empty()) {
    artifact["operator_evidence"] = extra_evidence;
  }
  WriteJsonFile(path, artifact);
  const std::string checksum = Digest64(artifact);
  const json artifact_ref =
      json{{"resource_id", node_id + "." + field_name},
           {"uri", PathText(path)},
           {"representation", "artifact_ref"},
           {"schema_version", "reentry.field_artifact.full.v1"},
           {"checksum", checksum},
           {"dtype", "float64"},
           {"shape", json::array({static_cast<int>(values.size())})},
           {"node_count", static_cast<int>(values.size())},
           {"layout_ref", layout_ref},
           {"mesh_ref", layout_ref},
           {"component_id", component_id},
           {"unit", unit},
           {"statistics", statistics}};
  json response = json{{"frame_contract", "FieldTensor.v1"},
                       {"contract_id", contract_id},
                       {"port_id", output_port},
                       {"field_name", field_name},
                       {"representation", "artifact_ref"},
                       {"artifact_ref", artifact_ref},
                       {"artifact_uri", PathText(path)},
                       {"checksum", checksum},
                       {"shape", json::array({static_cast<int>(values.size())})},
                       {"node_count", static_cast<int>(values.size())},
                       {"component_count", 1},
                       {"layout_ref", layout_ref},
                       {"mesh_ref", layout_ref},
                       {"component_id", component_id},
                       {"unit", unit},
                       {"statistics", statistics},
                       {"preview", preview},
                       {"model_evidence", model_evidence},
                       {"source_operator_id", NodeString(request, "operator_id")}};
  if (!extra_evidence.empty()) {
    response["operator_evidence"] = extra_evidence;
  }
  return response;
}

json AccumulateStructureDamage(const json& request) {
  FieldTensorData strain =
      LoadFieldFromUpstream(request, {"strain"}, {"reentry.structure_strain_field.v1"},
                            {"field.strain.next", "field.strain"}, "strain",
                            "reentry.structure_strain_field.v1", "mesh.structure.full",
                            24385);
  FieldTensorData temperature =
      LoadFieldFromUpstream(request, {"temperature"}, {"reentry.structure_temperature_field.v1"},
                            {"field.temperature.next", "field.temperature"}, "temperature",
                            "reentry.structure_temperature_field.v1", "mesh.structure.full",
                            strain.values.size());
  const std::size_t count = std::min(strain.values.size(), temperature.values.size());
  FieldTensorData current_damage =
      LoadFieldFromUpstream(request, {"damage"}, {"reentry.structure_damage_field.v1"},
                            {"field.damage.current", "field.damage"}, "damage",
                            "reentry.structure_damage_field.v1", "mesh.structure.full",
                            count);
  const std::string session_key = AccumulationSessionKey(request, "damage");
  const int loop_iteration = RequestLoopIterationIndex(request);
  ResetAccumulationSessionIfNeeded(session_key,
                                   loop_iteration,
                                   current_damage.values,
                                   g_bundle_context.damage_session_key,
                                   g_bundle_context.last_damage_values,
                                   g_bundle_context.last_damage_loop_iteration);
  const double previous_session_max = MaxValueOrZero(g_bundle_context.last_damage_values);
  const double dt = RuntimeDeltaT(request, 0.05);
  field_alg::StructureDamageAccumulationInput typed_input;
  typed_input.current_damage = current_damage.values;
  typed_input.session_damage = g_bundle_context.last_damage_values;
  typed_input.strain = strain.values;
  typed_input.temperature = temperature.values;
  typed_input.dt_s = dt;
  const field_alg::AccumulationCoreResult core_result =
      field_alg::AccumulateStructureDamageTyped(typed_input);
  const std::vector<double>& next = core_result.next;
  const std::vector<double>& rate = core_result.rate;
  g_bundle_context.last_damage_values = next;
  g_bundle_context.last_damage_loop_iteration = loop_iteration;
  const std::size_t critical_index = core_result.critical_index;
  const json model_evidence =
      json{{"source", "builtin.rule_based_mvp"},
           {"role", "structure_damage_accumulation"},
           {"note", "Replaceable MVP damage law until the calibrated damage model is migrated"},
           {"equation", "damage_next=clamp01(damage_current+dt*(0.04*strain_ratio+0.03*temperature_ratio))"},
           {"dt_s", dt},
           {"time_integration", RuntimeIntegrationEvidence(request, dt)},
           {"runtime_time", RuntimeTimeEvidence(request)}};
  const json extra =
      json{{"source_fields",
            {{"damage_current", current_damage.source_evidence},
             {"strain_next", strain.source_evidence},
             {"temperature_next", temperature.source_evidence}}},
           {"accumulation_session",
            {{"session_key", session_key},
             {"loop_iteration_index", loop_iteration},
             {"previous_session_max", previous_session_max},
             {"next_session_max", MaxValueOrZero(g_bundle_context.last_damage_values)},
             {"fallback_mode", "use_session_state_when_upstream_current_does_not_advance"}}},
           {"rate_statistics", FieldStatistics(rate)},
           {"max_rate_per_s", MaxValueOrZero(rate)},
           {"critical_node_index", critical_index},
           {"critical_node_id", current_damage.node_ids.empty()
                                    ? static_cast<int>(critical_index + 1)
                                    : current_damage.node_ids[critical_index]}};
  return WriteDerivedField(request, "damage", "field.damage.next",
                           "reentry.structure_damage_field.v1", "mesh.structure.full", next,
                           current_damage.node_ids, model_evidence, extra);
}

json AccumulateTpsAblation(const json& request) {
  FieldTensorData heatflux =
      LoadFieldFromUpstream(request, {"heatflux"}, {"reentry.aero_heatflux_field.v1"},
                            {"field.heatflux.next", "field.heatflux"}, "heatflux",
                            "reentry.aero_heatflux_field.v1", "mesh.shell.surface", 9006);
  FieldTensorData current_ablation =
      LoadFieldFromUpstream(request, {"ablation"}, {"reentry.tps_ablation_field.v1"},
                            {"field.ablation.current", "field.ablation"}, "ablation",
                            "reentry.tps_ablation_field.v1", "mesh.shell.surface",
                            heatflux.values.size());
  const std::string session_key = AccumulationSessionKey(request, "ablation");
  const int loop_iteration = RequestLoopIterationIndex(request);
  ResetAccumulationSessionIfNeeded(session_key,
                                   loop_iteration,
                                   current_ablation.values,
                                   g_bundle_context.ablation_session_key,
                                   g_bundle_context.last_ablation_values,
                                   g_bundle_context.last_ablation_loop_iteration);
  const double previous_session_max = MaxValueOrZero(g_bundle_context.last_ablation_values);
  const double dt = RuntimeDeltaT(request, 0.05);
  field_alg::TpsAblationAccumulationInput typed_input;
  typed_input.current_ablation = current_ablation.values;
  typed_input.session_ablation = g_bundle_context.last_ablation_values;
  typed_input.heatflux = heatflux.values;
  typed_input.dt_s = dt;
  const field_alg::AccumulationCoreResult core_result =
      field_alg::AccumulateTpsAblationTyped(typed_input);
  const std::vector<double>& next = core_result.next;
  const std::vector<double>& rate = core_result.rate;
  g_bundle_context.last_ablation_values = next;
  g_bundle_context.last_ablation_loop_iteration = loop_iteration;
  const std::size_t critical_index = core_result.critical_index;
  const json model_evidence =
      json{{"source", "builtin.rule_based_mvp"},
           {"role", "tps_ablation_accumulation"},
           {"note", "Replaceable MVP ablation law until the calibrated TPS model is migrated"},
           {"equation", "ablation_next=clamp01(ablation_current+dt*0.05*heatflux_ratio)"},
           {"dt_s", dt},
           {"time_integration", RuntimeIntegrationEvidence(request, dt)},
           {"runtime_time", RuntimeTimeEvidence(request)}};
  const json extra =
      json{{"source_fields",
            {{"ablation_current", current_ablation.source_evidence},
             {"heatflux_next", heatflux.source_evidence}}},
           {"accumulation_session",
            {{"session_key", session_key},
             {"loop_iteration_index", loop_iteration},
             {"previous_session_max", previous_session_max},
             {"next_session_max", MaxValueOrZero(g_bundle_context.last_ablation_values)},
             {"fallback_mode", "use_session_state_when_upstream_current_does_not_advance"}}},
           {"rate_statistics", FieldStatistics(rate)},
           {"max_rate_per_s", MaxValueOrZero(rate)},
           {"critical_node_index", critical_index},
           {"critical_node_id", current_ablation.node_ids.empty()
                                    ? static_cast<int>(critical_index + 1)
                                    : current_ablation.node_ids[critical_index]}};
  return WriteDerivedField(request, "ablation", "field.ablation.next",
                           "reentry.tps_ablation_field.v1", "mesh.shell.surface", next,
                           current_ablation.node_ids, model_evidence, extra);
}

json QoiSnapshot(const json& request,
                 const std::string& port_id,
                 const std::string& contract_id,
                 bool failed,
                 double risk,
                 const std::string& governing_metric,
                 int critical_node_id,
                 const json& metrics,
                 const json& thresholds,
                 const json& model_evidence) {
  return json{{"frame_contract", "QoiSnapshot.v1"},
              {"contract_id", contract_id},
              {"port_id", port_id},
              {"representation", "inline_qoi"},
              {"values",
               {{"failed", failed},
                {"risk", risk},
                {"governing_metric", governing_metric},
                {"critical_node_id", critical_node_id},
                {"metrics", metrics},
                {"thresholds", thresholds}}},
              {"failed", failed},
              {"risk", risk},
              {"governing_metric", governing_metric},
              {"critical_node_id", critical_node_id},
              {"metrics", metrics},
              {"thresholds", thresholds},
              {"model_evidence", model_evidence},
              {"asset_evidence", {{"resource_refs", ResourceRefs(request)},
                                   {"resource_hash", Digest64(request.value("resource_locks", json::object()))}}},
              {"source_operator_id", NodeString(request, "operator_id")}};
}

json ShellFailureDecision(const json& request) {
  FieldTensorData heatflux =
      LoadFieldFromUpstream(request, {"heatflux"}, {"reentry.aero_heatflux_field.v1"},
                            {"field.heatflux"}, "heatflux", "reentry.aero_heatflux_field.v1",
                            "mesh.shell.surface", 9006);
  FieldTensorData pressure =
      LoadFieldFromUpstream(request, {"pressure"}, {"reentry.aero_pressure_field.v1"},
                            {"field.pressure"}, "pressure", "reentry.aero_pressure_field.v1",
                            "mesh.shell.surface", heatflux.values.size());
  FieldTensorData ablation =
      LoadFieldFromUpstream(request, {"ablation"}, {"reentry.tps_ablation_field.v1"},
                            {"field.ablation"}, "ablation", "reentry.tps_ablation_field.v1",
                            "mesh.shell.surface", heatflux.values.size());
  FeOpReentryShellFailureDecisionAtomicV1Input typed_input{};
  const field_alg::FailureDecisionCoreResult decision =
      field_alg::EvaluateShellFailureTyped(
          typed_input, heatflux.values, pressure.values, ablation.values);
  const int critical_node_id =
      ablation.node_ids.empty() ? static_cast<int>(decision.critical_index + 1)
                                : ablation.node_ids[std::min(decision.critical_index, ablation.node_ids.size() - 1)];
  return QoiSnapshot(
      request, "qoi.shell_failure", "reentry.shell_failure_decision.v1",
      decision.failed, decision.risk, decision.governing_metric, critical_node_id,
      json{{"max_heatflux", decision.primary_a},
           {"max_pressure", decision.primary_b},
           {"max_ablation", decision.primary_c},
           {"heatflux_risk", decision.risk_a},
           {"pressure_risk", decision.risk_b},
           {"ablation_risk", decision.risk_c}},
      json{{"heatflux_allowable", decision.threshold_a},
           {"pressure_allowable", decision.threshold_b},
           {"ablation_failure", 1.0}},
      json{{"source", "builtin.rule_based_mvp"},
           {"role", "shell_failure_decision"},
           {"source_fields",
            {{"heatflux", heatflux.source_evidence},
             {"pressure", pressure.source_evidence},
             {"ablation", ablation.source_evidence}}}});
}

json StructureFailureDecision(const json& request) {
  FieldTensorData strain =
      LoadFieldFromUpstream(request, {"strain"}, {"reentry.structure_strain_field.v1"},
                            {"field.strain"}, "strain", "reentry.structure_strain_field.v1",
                            "mesh.structure.full", 24385);
  FieldTensorData temperature =
      LoadFieldFromUpstream(request, {"temperature"}, {"reentry.structure_temperature_field.v1"},
                            {"field.temperature"}, "temperature",
                            "reentry.structure_temperature_field.v1", "mesh.structure.full",
                            strain.values.size());
  FieldTensorData damage =
      LoadFieldFromUpstream(request, {"damage"}, {"reentry.structure_damage_field.v1"},
                            {"field.damage"}, "damage", "reentry.structure_damage_field.v1",
                            "mesh.structure.full", strain.values.size());
  FeOpReentryStructureFailureDecisionAtomicV1Input typed_input{};
  const field_alg::FailureDecisionCoreResult decision =
      field_alg::EvaluateStructureFailureTyped(
          typed_input, strain.values, temperature.values, damage.values);
  const int critical_node_id =
      damage.node_ids.empty() ? static_cast<int>(decision.critical_index + 1)
                              : damage.node_ids[std::min(decision.critical_index, damage.node_ids.size() - 1)];
  return QoiSnapshot(
      request, "qoi.structure_failure", "reentry.structure_failure_decision.v1",
      decision.failed, decision.risk, decision.governing_metric, critical_node_id,
      json{{"max_strain_abs", decision.primary_a},
           {"max_temperature", decision.primary_b},
           {"max_damage", decision.primary_c},
           {"strain_risk", decision.risk_a},
           {"temperature_risk", decision.risk_b},
           {"damage_risk", decision.risk_c}},
      json{{"strain_allowable", decision.threshold_a},
           {"temperature_allowable", decision.threshold_b},
           {"damage_failure", 1.0}},
      json{{"source", "builtin.rule_based_mvp"},
           {"role", "structure_failure_decision"},
           {"source_fields",
            {{"strain", strain.source_evidence},
             {"temperature", temperature.source_evidence},
             {"damage", damage.source_evidence}}}});
}

void CollectNumbersByKey(const json& value,
                         const std::string& key,
                         std::vector<double>& values,
                         int depth = 0) {
  if (depth > 16) {
    return;
  }
  if (value.is_object()) {
    if (value.contains(key) && value.at(key).is_number()) {
      values.push_back(value.at(key).get<double>());
    }
    for (auto it = value.begin(); it != value.end(); ++it) {
      CollectNumbersByKey(it.value(), key, values, depth + 1);
    }
  } else if (value.is_array()) {
    for (const json& item : value) {
      CollectNumbersByKey(item, key, values, depth + 1);
    }
  }
}

double MaxCollectedNumber(const json& value, const std::string& key, double fallback) {
  std::vector<double> values;
  CollectNumbersByKey(value, key, values);
  double result = fallback;
  for (const double value_item : values) {
    if (std::isfinite(value_item)) {
      result = std::max(result, value_item);
    }
  }
  return result;
}

json VehicleRemainingLifeEstimate(const json& request) {
  FieldTensorData ablation =
      LoadFieldFromUpstream(request, {"ablation"}, {"reentry.tps_ablation_field.v1"},
                            {"field.ablation"}, "ablation", "reentry.tps_ablation_field.v1",
                            "mesh.shell.surface", 9006);
  FieldTensorData damage =
      LoadFieldFromUpstream(request, {"damage"}, {"reentry.structure_damage_field.v1"},
                            {"field.damage"}, "damage", "reentry.structure_damage_field.v1",
                            "mesh.structure.full", 24385);
  const json upstream = PayloadUpstream(request);
  const double qoi_risk = Clamp01(MaxCollectedNumber(upstream, "risk", 0.0));
  const double ablation_max = MaxValueOrZero(ablation.values);
  const double damage_max = MaxValueOrZero(damage.values);
  const double max_rate = std::max(MaxCollectedNumber(upstream, "max_rate_per_s", 0.0), 1.0e-4);
  const std::string run_id = request.value("run_id", std::string());
  const int loop_iteration =
      request.value("loop_iteration_index", 0);
  const double dt = RuntimeDeltaT(request, 0.05);
  const bool reset_session = g_bundle_context.rul_run_id != run_id || loop_iteration == 0;
  if (reset_session) {
    g_bundle_context.rul_run_id = run_id;
    g_bundle_context.last_remaining_life_s = -1.0;
  }
  const double now_s =
      FindOptionalNumberRecursive(RuntimeTimeEvidence(request), {"run_time_s", "source_time_s"}).value_or(0.0);
  field_alg::RemainingLifeCoreInput typed_input;
  typed_input.qoi_risk = qoi_risk;
  typed_input.ablation_max = ablation_max;
  typed_input.damage_max = damage_max;
  typed_input.max_rate_per_s = max_rate;
  typed_input.previous_remaining_life_s = g_bundle_context.last_remaining_life_s;
  typed_input.has_previous_remaining_life =
      g_bundle_context.last_remaining_life_s >= 0.0 && loop_iteration > 0;
  typed_input.reset_session = reset_session;
  typed_input.dt_s = dt;
  typed_input.now_s = now_s;
  const field_alg::RemainingLifeCoreResult decision =
      field_alg::EstimateRemainingLifeTyped(typed_input);
  g_bundle_context.last_remaining_life_s = decision.remaining_life_s;
  return QoiSnapshot(
      request, "qoi.remaining_life", "reentry.vehicle_remaining_life_estimate.v1",
      decision.failed, decision.risk, decision.governing_metric, 0,
      json{{"remaining_life_s", decision.remaining_life_s},
           {"raw_remaining_life_s", decision.raw_remaining_life_s},
           {"first_failure_time_s", decision.first_failure_time_s},
           {"governing_risk", decision.risk},
           {"qoi_risk", qoi_risk},
           {"max_ablation", ablation_max},
           {"max_damage", damage_max},
           {"max_accumulation_rate_per_s", max_rate}},
      json{{"failure_risk", 1.0}, {"minimum_rate_floor_per_s", 1.0e-4}},
      json{{"source", "builtin.rule_based_mvp"},
           {"role", "vehicle_remaining_life_estimator"},
           {"monotonic_session", "remaining_life_non_increasing_within_same_run"},
           {"dt_s", dt},
           {"time_integration", RuntimeIntegrationEvidence(request, dt)},
           {"runtime_time", RuntimeTimeEvidence(request)},
           {"source_fields",
            {{"ablation", ablation.source_evidence},
             {"damage", damage.source_evidence}}}});
}

json VehicleRemainingLifeField(const json& request) {
  FieldTensorData damage =
      LoadFieldFromUpstream(request, {"damage"}, {"reentry.structure_damage_field.v1"},
                            {"field.damage.next", "field.damage"}, "damage",
                            "reentry.structure_damage_field.v1", "mesh.structure.full",
                            24385);
  FieldTensorData ablation =
      LoadFieldFromUpstream(request, {"ablation"}, {"reentry.tps_ablation_field.v1"},
                            {"field.ablation.next", "field.ablation"}, "ablation",
                            "reentry.tps_ablation_field.v1", "mesh.shell.surface", 9006);
  const json upstream = PayloadUpstream(request);
  const double qoi_risk = Clamp01(MaxCollectedNumber(upstream, "risk", 0.0));
  const double ablation_risk = Clamp01(MaxValueOrZero(ablation.values));
  const double global_risk_floor = std::max(qoi_risk, ablation_risk);
  const double max_rate = std::max(MaxCollectedNumber(upstream, "max_rate_per_s", 0.0), 1.0e-4);

  FeOpReentryVehicleRemainingLifeEstimatorAtomicV1Input typed_input{};
  const std::vector<double> rul_values =
      field_alg::EstimateRemainingLifeFieldTyped(
          typed_input, damage.values, global_risk_floor, max_rate);

  std::size_t critical_index = 0;
  if (!rul_values.empty()) {
    for (std::size_t i = 1; i < rul_values.size(); ++i) {
      if (rul_values[i] < rul_values[critical_index]) {
        critical_index = i;
      }
    }
  }
  const json model_evidence =
      json{{"source", "builtin.rule_based_mvp"},
           {"role", "vehicle_remaining_life_field_estimator"},
           {"note", "Field-valued RUL estimate derived from current damage/ablation risk and accumulated rate evidence"},
           {"equation", "rul_field_i=max(0,(1-max(qoi_risk,ablation_risk,damage_i))/max_rate_per_s)"},
           {"max_rate_per_s", max_rate},
           {"materialization", RuntimeIntegrationEvidence(request, RuntimeDeltaT(request, 0.05))},
           {"runtime_time", RuntimeTimeEvidence(request)}};
  const json extra =
      json{{"source_fields",
            {{"damage", damage.source_evidence},
             {"ablation", ablation.source_evidence}}},
           {"qoi_risk", qoi_risk},
           {"ablation_risk", ablation_risk},
           {"global_risk_floor", global_risk_floor},
           {"critical_node_index", critical_index},
           {"critical_node_id", damage.node_ids.empty()
                                    ? static_cast<int>(critical_index + 1)
                                    : damage.node_ids[std::min(critical_index, damage.node_ids.size() - 1)]}};
  return WriteDerivedField(request, "rul", "field.rul",
                           "reentry.remaining_life_field.v1", "mesh.structure.full",
                           rul_values, damage.node_ids, model_evidence, extra);
}

json VehicleHealthRollup(const json& request) {
  const json upstream = PayloadUpstream(request);
  const double max_risk = Clamp01(MaxCollectedNumber(upstream, "risk", 0.0));
  const double remaining_life_s =
      FindOptionalNumberRecursive(upstream, {"remaining_life_s"}).value_or(0.0);
  const double health_score = Clamp01(1.0 - max_risk);
  const bool failed = max_risk >= 1.0 || remaining_life_s <= 0.0;
  return QoiSnapshot(
      request, "qoi.health_rollup", "reentry.vehicle_health_rollup.v1",
      failed, max_risk, "vehicle_health_rollup", 0,
      json{{"health_score", failed ? 0.0 : health_score},
           {"remaining_life_s", remaining_life_s},
           {"max_risk", max_risk},
           {"shell_risk", MaxCollectedNumber(upstream, "shell_risk", max_risk)},
           {"structure_risk", MaxCollectedNumber(upstream, "structure_risk", max_risk)}},
      json{{"warning_risk", 0.5}, {"critical_risk", 0.8}, {"failure_risk", 1.0}},
      json{{"source", "builtin.rule_based_mvp"},
           {"role", "vehicle_health_rollup"},
           {"note", "Terminal QoI rollup; does not feed back into state propagation."},
           {"runtime_time", RuntimeTimeEvidence(request)},
           {"input_hash", Digest64(upstream)}});
}

json BallisticObservation(const json& request) {
  const json upstream = PayloadUpstream(request);
  const double time_s = FindOptionalNumberRecursive(upstream, {"time", "time_s"}).value_or(0.0);
  const double altitude_m = FindOptionalNumberRecursive(upstream, {"h", "altitude_m", "height_m"}).value_or(0.0);
  const double mach = FindOptionalNumberRecursive(upstream, {"ma", "mach", "Mach"}).value_or(0.0);
  const double alpha = FindOptionalNumberRecursive(upstream, {"alpha", "alpha_deg"}).value_or(0.0);
  const double dynamic_pressure = FindOptionalNumberRecursive(upstream, {"q", "dynamic_pressure"}).value_or(0.0);
  const json values =
      json{{"time_s", time_s},
           {"h", altitude_m},
           {"ma", mach},
           {"alpha", alpha},
           {"q", dynamic_pressure}};
  return json{{"frame_contract", "ObservationSnapshot.v1"},
              {"contract_id", "reentry.ballistic_observation.v1"},
              {"port_id", "observation.ballistic"},
              {"representation", "inline_sensor_vector"},
              {"sensor_ids", json::array({"time_s", "h", "ma", "alpha", "q"})},
              {"values", json::array({time_s, altitude_m, mach, alpha, dynamic_pressure})},
              {"named_values", values},
              {"sensor_count", 5},
              {"source_operator_id", NodeString(request, "operator_id")},
              {"model_evidence",
               {{"source", "builtin.identity_projection"},
                {"role", "ballistic_virtual_observation"},
                {"input_hash", Digest64(upstream)}}},
              {"asset_evidence", {{"resource_refs", ResourceRefs(request)},
                                   {"resource_hash", Digest64(request.value("resource_locks", json::object()))}}}};
}

json FindLockedResource(const json& request, const std::string& resource_id) {
  const json locks = request.value("resource_locks", json::object());
  if (locks.is_object() && locks.contains(resource_id) && locks.at(resource_id).is_object()) {
    return locks.at(resource_id);
  }
  return json::object();
}

fs::path ResolveObjectOrLocalUri(const std::string& uri) {
  const fs::path workspace_root = WorkspaceRootFromCurrentPath();
  constexpr const char* object_prefix = "object://";
  const std::string prefix(object_prefix);
  if (uri.rfind(prefix, 0) == 0) {
    return fs::weakly_canonical(workspace_root / "flightenv-object-reentry-vehicle" /
                                uri.substr(prefix.size()));
  }
  if (auto path = LocalPathFromString(uri, workspace_root)) {
    return *path;
  }
  return fs::path(uri);
}

json InterpolateReplaySample(const std::vector<json>& samples, double target_time_s) {
  if (samples.empty()) {
    throw std::runtime_error("online measurement replay has no samples");
  }
  if (samples.size() == 1 || target_time_s <= samples.front().value("time", 0.0)) {
    return samples.front();
  }
  const double last_time = samples.back().value("time", 0.0);
  if (target_time_s >= last_time) {
    json out = samples.back();
    out["interpolation"] = json{{"kind", "clamp_to_last_sample"},
                                {"requested_time_s", target_time_s},
                                {"last_time_s", last_time}};
    return out;
  }
  for (std::size_t i = 1; i < samples.size(); ++i) {
    const double t0 = samples[i - 1].value("time", 0.0);
    const double t1 = samples[i].value("time", t0);
    if (target_time_s > t1) {
      continue;
    }
    const double span = t1 - t0;
    const double ratio = span > 0.0 ? (target_time_s - t0) / span : 0.0;
    json out = samples[i - 1];
    out["time"] = target_time_s;
    static const char* keys[] = {"h",      "ma",      "alpha", "beta",  "q",
                                 "pos_x",  "pos_y",   "pos_z", "rudder1",
                                 "rudder2", "rudder3", "rudder4"};
    for (const char* key : keys) {
      const double v0 = samples[i - 1].value(key, 0.0);
      const double v1 = samples[i].value(key, v0);
      out[key] = v0 + (v1 - v0) * ratio;
    }
    out["interpolation"] = json{{"kind", "linear"},
                                {"requested_time_s", target_time_s},
                                {"bracket_start_time_s", t0},
                                {"bracket_end_time_s", t1},
                                {"ratio", ratio}};
    return out;
  }
  return samples.back();
}

std::vector<json> LoadReplaySamplesFromResource(const json& request,
                                                fs::path& replay_path,
                                                json& replay_metadata) {
  const json dataset = FindLockedResource(request, "dataset.trajectory.replay.primary");
  const std::string uri =
      dataset.value("uri", std::string("object://fixtures/ballistic_replay_trajectory.json"));
  replay_path = ResolveObjectOrLocalUri(uri);
  const json replay = ReadJsonFile(replay_path);
  replay_metadata = replay;
  if (!replay.contains("samples") || !replay.at("samples").is_array()) {
    throw std::runtime_error("online measurement replay samples must be an array: " +
                             replay_path.string());
  }
  std::vector<json> samples;
  for (const json& item : replay.at("samples")) {
    if (item.is_object()) {
      samples.push_back(item);
    }
  }
  std::sort(samples.begin(), samples.end(), [](const json& lhs, const json& rhs) {
    return lhs.value("time", 0.0) < rhs.value("time", 0.0);
  });
  if (samples.empty()) {
    throw std::runtime_error("online measurement replay has no usable samples: " +
                             replay_path.string());
  }
  return samples;
}

void AppendNamedObservation(std::vector<double>& values,
                            json& sensor_ids,
                            const std::string& prefix,
                            const std::vector<double>& raw_values,
                            int frame_index,
                            double relative_noise) {
  for (std::size_t i = 0; i < raw_values.size(); ++i) {
    const double value = raw_values[i];
    const double scale = std::max(std::abs(value), 1.0);
    const double deterministic_noise =
        scale * relative_noise * std::sin(0.37 * static_cast<double>(frame_index + 1) +
                                          0.173 * static_cast<double>(i + 1));
    values.push_back(value + deterministic_noise);
    std::ostringstream id;
    id << prefix << "_" << std::setw(3) << std::setfill('0') << (i + 1);
    sensor_ids.push_back(id.str());
  }
}

json OnlineMeasurementSource(const json& request) {
  fs::path replay_path;
  json replay_metadata;
  const std::vector<json> samples =
      LoadReplaySamplesFromResource(request, replay_path, replay_metadata);
  const double runtime_time_s =
      FindOptionalNumberRecursive(RuntimeTimeEvidence(request), {"source_time_s", "run_time_s"})
          .value_or(0.0);
  const int frame_index = std::max(0, request.value("loop_iteration_index", 0));
  const json sample = InterpolateReplaySample(samples, runtime_time_s);
  const double replay_first_time_s = samples.front().value("time", 0.0);
  const double replay_last_time_s = samples.back().value("time", replay_first_time_s);
  const bool input_exhausted = runtime_time_s > replay_last_time_s + 1.0e-9;
  const std::string input_status = input_exhausted ? "input_exhausted" : "ok";
  const double time_s = sample.value("time", runtime_time_s);
  const double altitude_m = sample.value("h", 0.0);
  const double mach = sample.value("ma", 0.0);
  const double alpha = sample.value("alpha", 0.0);
  const double dynamic_pressure = sample.value("q", 0.0);
  const double relative_noise =
      FindLockedResource(request, "noise.pressure.shell").value("measurement_relative_noise", 0.01);

  const PredictionResult pressure = PredictRelationCoefficientsFromTrajectory(
      "pressure", altitude_m, mach, alpha);
  const PredictionResult heatflux = PredictRelationCoefficientsFromTrajectory(
      "heatflux", altitude_m, mach, alpha);
  const PredictionResult strain = PredictRelationCoefficientsFromTrajectory(
      "strain", altitude_m, mach, alpha);
  const PredictionResult temperature = PredictRelationCoefficientsFromTrajectory(
      "temperature", altitude_m, mach, alpha);

  const auto project_field = [](const std::string& field_name,
                                const std::vector<double>& coefficients) {
    const std::string model_name = ObservationModelNameForField(field_name);
    const LegacyBpnnModel& model = RequireBpnnModel(model_name);
    return PredictWithBpnn(model, NormalizeVectorSize(coefficients, model.input_dim()));
  };

  std::vector<double> values;
  values.reserve(160);
  json sensor_ids = json::array();
  AppendNamedObservation(values, sensor_ids, "ballistic_actual",
                         {time_s, altitude_m, mach, alpha, dynamic_pressure},
                         frame_index, relative_noise * 0.25);
  AppendNamedObservation(values, sensor_ids, "pressure_actual",
                         project_field("pressure", pressure.values), frame_index, relative_noise);
  AppendNamedObservation(values, sensor_ids, "heatflux_actual",
                         project_field("heatflux", heatflux.values), frame_index, relative_noise);
  AppendNamedObservation(values, sensor_ids, "strain_actual",
                         project_field("strain", strain.values), frame_index, relative_noise);
  AppendNamedObservation(values, sensor_ids, "temperature_actual",
                         project_field("temperature", temperature.values), frame_index, relative_noise);

  return json{{"frame_contract", "ObservationSnapshot.v1"},
              {"contract_id", "platform.observation_snapshot.v1"},
              {"port_id", "observation.actual"},
              {"representation", "inline_sensor_vector"},
              {"sensor_ids", sensor_ids},
              {"values", values},
              {"sensor_count", values.size()},
              {"frame_index", frame_index},
              {"sample_time_s", time_s},
              {"input_status", input_status},
              {"input_exhausted", input_exhausted},
              {"source_operator_id", NodeString(request, "operator_id")},
              {"model_evidence",
               {{"source", "database_replay_derived_sensor_observation"},
                {"role", "online_measurement_source"},
                {"dataset_resource_id", "dataset.trajectory.replay.primary"},
                {"replay_ref", PathText(replay_path)},
                {"trajectory_id", replay_metadata.value("trajectory_id", std::string())},
                {"input_status", input_status},
                {"input_exhausted", input_exhausted},
                {"replay_sample_count", samples.size()},
                {"replay_time_span_s", {{"first", replay_first_time_s},
                                         {"last", replay_last_time_s}}},
                {"runtime_time", RuntimeTimeEvidence(request)},
                {"selected_sample", sample},
                {"measurement_noise", {{"kind", "deterministic_relative"},
                                         {"relative_noise", relative_noise}}},
                {"coefficient_models",
                 {{"pressure", pressure.evidence},
                  {"heatflux", heatflux.evidence},
                  {"strain", strain.evidence},
                  {"temperature", temperature.evidence}}}}},
              {"asset_evidence", {{"resource_refs", ResourceRefs(request)},
                                   {"resource_hash", Digest64(request.value("resource_locks", json::object()))}}}};
}

std::vector<double> FindDoubleArrayByKeysRecursive(const json& value,
                                                   const std::vector<std::string>& keys,
                                                   int depth = 0) {
  if (depth > 12) {
    return {};
  }
  if (value.is_object()) {
    for (const std::string& key : keys) {
      if (value.contains(key)) {
        const json& item = value.at(key);
        if (item.is_array()) {
          return item.get<std::vector<double>>();
        }
        if (item.is_object() && item.contains("coefficients") &&
            item.at("coefficients").is_array()) {
          return item.at("coefficients").get<std::vector<double>>();
        }
      }
    }
    for (auto it = value.begin(); it != value.end(); ++it) {
      if (auto found = FindDoubleArrayByKeysRecursive(it.value(), keys, depth + 1);
          !found.empty()) {
        return found;
      }
    }
  } else if (value.is_array()) {
    for (const json& item : value) {
      if (auto found = FindDoubleArrayByKeysRecursive(item, keys, depth + 1);
          !found.empty()) {
        return found;
      }
    }
  }
  return {};
}

void CollectObservationValuesRecursive(const json& value,
                                       const std::vector<std::string>& accepted_ports,
                                       std::vector<double>& values,
                                       int depth = 0) {
  if (depth > 16) {
    return;
  }
  if (value.is_object()) {
    const bool is_observation =
        value.value("frame_contract", std::string()) == "ObservationSnapshot.v1";
    const std::string port_id = value.value("port_id", std::string());
    const bool accepted = accepted_ports.empty() ||
                          std::find(accepted_ports.begin(), accepted_ports.end(), port_id) !=
                              accepted_ports.end();
    if (is_observation && accepted) {
      std::vector<double> observation_values = JsonDoubleArray(value, "values");
      values.insert(values.end(), observation_values.begin(), observation_values.end());
    }
    for (auto it = value.begin(); it != value.end(); ++it) {
      CollectObservationValuesRecursive(it.value(), accepted_ports, values, depth + 1);
    }
  } else if (value.is_array()) {
    for (const json& item : value) {
      CollectObservationValuesRecursive(item, accepted_ports, values, depth + 1);
    }
  }
}

struct CompositePfLayout {
  std::size_t pressure_offset = 5;
  std::size_t heatflux_offset = 5;
  std::size_t strain_offset = 5;
  std::size_t temperature_offset = 5;
  std::size_t pressure_count = 0;
  std::size_t heatflux_count = 0;
  std::size_t strain_count = 0;
  std::size_t temperature_count = 0;
};

void AppendCoefficients(std::vector<double>& state,
                        CompositePfLayout& layout,
                        const std::string& field_name,
                        std::vector<double> coefficients) {
  const std::size_t expected =
      static_cast<std::size_t>(std::max(1, CoefficientCountForField(field_name)));
  coefficients = NormalizeVectorSize(std::move(coefficients), expected);
  if (field_name == "pressure") {
    layout.pressure_offset = state.size();
    layout.pressure_count = expected;
  } else if (field_name == "heatflux") {
    layout.heatflux_offset = state.size();
    layout.heatflux_count = expected;
  } else if (field_name == "strain") {
    layout.strain_offset = state.size();
    layout.strain_count = expected;
  } else if (field_name == "temperature") {
    layout.temperature_offset = state.size();
    layout.temperature_count = expected;
  }
  state.insert(state.end(), coefficients.begin(), coefficients.end());
}

std::vector<double> SliceVector(const std::vector<double>& state,
                                std::size_t offset,
                                std::size_t count) {
  if (offset >= state.size()) {
    return std::vector<double>(count, 0.0);
  }
  const std::size_t actual_count = std::min(count, state.size() - offset);
  std::vector<double> result(state.begin() + static_cast<std::ptrdiff_t>(offset),
                             state.begin() + static_cast<std::ptrdiff_t>(offset + actual_count));
  while (result.size() < count) {
    result.push_back(0.0);
  }
  return result;
}

std::vector<double> ObservationFromCompositeState(const std::vector<double>& state,
                                                  const CompositePfLayout& layout) {
  std::vector<double> observation;
  observation.reserve(160);
  for (std::size_t i = 0; i < std::min<std::size_t>(5, state.size()); ++i) {
    observation.push_back(state[i]);
  }
  const std::vector<std::pair<std::string, std::vector<double>>> field_coefficients = {
      {"pressure", SliceVector(state, layout.pressure_offset, layout.pressure_count)},
      {"heatflux", SliceVector(state, layout.heatflux_offset, layout.heatflux_count)},
      {"strain", SliceVector(state, layout.strain_offset, layout.strain_count)},
      {"temperature", SliceVector(state, layout.temperature_offset, layout.temperature_count)}};
  for (const auto& item : field_coefficients) {
    const std::string model_name = ObservationModelNameForField(item.first);
    const LegacyBpnnModel& obs_model = RequireBpnnModel(model_name);
    std::vector<double> coefficients = NormalizeVectorSize(item.second, obs_model.input_dim());
    const std::vector<double> projected = PredictWithBpnn(obs_model, coefficients);
    observation.insert(observation.end(), projected.begin(), projected.end());
  }
  return observation;
}

std::vector<double> BuildObservationSigma(const std::vector<double>& actual_observation) {
  std::vector<double> sigma;
  sigma.reserve(actual_observation.size());
  for (const double value : actual_observation) {
    sigma.push_back(std::max(std::abs(value) * 0.03, 1.0e-3));
  }
  return sigma;
}

json CompositeStateComponents(const std::vector<double>& state,
                              const CompositePfLayout& layout) {
  const json ballistic =
      json{{"time_s", state.size() > 0 ? state[0] : 0.0},
           {"h", state.size() > 1 ? state[1] : 0.0},
           {"ma", state.size() > 2 ? state[2] : 0.0},
           {"alpha", state.size() > 3 ? state[3] : 0.0},
           {"q", state.size() > 4 ? state[4] : 0.0}};
  return json{{"ballistic", ballistic},
              {"pressure_coefficients",
               SliceVector(state, layout.pressure_offset, layout.pressure_count)},
              {"heatflux_coefficients",
               SliceVector(state, layout.heatflux_offset, layout.heatflux_count)},
              {"strain_coefficients",
               SliceVector(state, layout.strain_offset, layout.strain_count)},
              {"temperature_coefficients",
               SliceVector(state, layout.temperature_offset, layout.temperature_count)}};
}

std::vector<double> BuildCompositePriorState(const json& upstream,
                                             CompositePfLayout& layout,
                                             const TypedInputContext* typed_inputs = nullptr) {
  std::vector<double> state;
  state.reserve(32);
  if (auto typed_state = TypedBallisticState(typed_inputs)) {
    state.insert(state.end(), typed_state->begin(), typed_state->end());
  } else {
    state.push_back(FindOptionalNumberRecursive(upstream, {"time", "time_s"}).value_or(0.0));
    state.push_back(FindOptionalNumberRecursive(upstream, {"h", "altitude_m", "height_m"}).value_or(0.0));
    state.push_back(FindOptionalNumberRecursive(upstream, {"ma", "mach", "Mach"}).value_or(0.0));
    state.push_back(FindOptionalNumberRecursive(upstream, {"alpha", "alpha_deg"}).value_or(0.0));
    state.push_back(FindOptionalNumberRecursive(upstream, {"q", "dynamic_pressure"}).value_or(0.0));
  }
  std::string source_key;
  auto coefficients_for = [&](const std::string& field_name,
                              const std::vector<std::string>& ports,
                              const std::vector<std::string>& json_keys) {
    std::vector<double> values =
        TypedFieldCoefficients(typed_inputs, field_name, ports, &source_key);
    if (!values.empty()) {
      return values;
    }
    return FindCoefficientsForFieldRecursive(upstream, field_name, json_keys);
  };
  AppendCoefficients(state, layout, "pressure",
                     coefficients_for("pressure",
                                      {"state.pressure.next", "state.pressure", "state.pressure.coef",
                                       "state.posterior", "state.prior"},
                                      {"state.pressure.next", "state.pressure", "pressure_coefficients"}));
  AppendCoefficients(state, layout, "heatflux",
                     coefficients_for("heatflux",
                                      {"state.heatflux.next", "state.heatflux", "state.heatflux.coef",
                                       "state.posterior", "state.prior"},
                                      {"state.heatflux.next", "state.heatflux", "heatflux_coefficients"}));
  AppendCoefficients(state, layout, "strain",
                     coefficients_for("strain",
                                      {"state.strain.next", "state.strain", "state.strain.coef",
                                       "state.posterior", "state.prior"},
                                      {"state.strain.next", "state.strain", "strain_coefficients"}));
  AppendCoefficients(state, layout, "temperature",
                     coefficients_for("temperature",
                                      {"state.temperature.next", "state.temperature", "state.temperature.coef",
                                       "state.posterior", "state.prior"},
                                      {"state.temperature.next", "state.temperature", "temperature_coefficients"}));
  return state;
}

int CountFrameContracts(const json& value, const std::string& frame_contract, int depth = 0) {
  if (depth > 16) {
    return 0;
  }
  int count = 0;
  if (value.is_object()) {
    if (value.contains("frame_contract") && value.at("frame_contract").is_string() &&
        value.at("frame_contract").get<std::string>() == frame_contract) {
      ++count;
    }
    for (auto it = value.begin(); it != value.end(); ++it) {
      count += CountFrameContracts(it.value(), frame_contract, depth + 1);
    }
  } else if (value.is_array()) {
    for (const json& item : value) {
      count += CountFrameContracts(item, frame_contract, depth + 1);
    }
  }
  return count;
}

json ParticleFilterUpdate(const json& request,
                          const TypedInputContext* typed_inputs = nullptr) {
  const json upstream = PayloadUpstream(request);
  CompositePfLayout layout;
  const std::vector<double> prior_state =
      BuildCompositePriorState(upstream, layout, typed_inputs);
  const std::vector<std::string> predicted_ports = {
      "observation.ballistic",
      "observation.pressure",
      "observation.heatflux",
      "observation.strain",
      "observation.temperature"};
  std::vector<double> predicted_observation =
      TypedObservationValues(typed_inputs, predicted_ports);
  const bool predicted_from_typed = !predicted_observation.empty();
  if (predicted_observation.empty()) {
    CollectObservationValuesRecursive(upstream, predicted_ports, predicted_observation);
  }
  const std::vector<std::string> actual_ports = {
      "observation.actual",
      "sensor.actual",
      "sensor.measurement"};
  std::vector<double> actual_observation =
      TypedObservationValues(typed_inputs, actual_ports);
  const bool actual_from_typed = !actual_observation.empty();
  if (actual_observation.empty()) {
    CollectObservationValuesRecursive(upstream, actual_ports, actual_observation);
  }
  std::string actual_source = "upstream_actual_observation";
  if (actual_from_typed) {
    actual_source = "typed_input_observation";
  }
  if (actual_observation.empty()) {
    actual_observation = predicted_observation;
    actual_source = "predicted_observation_as_actual_fallback";
  }
  if (actual_observation.empty()) {
    actual_observation = ObservationFromCompositeState(prior_state, layout);
    actual_source = "observation_model_from_prior_fallback";
  }
  const std::vector<double> observation_sigma = BuildObservationSigma(actual_observation);
  const int requested_particles = static_cast<int>(
      FindOptionalNumberRecursive(request, {"min_sample_count", "particle_count"}).value_or(128.0));
  const unsigned int seed = static_cast<unsigned int>(
      std::max(1.0, FindOptionalNumberRecursive(request, {"seed"}).value_or(20260613.0)));
  field_alg::ParticleFilterCoreInput typed_input;
  typed_input.prior_state = prior_state;
  typed_input.actual_observation = actual_observation;
  typed_input.observation_sigma = observation_sigma;
  typed_input.observation_model =
      [&layout](const std::vector<double>& state) {
        return ObservationFromCompositeState(state, layout);
      };
  typed_input.requested_particle_count = requested_particles;
  typed_input.seed = seed;
  const field_alg::LocalPfResult pf_result =
      g_bundle_context.pf_session.Update(typed_input);
  const std::vector<double>& posterior_state =
      pf_result.posterior_state.empty() ? prior_state : pf_result.posterior_state;
  const json components = CompositeStateComponents(posterior_state, layout);
  const int observation_count =
      CountFrameContracts(upstream, "ObservationSnapshot.v1") +
      static_cast<int>(predicted_from_typed ? predicted_ports.size() : 0);
  const double normalized_ess =
      pf_result.diagnostics.particle_count <= 0
          ? 0.0
          : pf_result.diagnostics.effective_sample_size /
                static_cast<double>(pf_result.diagnostics.particle_count);
  return json{{"frame_contract", "StateSnapshot.v1"},
              {"contract_id", "platform.state_snapshot.v1"},
              {"port_id", "state.posterior"},
              {"representation", "composite_pf_state"},
              {"state_vector", posterior_state},
              {"state_vector_layout",
               {{"ballistic", {{"offset", 0}, {"count", 5}}},
                {"pressure_coefficients",
                 {{"offset", layout.pressure_offset}, {"count", layout.pressure_count}}},
                {"heatflux_coefficients",
                 {{"offset", layout.heatflux_offset}, {"count", layout.heatflux_count}}},
                {"strain_coefficients",
                 {{"offset", layout.strain_offset}, {"count", layout.strain_count}}},
                {"temperature_coefficients",
                 {{"offset", layout.temperature_offset}, {"count", layout.temperature_count}}}}},
              {"values", {{"ballistic", components.at("ballistic")}}},
              {"components", components},
              {"filter_status", "posterior_estimated_by_legacy_simple_pf"},
              {"observation_count", observation_count},
              {"observation_summary",
               {{"actual_source", actual_source},
                {"actual_count", actual_observation.size()},
                {"predicted_count", predicted_observation.size()},
                {"actual_preview", PreviewValues(actual_observation)},
                {"predicted_preview", PreviewValues(predicted_observation)},
                {"sigma_preview", PreviewValues(observation_sigma)}}},
              {"uncertainty",
               {{"representation", "particle_ensemble_summary"},
                {"requested_min_sample_count", requested_particles},
                {"particle_count", pf_result.diagnostics.particle_count},
                {"effective_sample_size", pf_result.diagnostics.effective_sample_size},
                {"normalized_effective_sample_size", normalized_ess},
                {"resampled", pf_result.diagnostics.resampled},
                {"step_index", pf_result.diagnostics.step_index},
                {"max_abs_residual", pf_result.diagnostics.max_abs_residual},
                {"residual_preview", pf_result.diagnostics.residual_preview}}},
              {"model_evidence",
               {{"source", "legacy_simple_pf_migrated_to_reentry_field_dll"},
                {"role", "filter_update"},
                {"note", "Stateful particle filter session migrated from runtime-private SimplePF semantics without cross-repo source dependency"},
                {"upstream_hash", Digest64(upstream)},
                {"typed_input",
                 typed_inputs != nullptr ? TypedInputEvidence(*typed_inputs) : json::object()},
                {"runtime_time", RuntimeTimeEvidence(request)}}},
              {"asset_evidence", {{"resource_refs", ResourceRefs(request)},
                                   {"resource_hash", Digest64(request.value("resource_locks", json::object()))}}},
              {"source_operator_id", NodeString(request, "operator_id")}};
}

double RuntimeOutputTimeS(const json& request) {
  return FindOptionalNumberRecursive(RuntimeTimeEvidence(request),
                                     {"public_output_time_s", "source_time_s", "run_time_s", "time_s"})
      .value_or(static_cast<double>(request.value("loop_iteration_index", 0)));
}

FeFrameHeader TypedFrameHeader(const char* schema_id,
                               const char* contract_id,
                               const json& request) {
  FeFrameHeader header{};
  header.schema_id = StringLiteralRef(schema_id);
  header.contract_id = StringLiteralRef(contract_id);
  header.time_s = RuntimeOutputTimeS(request);
  header.sequence = static_cast<std::uint64_t>(
      std::max(0, request.value("loop_iteration_index", 0)));
  const json runtime_time = RuntimeTimeEvidence(request);
  if (runtime_time.is_object() && runtime_time.contains("stamp_ns") &&
      runtime_time.at("stamp_ns").is_number_unsigned()) {
    header.stamp_ns = runtime_time.at("stamp_ns").get<std::uint64_t>();
  }
  return header;
}

std::vector<double> NumericPayloadValues(const json& payload) {
  if (!payload.is_object()) {
    return {};
  }
  for (const char* key : {"values", "coefficients", "state_vector"}) {
    if (payload.contains(key) && payload.at(key).is_array()) {
      return payload.at(key).get<std::vector<double>>();
    }
  }
  return {};
}

template <typename BoundedArray>
void FillBoundedArray(const std::vector<double>& values, BoundedArray& out) {
  const std::size_t capacity = sizeof(out.values) / sizeof(out.values[0]);
  const std::size_t count = std::min(values.size(), capacity);
  for (std::size_t i = 0; i < count; ++i) {
    out.values[i] = values[i];
  }
  out.size = static_cast<std::uint32_t>(count);
}

template <typename Frame>
Frame MakeBoundedVectorFrame(const json& request,
                             const json& payload,
                             const char* schema_id,
                             const char* contract_id) {
  Frame frame{};
  frame.header = TypedFrameHeader(schema_id, contract_id, request);
  frame.uncertainty.kind = FE_UNCERTAINTY_NONE;
  FillBoundedArray(NumericPayloadValues(payload), frame.value);
  return frame;
}

template <typename Frame>
void AddTypedFrameOutput(
    const flightenv::platform::AdapterTypedExecuteRequestV2* typed_request,
    const json& request,
    std::vector<flightenv::platform::AdapterTypedBufferView>& outputs,
    const Frame& frame,
    const char* port_id,
    const char* schema_id,
    const char* dto_name,
    const char* layout_id,
    const char* format) {
  const json& node = request.contains("node") && request.at("node").is_object()
                         ? request.at("node")
                         : request;
  const std::string node_id =
      node.is_object() && node.contains("node_id") ? node.value("node_id", "") : "";
  flightenv::platform::AdapterTypedBufferView allocation_request{};
  allocation_request.node_id = node_id.c_str();
  allocation_request.port_id = port_id;
  allocation_request.byte_size = sizeof(Frame);
  allocation_request.dtype = flightenv::platform::AdapterScalarDType::UInt8;
  allocation_request.rank = 1;
  allocation_request.shape[0] = sizeof(Frame);
  allocation_request.schema_id = schema_id;
  allocation_request.dto_name = dto_name;
  allocation_request.layout_id = layout_id;
  allocation_request.format = format;
  allocation_request.flags =
      flightenv::platform::AdapterTypedBufferFlagReadOnly |
      flightenv::platform::AdapterTypedBufferFlagHasShadowArtifact;

  flightenv::platform::AdapterTypedBufferView allocated{};
  const flightenv::platform::AdapterAbiStatus allocation_status =
      typed_request->allocator.allocate(
          typed_request->allocator.user, &allocation_request, &allocated);
  if (allocation_status != flightenv::platform::AdapterAbiStatus::Ok ||
      allocated.data == nullptr ||
      allocated.byte_size < sizeof(Frame)) {
    throw std::runtime_error(std::string("runtime typed output allocation failed for ") + port_id);
  }
  std::memcpy(allocated.data, &frame, sizeof(Frame));

  flightenv::platform::AdapterTypedBufferView descriptor = allocated;
  descriptor.buffer_id = DuplicateCString(allocated.buffer_id ? allocated.buffer_id : "");
  descriptor.node_id = nullptr;
  descriptor.port_id = port_id;
  descriptor.schema_id = schema_id;
  descriptor.dto_name = dto_name;
  descriptor.layout_id = layout_id;
  descriptor.format = format;
  descriptor.flags =
      flightenv::platform::AdapterTypedBufferFlagRuntimeOwned |
      flightenv::platform::AdapterTypedBufferFlagReadOnly |
      flightenv::platform::AdapterTypedBufferFlagHasShadowArtifact;
  outputs.push_back(descriptor);
}

void AddTypedVectorOutput(
    const flightenv::platform::AdapterTypedExecuteRequestV2* typed_request,
    const json& request,
    std::vector<flightenv::platform::AdapterTypedBufferView>& outputs,
    const std::vector<double>& values,
    const char* port_id,
    const char* schema_id,
    const char* dto_name,
    const char* layout_id,
    const char* format) {
  if (values.empty()) {
    throw std::runtime_error(std::string("typed vector output is empty for ") + port_id);
  }
  const json& node = request.contains("node") && request.at("node").is_object()
                         ? request.at("node")
                         : request;
  const std::string node_id =
      node.is_object() && node.contains("node_id") ? node.value("node_id", "") : "";
  flightenv::platform::AdapterTypedBufferView allocation_request{};
  allocation_request.node_id = node_id.c_str();
  allocation_request.port_id = port_id;
  allocation_request.byte_size =
      static_cast<std::uint64_t>(values.size() * sizeof(double));
  allocation_request.dtype = flightenv::platform::AdapterScalarDType::Float64;
  allocation_request.rank = 1;
  allocation_request.shape[0] = static_cast<std::uint64_t>(values.size());
  allocation_request.schema_id = schema_id;
  allocation_request.dto_name = dto_name;
  allocation_request.layout_id = layout_id;
  allocation_request.format = format;
  allocation_request.flags =
      flightenv::platform::AdapterTypedBufferFlagReadOnly |
      flightenv::platform::AdapterTypedBufferFlagHasShadowArtifact;

  flightenv::platform::AdapterTypedBufferView allocated{};
  const flightenv::platform::AdapterAbiStatus allocation_status =
      typed_request->allocator.allocate(
          typed_request->allocator.user, &allocation_request, &allocated);
  if (allocation_status != flightenv::platform::AdapterAbiStatus::Ok ||
      allocated.data == nullptr ||
      allocated.byte_size < allocation_request.byte_size) {
    throw std::runtime_error(std::string("runtime typed vector allocation failed for ") + port_id);
  }
  std::memcpy(allocated.data, values.data(), static_cast<std::size_t>(allocation_request.byte_size));

  flightenv::platform::AdapterTypedBufferView descriptor = allocated;
  descriptor.buffer_id = DuplicateCString(allocated.buffer_id ? allocated.buffer_id : "");
  descriptor.node_id = nullptr;
  descriptor.port_id = port_id;
  descriptor.schema_id = schema_id;
  descriptor.dto_name = dto_name;
  descriptor.layout_id = layout_id;
  descriptor.format = format;
  descriptor.flags =
      flightenv::platform::AdapterTypedBufferFlagRuntimeOwned |
      flightenv::platform::AdapterTypedBufferFlagReadOnly |
      flightenv::platform::AdapterTypedBufferFlagHasShadowArtifact;
  outputs.push_back(descriptor);
}

FeStringRef FailureDecisionLiteral(bool failed) {
  return failed ? StringLiteralRef("failed") : StringLiteralRef("ok");
}

FeStringRef RiskLevelLiteral(double risk) {
  if (risk >= 0.8) return StringLiteralRef("high");
  if (risk >= 0.5) return StringLiteralRef("medium");
  return StringLiteralRef("low");
}

FeFrameReentryShellFailureDecisionV1 ShellDecisionFrame(const json& request,
                                                        const json& payload) {
  FeFrameReentryShellFailureDecisionV1 frame{};
  frame.header = TypedFrameHeader("reentry.shell_failure_decision.v1",
                                  "reentry.shell_failure_decision.v1",
                                  request);
  frame.uncertainty.kind = FE_UNCERTAINTY_SUMMARY;
  frame.uncertainty.confidence = 0.95;
  const bool failed = payload.value("failed", false);
  const double risk = payload.value("risk", 0.0);
  frame.value.decision = FailureDecisionLiteral(failed);
  frame.value.risk_level = RiskLevelLiteral(risk);
  frame.value.first_exceed_time_s = RuntimeOutputTimeS(request);
  frame.value.first_exceed_location_ref = StringLiteralRef("");
  frame.value.margin = 1.0 - risk;
  frame.value.confidence = 0.95;
  return frame;
}

FeFrameReentryStructureFailureDecisionV1 StructureDecisionFrame(const json& request,
                                                                const json& payload) {
  FeFrameReentryStructureFailureDecisionV1 frame{};
  frame.header = TypedFrameHeader("reentry.structure_failure_decision.v1",
                                  "reentry.structure_failure_decision.v1",
                                  request);
  frame.uncertainty.kind = FE_UNCERTAINTY_SUMMARY;
  frame.uncertainty.confidence = 0.95;
  const bool failed = payload.value("failed", false);
  const double risk = payload.value("risk", 0.0);
  frame.value.decision = FailureDecisionLiteral(failed);
  frame.value.risk_level = RiskLevelLiteral(risk);
  frame.value.first_exceed_time_s = RuntimeOutputTimeS(request);
  frame.value.first_exceed_location_ref = StringLiteralRef("");
  frame.value.margin = 1.0 - risk;
  frame.value.confidence = 0.95;
  return frame;
}

FeFrameReentryVehicleRemainingLifeEstimateV1 RemainingLifeFrame(const json& request,
                                                                const json& payload) {
  FeFrameReentryVehicleRemainingLifeEstimateV1 frame{};
  frame.header = TypedFrameHeader("reentry.vehicle_remaining_life_estimate.v1",
                                  "reentry.vehicle_remaining_life_estimate.v1",
                                  request);
  frame.uncertainty.kind = FE_UNCERTAINTY_SUMMARY;
  frame.uncertainty.confidence = 0.95;
  const bool failed = payload.value("failed", false);
  frame.value.decision = FailureDecisionLiteral(failed);
  frame.value.remaining_life_s =
      FindOptionalNumberRecursive(payload, {"remaining_life_s"}).value_or(0.0);
  frame.value.first_exceed_time_s =
      FindOptionalNumberRecursive(payload, {"first_failure_time_s", "first_exceed_time_s"})
          .value_or(RuntimeOutputTimeS(request) + frame.value.remaining_life_s);
  frame.value.first_exceed_location_ref = StringLiteralRef("");
  frame.value.limiting_component = StringLiteralRef("");
  frame.value.limiting_criterion = StringLiteralRef("");
  frame.value.confidence = 0.95;
  return frame;
}

FeFrameReentryVehicleHealthRollupV1 HealthRollupFrame(const json& request,
                                                       const json& payload) {
  FeFrameReentryVehicleHealthRollupV1 frame{};
  frame.header = TypedFrameHeader("reentry.vehicle_health_rollup.v1",
                                  "reentry.vehicle_health_rollup.v1",
                                  request);
  frame.uncertainty.kind = FE_UNCERTAINTY_SUMMARY;
  frame.uncertainty.confidence = 0.95;
  const bool failed = payload.value("failed", false);
  const double risk = Clamp01(payload.value("risk", 0.0));
  frame.value.decision = FailureDecisionLiteral(failed);
  frame.value.first_exceed_time_s = RuntimeOutputTimeS(request);
  frame.value.first_exceed_location_ref = StringLiteralRef("");
  frame.value.health_score =
      FindOptionalNumberRecursive(payload, {"health_score"}).value_or(1.0 - risk);
  frame.value.risk_level = RiskLevelLiteral(risk);
  frame.value.remaining_life_s =
      FindOptionalNumberRecursive(payload, {"remaining_life_s"}).value_or(0.0);
  frame.value.shell_risk =
      FindOptionalNumberRecursive(payload, {"shell_risk"}).value_or(risk);
  frame.value.structure_risk =
      FindOptionalNumberRecursive(payload, {"structure_risk"}).value_or(risk);
  frame.value.confidence = 0.95;
  return frame;
}

void AddTypedOutputsForLifecycleResult(
    const flightenv::platform::AdapterTypedExecuteRequestV2* typed_request,
    const json& request,
    const json& result,
    std::vector<flightenv::platform::AdapterTypedBufferView>& outputs) {
  const json port_outputs = result.value("outputs", json::object());
  if (!port_outputs.is_object()) {
    return;
  }
  const auto add_if_present = [&](const char* port_id, auto build_frame,
                                  const char* schema_id,
                                  const char* dto_name,
                                  const char* layout_id,
                                  const char* format) {
    if (!port_outputs.contains(port_id) || !port_outputs.at(port_id).is_object()) {
      return;
    }
    AddTypedFrameOutput(typed_request, request, outputs,
                        build_frame(request, port_outputs.at(port_id)),
                        port_id, schema_id, dto_name, layout_id, format);
  };

  add_if_present(
      "state.pressure.next",
      [](const json& req, const json& payload) {
        return MakeBoundedVectorFrame<FeFrameReentryAeroPressureCoefV1>(
            req, payload, "reentry.aero_pressure_coef.v1", "reentry.aero_pressure_coef.v1");
      },
      "reentry.aero_pressure_coef.v1", "FeFrameReentryAeroPressureCoefV1",
      "basis.aero_pressure", "fe_frame_reentry_aero_pressure_coef_v1.binary.v1");
  add_if_present(
      "state.heatflux.next",
      [](const json& req, const json& payload) {
        return MakeBoundedVectorFrame<FeFrameReentryAeroHeatfluxCoefV1>(
            req, payload, "reentry.aero_heatflux_coef.v1", "reentry.aero_heatflux_coef.v1");
      },
      "reentry.aero_heatflux_coef.v1", "FeFrameReentryAeroHeatfluxCoefV1",
      "basis.aero_heatflux", "fe_frame_reentry_aero_heatflux_coef_v1.binary.v1");
  add_if_present(
      "state.strain.next",
      [](const json& req, const json& payload) {
        return MakeBoundedVectorFrame<FeFrameReentryStructureStrainCoefV1>(
            req, payload, "reentry.structure_strain_coef.v1", "reentry.structure_strain_coef.v1");
      },
      "reentry.structure_strain_coef.v1", "FeFrameReentryStructureStrainCoefV1",
      "basis.structure_strain", "fe_frame_reentry_structure_strain_coef_v1.binary.v1");
  add_if_present(
      "state.temperature.next",
      [](const json& req, const json& payload) {
        return MakeBoundedVectorFrame<FeFrameReentryStructureTemperatureCoefV1>(
            req, payload, "reentry.structure_temperature_coef.v1", "reentry.structure_temperature_coef.v1");
      },
      "reentry.structure_temperature_coef.v1", "FeFrameReentryStructureTemperatureCoefV1",
      "basis.structure_temperature", "fe_frame_reentry_structure_temperature_coef_v1.binary.v1");

  add_if_present(
      "observation.ballistic",
      [](const json& req, const json& payload) {
        return MakeBoundedVectorFrame<FeFrameReentryBallisticObservationV1>(
            req, payload, "reentry.ballistic_observation.v1", "reentry.ballistic_observation.v1");
      },
      "reentry.ballistic_observation.v1", "FeFrameReentryBallisticObservationV1",
      "reentry.ballistic_observation.v1", "fe_frame_reentry_ballistic_observation_v1.binary.v1");
  add_if_present(
      "observation.pressure",
      [](const json& req, const json& payload) {
        return MakeBoundedVectorFrame<FeFrameReentryPressureSensorObservationV1>(
            req, payload, "reentry.pressure_sensor_observation.v1", "reentry.pressure_sensor_observation.v1");
      },
      "reentry.pressure_sensor_observation.v1", "FeFrameReentryPressureSensorObservationV1",
      "sensor.pressure", "fe_frame_reentry_pressure_sensor_observation_v1.binary.v1");
  add_if_present(
      "observation.heatflux",
      [](const json& req, const json& payload) {
        return MakeBoundedVectorFrame<FeFrameReentryHeatfluxSensorObservationV1>(
            req, payload, "reentry.heatflux_sensor_observation.v1", "reentry.heatflux_sensor_observation.v1");
      },
      "reentry.heatflux_sensor_observation.v1", "FeFrameReentryHeatfluxSensorObservationV1",
      "sensor.heatflux", "fe_frame_reentry_heatflux_sensor_observation_v1.binary.v1");
  add_if_present(
      "observation.strain",
      [](const json& req, const json& payload) {
        return MakeBoundedVectorFrame<FeFrameReentryStrainSensorObservationV1>(
            req, payload, "reentry.strain_sensor_observation.v1", "reentry.strain_sensor_observation.v1");
      },
      "reentry.strain_sensor_observation.v1", "FeFrameReentryStrainSensorObservationV1",
      "sensor.strain", "fe_frame_reentry_strain_sensor_observation_v1.binary.v1");
  add_if_present(
      "observation.temperature",
      [](const json& req, const json& payload) {
        return MakeBoundedVectorFrame<FeFrameReentryTemperatureSensorObservationV1>(
            req, payload, "reentry.temperature_sensor_observation.v1", "reentry.temperature_sensor_observation.v1");
      },
      "reentry.temperature_sensor_observation.v1", "FeFrameReentryTemperatureSensorObservationV1",
      "sensor.temperature", "fe_frame_reentry_temperature_sensor_observation_v1.binary.v1");

  if (port_outputs.contains("observation.actual")) {
    AddTypedVectorOutput(typed_request, request, outputs,
                         NumericPayloadValues(port_outputs.at("observation.actual")),
                         "observation.actual",
                         "platform.observation_snapshot.v1",
                         "FeFramePlatformObservationSnapshotV1",
                         "platform.observation_snapshot",
                         "platform_observation_snapshot.float64_vector.v1");
  }
  if (port_outputs.contains("state.posterior")) {
    AddTypedVectorOutput(typed_request, request, outputs,
                         NumericPayloadValues(port_outputs.at("state.posterior")),
                         "state.posterior",
                         "platform.state_snapshot.v1",
                         "FeFramePlatformStateSnapshotV1",
                         "platform.state_snapshot",
                         "platform_state_snapshot.float64_vector.v1");
  }

  add_if_present("qoi.shell_failure", ShellDecisionFrame,
                 "reentry.shell_failure_decision.v1",
                 "FeFrameReentryShellFailureDecisionV1",
                 "qoi.shell_failure",
                 "fe_frame_reentry_shell_failure_decision_v1.binary.v1");
  add_if_present("qoi.structure_failure", StructureDecisionFrame,
                 "reentry.structure_failure_decision.v1",
                 "FeFrameReentryStructureFailureDecisionV1",
                 "qoi.structure_failure",
                 "fe_frame_reentry_structure_failure_decision_v1.binary.v1");
  add_if_present("qoi.remaining_life", RemainingLifeFrame,
                 "reentry.vehicle_remaining_life_estimate.v1",
                 "FeFrameReentryVehicleRemainingLifeEstimateV1",
                 "qoi.remaining_life",
                 "fe_frame_reentry_vehicle_remaining_life_estimate_v1.binary.v1");
  add_if_present("qoi.health_rollup", HealthRollupFrame,
                 "reentry.vehicle_health_rollup.v1",
                 "FeFrameReentryVehicleHealthRollupV1",
                 "qoi.health_rollup",
                 "fe_frame_reentry_vehicle_health_rollup_v1.binary.v1");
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

flightenv::platform::AdapterAbiStatus CallTypedExecute(
    AdapterHandle* handle,
    const flightenv::platform::AdapterTypedExecuteRequestV2* typed_request,
    flightenv::platform::AdapterTypedExecuteResultV2* typed_result) {
  std::vector<flightenv::platform::AdapterTypedBufferView> outputs;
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
    const TypedInputContext typed_inputs =
        flightenv::reentry::adapter::BuildTypedInputContext(typed_request);

    json lifecycle_result = LifecycleResult(handle, request, "execute", &typed_inputs);
    AddTypedOutputsForLifecycleResult(typed_request, request, lifecycle_result, outputs);
    lifecycle_result["adapter_typed_abi_v2"] = true;
    lifecycle_result["adapter_typed_input_count"] = typed_request->input_count;
    lifecycle_result["adapter_typed_input_decoded_count"] = typed_inputs.decoded_ports.size();
    lifecycle_result["adapter_typed_input_consumed_count"] = typed_inputs.consumed_ports.size();
    lifecycle_result["adapter_typed_input_evidence"] = TypedInputEvidence(typed_inputs);
    lifecycle_result["adapter_typed_output_count"] = outputs.size();

    const json response = Ok(std::move(lifecycle_result));
    typed_result->abi_version = flightenv::platform::kAdapterTypedAbiVersion;
    typed_result->response_json = DuplicateCString(CompactJsonText(response));
    typed_result->output_count = static_cast<std::uint64_t>(outputs.size());
    if (outputs.empty()) {
      typed_result->outputs = nullptr;
    } else {
      typed_result->outputs =
          new flightenv::platform::AdapterTypedBufferView[outputs.size()];
      for (std::size_t i = 0; i < outputs.size(); ++i) {
        typed_result->outputs[i] = outputs[i];
      }
    }
    return flightenv::platform::AdapterAbiStatus::Ok;
  } catch (const std::exception& ex) {
    for (flightenv::platform::AdapterTypedBufferView& output : outputs) {
      delete[] const_cast<char*>(output.buffer_id);
      output.buffer_id = nullptr;
    }
    if (typed_result != nullptr) {
      typed_result->abi_version = flightenv::platform::kAdapterTypedAbiVersion;
      typed_result->response_json = DuplicateCString(CompactJsonText(Fail(ex.what())));
      typed_result->outputs = nullptr;
      typed_result->output_count = 0;
    }
    return flightenv::platform::AdapterAbiStatus::FatalError;
  }
}

json ExecuteOperator(const json& request,
                     const TypedInputContext* typed_inputs = nullptr) {
  const field_ops::FieldOperatorKernel kernel{
      &PredictRelationCoefficients,
      &CoefficientState,
      &ReconstructField,
      &SensorObservation,
      &BallisticObservation,
      &OnlineMeasurementSource,
      &ParticleFilterUpdate,
      &AccumulateStructureDamage,
      &AccumulateTpsAblation,
      &ShellFailureDecision,
      &StructureFailureDecision,
      &VehicleRemainingLifeEstimate,
      &VehicleRemainingLifeField,
      &VehicleHealthRollup,
  };
  json result = field_ops::ExecuteFieldOperator(
      field_ops::FieldOperatorExecutionContext(request, typed_inputs, kernel));
  result["field_bundle"] = g_bundle_context.Snapshot();
  result["typed_input"] =
      typed_inputs != nullptr ? TypedInputEvidence(*typed_inputs) : json::object();
  result["input_hash"] = Digest64(request.value("payload", json::object()));
  return result;
}

json LifecycleResult(AdapterHandle* handle,
                     const json& request,
                     const std::string& event,
                     const TypedInputContext* typed_inputs) {
  ++handle->counters[event];
  handle->adapter_id = NodeString(request, "adapter_id", kBundleAdapterId);
  handle->operator_id = NodeString(request, "operator_id");
  if (event == "describe") {
    return json{{"adapter_id", kBundleAdapterId},
                {"execution_kind", "plugin_dll"},
                {"adapter_protocol", "dll_abi.v1"},
                {"supported_operator_ids", field_ops::SupportedFieldOperatorIdsJson()},
                {"thread_safety", "host_serialized_shared_context"},
                {"initialization_scope", "dll_bundle_shared_context"}};
  }
  if (event == "resolve") {
    handle->locked_resource_ids = ResourceRefs(request);
    EnsureResourcesLocked(request, handle->locked_resource_ids);
    return json{{"state", "resolved"},
                {"locked_resource_ids", handle->locked_resource_ids},
                {"adapter_id", kBundleAdapterId}};
  }
  if (event == "initialize") {
    const json bundle_snapshot = g_bundle_context.EnsureInitialized(request);
    handle->initialized = true;
    return json{{"state", "initialized"},
                {"initialization_scope", "dll_bundle_shared_context"},
                {"field_bundle", bundle_snapshot}};
  }
  if (event == "warmup") {
    if (!handle->initialized) {
      throw std::runtime_error("warmup called before initialize");
    }
    return json{{"state", "warmed_up"},
                {"operator_id", handle->operator_id},
                {"field_bundle", g_bundle_context.Snapshot()}};
  }
  if (event == "execute") {
    if (!handle->initialized) {
      throw std::runtime_error("execute called before initialize");
    }
    return ExecuteOperator(request, typed_inputs);
  }
  if (event == "snapshot") {
    return json{{"state", handle->initialized ? "executed_or_ready" : "created"},
                {"status", "ok"},
                {"adapter_id", kBundleAdapterId},
                {"operator_id", handle->operator_id},
                {"locked_resource_ids", handle->locked_resource_ids},
                {"counters", handle->counters},
                {"field_bundle", g_bundle_context.Snapshot()}};
  }
  if (event == "flush") {
    return json{{"state", "flushed"}, {"adapter_id", kBundleAdapterId}};
  }
  if (event == "shutdown") {
    g_bundle_context.ReleaseHandle();
    handle->initialized = false;
    return json{{"state", "stopped"},
                {"adapter_id", kBundleAdapterId},
                {"field_bundle", g_bundle_context.Snapshot()}};
  }
  throw std::runtime_error("unsupported lifecycle event: " + event);
}

int Call(AdapterHandle* handle,
         const char* request_json,
         char* response_json,
         std::uint64_t* response_json_size,
         const std::string& event) {
  try {
    if (handle == nullptr) {
      throw std::runtime_error("null adapter handle");
    }
    json request = ParseRequest(request_json);
    return WriteResponse(Ok(LifecycleResult(handle, request, event)),
                         response_json,
                         response_json_size);
  } catch (const std::exception& ex) {
    return WriteResponse(Fail(ex.what()), response_json, response_json_size);
  }
}

}  // namespace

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
