#pragma once

#include <vector>

#include <nlohmann/json.hpp>

namespace flightenv::reentry::operators {

inline constexpr const char* kBundleAdapterId = "adapter.reentry.field_bundle";

std::vector<const char*> SupportedFieldOperatorIds();
nlohmann::json SupportedFieldOperatorIdsJson();

}  // namespace flightenv::reentry::operators
