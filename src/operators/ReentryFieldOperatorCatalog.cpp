#include "ReentryFieldOperatorCatalog.hpp"

#include "generated/ReentryFieldOperatorCatalog.generated.hpp"

namespace flightenv::reentry::operators {

std::vector<const char*> SupportedFieldOperatorIds() {
  return generated::SupportedFieldOperatorIdsGenerated();
}

nlohmann::json SupportedFieldOperatorIdsJson() {
  return generated::SupportedFieldOperatorIdsJsonGenerated();
}

}  // namespace flightenv::reentry::operators
