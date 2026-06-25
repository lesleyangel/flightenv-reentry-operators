#include "reentry_field/ParticleFilterOperator.hpp"

#include <stdexcept>

namespace flightenv::reentry::operators {

json ExecuteParticleFilter(const FieldOperatorExecutionContext& context) {
  if (!context.kernel.particle_filter_update) {
    throw std::runtime_error("particle filter operator kernel is incomplete");
  }
  json outputs = json::object();
  outputs["state.posterior"] =
      context.kernel.particle_filter_update(context.request, context.typed_inputs);
  return outputs;
}

}  // namespace flightenv::reentry::operators
