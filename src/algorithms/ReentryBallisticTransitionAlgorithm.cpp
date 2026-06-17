#include "ReentryBallisticTransitionAlgorithm.hpp"

#include <cmath>

namespace flightenv::reentry::algorithms {

bool IsFiniteBallisticState(const FeReentryBallisticStateV1& state) {
  return std::isfinite(state.time) && std::isfinite(state.h) &&
         std::isfinite(state.ma) && std::isfinite(state.alpha) &&
         std::isfinite(state.beta) && std::isfinite(state.q) &&
         std::isfinite(state.pos_x) && std::isfinite(state.pos_y) &&
         std::isfinite(state.pos_z) && std::isfinite(state.rudder1) &&
         std::isfinite(state.rudder2) && std::isfinite(state.rudder3) &&
         std::isfinite(state.rudder4);
}

BallisticTransitionStepOutput BuildBallisticTransitionStep(
    const BallisticTransitionStepInput& input,
    const FeFrameReentryBallisticStateV1& candidate_next) {
  BallisticTransitionStepOutput output;
  output.io.state_next = candidate_next;
  output.requested_delta_t_s = input.requested_delta_t_s;
  output.input_time_s = input.io.state_current.value.time;
  output.output_time_s = candidate_next.value.time;
  output.actual_delta_t_s = output.output_time_s - output.input_time_s;
  output.monotonic_time = output.actual_delta_t_s > 0.0;
  output.finite_values = IsFiniteBallisticState(input.io.state_current.value) &&
                         IsFiniteBallisticState(candidate_next.value);
  return output;
}

}  // namespace flightenv::reentry::algorithms
