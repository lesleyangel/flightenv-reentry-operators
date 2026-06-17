#pragma once

#include "fe_typed_dto_c.h"

namespace flightenv::reentry::algorithms {

struct BallisticTransitionStepInput {
  FeOpReentryBallisticTransitionAtomicV1Input io{};
  double requested_delta_t_s = 0.0;
};

struct BallisticTransitionStepOutput {
  FeOpReentryBallisticTransitionAtomicV1Output io{};
  double input_time_s = 0.0;
  double output_time_s = 0.0;
  double actual_delta_t_s = 0.0;
  double requested_delta_t_s = 0.0;
  bool monotonic_time = false;
  bool finite_values = false;
};

bool IsFiniteBallisticState(const FeReentryBallisticStateV1& state);

BallisticTransitionStepOutput BuildBallisticTransitionStep(
    const BallisticTransitionStepInput& input,
    const FeFrameReentryBallisticStateV1& candidate_next);

}  // namespace flightenv::reentry::algorithms
