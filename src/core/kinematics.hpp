// Finds positions and velocities that satisfy a set of joints exactly. Pure
// geometry: no masses or forces.
#pragma once

#include <vector>

#include "core/system.hpp"

namespace susp {

struct SolveResult {
  bool converged = false;
  int iterations = 0;
  double error = 0;  // largest remaining equation error, m or rad
};

// Moves `poses` by the smallest amount that makes every constraint hold
// (Newton-Raphson). Works with surplus and with missing equations. On failure
// `poses` is left unchanged.
SolveResult solvePositions(const System& system, const std::vector<const Constraint*>& constraints,
                           std::vector<Pose>& poses);

// The smallest velocities that satisfy the constraints, given how their
// targets are moving (steerRate, targetRate).
VecX solveVelocities(const System& system, const std::vector<const Constraint*>& constraints,
                     const std::vector<Pose>& poses);

}  // namespace susp
