#include "core/kinematics.hpp"

namespace susp {

namespace {

constexpr int kMaxIterations = 40;
constexpr double kTolerance = 1e-11;    // m or rad
constexpr double kMaxStep = 0.05;       // m, per iteration
constexpr double kLengthScale = 0.3;    // m; makes rotations comparable to translations

// Smallest x with jacobian * x = rhs, in the least-squares sense.
VecX smallestSolution(const MatX& jacobian, const VecX& rhs) {
  MatX scaled = jacobian;
  for (int c = 0; c < scaled.cols(); ++c) {
    if (c % 6 >= 3) scaled.col(c) /= kLengthScale;
  }
  Eigen::CompleteOrthogonalDecomposition<MatX> solver;
  solver.setThreshold(1e-9);
  solver.compute(scaled);
  VecX x = solver.solve(rhs);
  for (int i = 0; i < x.size(); ++i) {
    if (i % 6 >= 3) x[i] /= kLengthScale;
  }
  return x;
}

void applyStep(const System& system, const VecX& step, std::vector<Pose>& poses) {
  for (size_t b = 0; b < poses.size(); ++b) {
    const int at = system.offset(static_cast<int>(b));
    if (at >= 0) poses[b].advance(step.segment<3>(at), step.segment<3>(at + 3));
  }
}

}  // namespace

SolveResult solvePositions(const System& system, const std::vector<const Constraint*>& constraints,
                           std::vector<Pose>& poses) {
  SolveResult result;
  std::vector<Pose> trial = poses;
  StackedConstraints stacked;
  for (; result.iterations <= kMaxIterations; ++result.iterations) {
    stackConstraints(system, constraints, trial, stacked);
    result.error = stacked.error.size() ? stacked.error.lpNorm<Eigen::Infinity>() : 0.0;
    if (!std::isfinite(result.error)) return result;
    if (result.error < kTolerance) {
      result.converged = true;
      poses = trial;
      return result;
    }
    VecX step = smallestSolution(stacked.jacobian, -stacked.error);
    const double size = step.lpNorm<Eigen::Infinity>();
    if (size > kMaxStep) step *= kMaxStep / size;
    applyStep(system, step, trial);
  }
  return result;
}

VecX solveVelocities(const System& system, const std::vector<const Constraint*>& constraints,
                     const std::vector<Pose>& poses) {
  StackedConstraints stacked;
  stackConstraints(system, constraints, poses, stacked);
  return smallestSolution(stacked.jacobian, -stacked.rate);
}

}  // namespace susp
