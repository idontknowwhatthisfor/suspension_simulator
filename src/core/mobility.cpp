#include "core/mobility.hpp"

#include <Eigen/SVD>
#include <set>

namespace susp {

namespace {

// Turns rotations into distances of a similar size to the translations, so
// the two can share one tolerance.
constexpr double kLengthScale = 0.3;  // m
constexpr double kTolerance = 1e-7;

// Columns span every x with m * x = 0.
MatX nullSpace(const MatX& m, int* rank) {
  const Eigen::JacobiSVD<MatX, Eigen::ComputeFullV> svd(m);
  const VecX& s = svd.singularValues();
  int r = 0;
  while (r < s.size() && s[r] > kTolerance * std::max(1.0, s[0])) ++r;
  if (rank) *rank = r;
  return svd.matrixV().rightCols(m.cols() - r);
}

}  // namespace

Mobility analyseMobility(const Assembly& assembly) {
  const System& system = assembly.system;
  const std::vector<Pose> poses = system.designPoses();
  StackedConstraints joints;
  stackConstraints(system, system.constraints(), poses, joints);

  Mobility out;
  out.unknowns = system.velocityCount();
  out.equations = static_cast<int>(joints.jacobian.rows());
  MatX scaled = joints.jacobian;
  for (int c = 0; c < scaled.cols(); ++c) {
    if (c % 6 >= 3) scaled.col(c) /= kLengthScale;
  }
  const MatX motions = nullSpace(scaled, &out.independent);

  std::set<std::string> bushings;
  for (const auto& j : assembly.joints) {
    if (j.type == JointType::Bushing) bushings.insert(j.name);
  }
  MatX rigid(0, scaled.cols());
  int row = 0;
  for (const auto* c : system.constraints()) {
    if (!bushings.count(c->name)) {
      rigid.conservativeResize(rigid.rows() + c->rows(), Eigen::NoChange);
      rigid.bottomRows(c->rows()) = scaled.middleRows(row, c->rows());
    }
    row += c->rows();
  }
  if (rigid.rows() > 0) {
    int rank = 0;
    nullSpace(rigid, &rank);
    out.redundant = static_cast<int>(rigid.rows()) - rank;
  }

  // Velocity of every wheel carrier (centre and rotation) for each motion.
  const int wheels = static_cast<int>(assembly.wheels.size());
  MatX wheelMap = MatX::Zero(6 * wheels, system.velocityCount());
  for (int i = 0; i < wheels; ++i) {
    const WheelMount& w = assembly.wheels[static_cast<size_t>(i)];
    const int at = system.offset(w.center.body);
    wheelMap.block<3, 3>(6 * i, at).setIdentity();
    wheelMap.block<3, 3>(6 * i, at + 3) = -skew(w.center.local) / kLengthScale;
    wheelMap.block<3, 3>(6 * i + 3, at + 3).setIdentity();
  }
  out.canTravel.assign(static_cast<size_t>(wheels), false);
  if (motions.cols() == 0) return out;

  const MatX wheelMotion = wheelMap * motions;
  const MatX idle = motions * nullSpace(wheelMotion, &out.wheelMotions);
  for (int i = 0; i < wheels; ++i) {
    out.canTravel[static_cast<size_t>(i)] = wheelMotion.row(6 * i + 2).norm() > 1e-6;
  }
  for (size_t b = 0; b < system.bodies().size(); ++b) {
    const int at = system.offset(static_cast<int>(b));
    if (at >= 0 && idle.cols() > 0 && idle.middleRows(at, 6).norm() > 1e-6) {
      out.idleBodies.push_back(system.bodies()[b].name);
    }
  }
  return out;
}

void judgeMobility(const Assembly& assembly, const Mobility& mobility, const std::string& file,
                   Diagnostics& diag) {
  const int wheels = static_cast<int>(assembly.wheels.size());
  bool locked = false;
  for (int i = 0; i < wheels; ++i) {
    if (mobility.canTravel[static_cast<size_t>(i)]) continue;
    locked = true;
    diag.error(file, 0,
               "the " + assembly.wheels[static_cast<size_t>(i)].name +
                   " wheel cannot move up and down: the joints lock it in place. There is probably "
                   "one joint too many, or a joint of the wrong type");
  }
  if (!locked && mobility.wheelMotions > wheels) {
    const std::string found = std::to_string(mobility.wheelMotions);
    diag.error(file, 0,
               (wheels == 1 ? "the wheel can move in " + found + " independent ways"
                            : "the " + std::to_string(wheels) + " wheels can move in " + found +
                                  " independent ways together") +
                   ", but each wheel should only be free to move up and down. A link or joint is "
                   "probably missing");
  }
  if (mobility.redundant > 0) {
    diag.warning(file, 0,
                 std::to_string(mobility.redundant) +
                     " joint equation(s) repeat what others already enforce. The motion is still "
                     "correct, but the load shared between those joints cannot be worked out");
  }
}

}  // namespace susp
