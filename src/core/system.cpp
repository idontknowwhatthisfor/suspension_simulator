#include "core/system.hpp"

namespace susp {

int System::addBody(Body body) {
  offsets_.push_back(body.fixed ? -1 : velocityCount_);
  if (!body.fixed) velocityCount_ += 6;
  bodies_.push_back(std::move(body));
  return static_cast<int>(bodies_.size()) - 1;
}

std::vector<const Constraint*> System::constraints() const {
  std::vector<const Constraint*> out;
  out.reserve(constraints_.size());
  for (const auto& c : constraints_) out.push_back(c.get());
  return out;
}

std::vector<Pose> System::designPoses() const {
  std::vector<Pose> poses(bodies_.size());
  for (size_t i = 0; i < bodies_.size(); ++i) poses[i].p = bodies_[i].designCom;
  return poses;
}

int countRows(const std::vector<const Constraint*>& constraints) {
  int rows = 0;
  for (const auto* c : constraints) rows += c->rows();
  return rows;
}

void stackConstraints(const System& system, const std::vector<const Constraint*>& constraints,
                      const std::vector<Pose>& poses, StackedConstraints& out) {
  static const Pose ground;
  const int total = countRows(constraints);
  out.error.resize(total);
  out.rate.resize(total);
  out.jacobian.setZero(total, system.velocityCount());
  int row = 0;
  for (const auto* c : constraints) {
    ConstraintRows rows;
    rows.rate.setZero();
    const Pose& a = c->bodyA == kGround ? ground : poses[static_cast<size_t>(c->bodyA)];
    const Pose& b = c->bodyB == kGround ? ground : poses[static_cast<size_t>(c->bodyB)];
    c->evaluate(a, b, rows);
    const int n = c->rows();
    out.error.segment(row, n) = rows.error.head(n);
    out.rate.segment(row, n) = rows.rate.head(n);
    if (const int at = system.offset(c->bodyA); at >= 0) {
      out.jacobian.block(row, at, n, 6) = rows.Ja.topRows(n);
    }
    if (const int at = system.offset(c->bodyB); at >= 0) {
      out.jacobian.block(row, at, n, 6) = rows.Jb.topRows(n);
    }
    row += n;
  }
}

}  // namespace susp
