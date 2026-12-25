// A set of bodies and the joints between them.
//
// Velocities are stacked as [linear, world | angular, body] for each body that
// can move, in the order the bodies were added.
#pragma once

#include <memory>
#include <vector>

#include "core/body.hpp"
#include "core/constraint.hpp"

namespace susp {

class System {
 public:
  int addBody(Body body);

  template <class C, class... Args>
  C& addConstraint(Args&&... args) {
    auto owned = std::make_unique<C>(std::forward<Args>(args)...);
    C& ref = *owned;
    constraints_.push_back(std::move(owned));
    return ref;
  }

  const std::vector<Body>& bodies() const { return bodies_; }
  std::vector<const Constraint*> constraints() const;

  std::vector<Pose> designPoses() const;

  // Position of a body's 6 velocities in the stacked vector; -1 if it cannot move.
  int offset(int body) const { return body == kGround ? -1 : offsets_[static_cast<size_t>(body)]; }
  int velocityCount() const { return velocityCount_; }

 private:
  std::vector<Body> bodies_;
  std::vector<int> offsets_;
  std::vector<std::unique_ptr<Constraint>> constraints_;
  int velocityCount_ = 0;
};

// All equations of a list of constraints, stacked.
struct StackedConstraints {
  VecX error, rate;
  MatX jacobian;  // equations x System::velocityCount()
};

int countRows(const std::vector<const Constraint*>& constraints);

// Evaluates the constraints at the given poses. Buffers are reused.
void stackConstraints(const System& system, const std::vector<const Constraint*>& constraints,
                      const std::vector<Pose>& poses, StackedConstraints& out);

}  // namespace susp
