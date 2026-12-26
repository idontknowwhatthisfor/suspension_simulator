#include "core/simulation.hpp"

#include <Eigen/LU>
#include <cstdio>
#include <stdexcept>

namespace susp {

namespace {

constexpr double kJointTolerance = 1e-10;  // m or rad (and per second for speeds)
constexpr int kMaxCorrections = 12;
constexpr double kBrokenJoint = 1e-3;      // m or rad; give up beyond this
constexpr double kRackSpeed = 0.25;        // m/s, about as fast as a person can steer
constexpr double kBrakeStiffness = 1e6;    // N m/rad, twist of a gripped brake; far stiffer than a tire
constexpr double kBrakeDamping = 1000;     // N m s/rad
constexpr double kShaftStiffness = 1e5;    // N m/rad, of a locked differential and its axle shafts
constexpr double kShaftDamping = 1000;     // N m s/rad

// Jacobian rows padded with zeros for the wheel spins.
void padJacobian(MatX& jacobian, int columns) {
  const int have = static_cast<int>(jacobian.cols());
  if (have == columns) return;
  jacobian.conservativeResize(Eigen::NoChange, columns);
  jacobian.rightCols(columns - have).setZero();
}

// Adds a trace of give to every joint equation, so that repeated equations
// share their load instead of making the system unsolvable. Returns the give:
// metres (or radians) per second per unit of impulse.
VecX soften(MatX& coupling) {
  const VecX give = 1e-9 * coupling.diagonal();
  coupling.diagonal() += give;
  return give;
}

}  // namespace

Simulation::Simulation(Assembly assembly, std::shared_ptr<const Ground> ground, double timeStep)
    : assembly_(std::move(assembly)), ground_(std::move(ground)), h_(timeStep) {
  constraints_ = assembly_.system.constraints();
  bodyVelocities_ = assembly_.system.velocityCount();
  for (const auto& w : assembly_.wheels) spinInertias_.push_back(w.spec.spinInertia);
  const size_t wheels = assembly_.wheels.size();
  state_.poses = assembly_.system.designPoses();
  state_.velocity = VecX::Zero(bodyVelocities_ + static_cast<int>(wheels));
  state_.wheelAngle.assign(wheels, 0.0);
  state_.slip.resize(wheels);
  state_.brakeTwist.assign(wheels, 0.0);
  state_.lockTwist.assign(assembly_.locks.size(), 0.0);
  state_.settledSpeed.assign(assembly_.forces.size(), 0.0);
  controls.drive.assign(wheels, 0.0);
  controls.brake.assign(wheels, 0.0);
  controls.rack.assign(assembly_.suspensions.size(), 0.0);
  racks_ = controls.rack;
  wheels_.resize(wheels);
  frames_.resize(wheels);
  for (const auto& w : assembly_.wheels) probes_.emplace_back(w.spec.radius, w.spec.width);
  for (const auto& s : assembly_.sensors) sensorFilters_.emplace_back(s.filter, h_);
  sensors_.assign(assembly_.sensors.size(), 0.0);
  if (assembly_.guide && assembly_.freeVehicle) assembly_.guide->active = false;
  impulse_ = jointForces_ = VecX::Zero(countRows(constraints_));
  refresh();
}

Vec3 Simulation::linearVelocity(int body) const {
  const int at = assembly_.system.offset(body);
  return at < 0 ? Vec3(Vec3::Zero()) : Vec3(state_.velocity.segment<3>(at));
}
Vec3 Simulation::angularVelocity(int body) const {
  const int at = assembly_.system.offset(body);
  if (at < 0) return Vec3::Zero();
  return state_.poses[static_cast<size_t>(body)].R * state_.velocity.segment<3>(at + 3);
}
double Simulation::wheelSpin(int wheel) const { return state_.velocity[bodyVelocities_ + wheel]; }
Vec3 Simulation::acceleration(int body) const {
  const int at = assembly_.system.offset(body);
  if (at < 0 || velocityBefore_.size() != state_.velocity.size()) return Vec3::Zero();
  return (state_.velocity - velocityBefore_).segment<3>(at) / h_;
}
Vec3 Simulation::acceleration(const BodyPoint& point) const {
  const int at = assembly_.system.offset(point.body);
  if (at < 0 || velocityBefore_.size() != state_.velocity.size()) return Vec3::Zero();
  const Mat3& r = state_.poses[static_cast<size_t>(point.body)].R;
  const Vec3 spin = state_.velocity.segment<3>(at + 3);
  const Vec3 spinUp = (state_.velocity - velocityBefore_).segment<3>(at + 3) / h_;
  return acceleration(point.body) + r * (spinUp.cross(point.local) + spin.cross(spin.cross(point.local)));
}

void Simulation::applyWheels(StepEquations::Purpose purpose) {
  for (size_t i = 0; i < assembly_.wheels.size(); ++i) {
    const WheelMount& w = assembly_.wheels[i];
    const Pose& pose = state_.poses[static_cast<size_t>(w.center.body)];
    const Vec3 center = pose.toWorld(w.center.local);
    const Vec3 axle = pose.R * w.axis;
    const int index = static_cast<int>(i);
    WheelOutput& out = wheels_[i];
    WheelFrame& frame = frames_[i];
    out = {};
    frame.gripping = false;
    out.contact = probes_[i].find(*ground_, center, axle);
    equations_.addGyroscope(w.center.body, w.spec.spinInertia * equations_.spin(index) * axle);
    if (out.contact.depth <= 0) continue;

    // Vertical spring and damper of the tire.
    const Vec3& n = out.contact.normal;
    const TireSpec& tire = w.spec.tire;
    const Vec3 travel = equations_.pointVelocity(w.center.body, center);
    double stiffness = 0;
    const double squash = squashForce(w.spec, out.contact.depth, &stiffness);
    out.load = std::max(0.0, squash - tire.damping * n.dot(travel));
    if (out.load == 0) continue;
    out.force = out.load * n;
    frame.map = equations_.wheelMap(w.center.body, index, center, axle, out.contact.point);
    // Nothing holds a free wheel at rest, so the static solver keeps it still.
    if (purpose == StepEquations::Purpose::Balance) frame.map.spin.setZero();
    const Mat3 along = n * n.transpose();
    equations_.addWheelForce(frame.map, out.force, -stiffness * along, -tire.damping * along, 0.5);
    if (purpose == StepEquations::Purpose::Balance) continue;  // at rest there is no grip to find

    // Grip in the plane of the road.
    frame.gripping = true;
    frame.forward = axle.cross(n).normalized();
    frame.left = n.cross(frame.forward);
    const Vec3 slide = frame.map.velocity(state_.velocity);
    TireInput& in = frame.input;
    in.load = out.load;
    in.surface = out.contact.friction;
    in.lean = -std::asin(std::clamp(axle.dot(n), -1.0, 1.0));
    in.rolling = std::abs(frame.forward.dot(travel));
    in.slideX = frame.forward.dot(slide);
    in.slideY = frame.left.dot(slide);
    in.timeStep = h_;
    const TireGrip grip = evaluateGrip(tire, state_.slip[i], in);
    out.gripX = grip.x;
    out.gripY = grip.y;
    const Vec3 force = grip.x * frame.forward + grip.y * frame.left;
    out.force += force;
    Eigen::Matrix<double, 3, 2> plane;
    plane << frame.forward, frame.left;
    equations_.addWheelForce(frame.map, force, Mat3::Zero(), plane * grip.perSlide * plane.transpose(), 1);

    // Rolling resistance slows the wheel's spin.
    const double spin = equations_.spin(index);
    const double drag = tire.rollingResistance * out.load * (w.spec.radius - out.contact.depth);
    const double turning = std::tanh(spin);
    equations_.addSpinTorque(index, kGround, axle, -drag * turning, -drag * (1 - turning * turning), 1);
  }
}

// A brake grips like a stiff spring until its limit, then slides. The spring
// is what lets it hold a car still on a slope.
void Simulation::applyDriveAndBrakes() {
  for (size_t i = 0; i < assembly_.wheels.size(); ++i) {
    const WheelMount& w = assembly_.wheels[i];
    const int index = static_cast<int>(i), carrier = w.center.body;
    const Vec3 axle = state_.poses[static_cast<size_t>(carrier)].R * w.axis;
    if (controls.drive[i] != 0) {
      const int reaction = w.spec.driveReactsOnBody ? carrier : assembly_.chassis;
      equations_.addSpinTorque(index, reaction, axle, controls.drive[i], 0, 1);
    }
    double& twist = state_.brakeTwist[i];
    if (controls.brake[i] <= 0) {
      twist = 0;
      continue;
    }
    const double speed = equations_.spin(index) - axle.dot(equations_.angularVelocity(carrier));
    const double coming = twist + h_ * speed;  // at the end of the step, if nothing changes
    const double grip = -(kBrakeStiffness * coming + kBrakeDamping * speed);
    if (std::abs(grip) <= controls.brake[i]) {
      equations_.addSpinTorque(index, carrier, axle, grip, -(kBrakeStiffness * h_ + kBrakeDamping), 1);
    } else {
      equations_.addSpinTorque(index, carrier, axle, std::copysign(controls.brake[i], grip), 0, 1);
    }
  }
}

double Simulation::lockSpeed(const ShaftLock& lock) const {
  double speed = 0;
  for (const auto& end : lock.ends) {
    const WheelMount& w = assembly_.wheels[static_cast<size_t>(end.wheel)];
    const Vec3 axle = state_.poses[static_cast<size_t>(w.center.body)].R * w.axis;
    speed += end.share * (wheelSpin(end.wheel) - axle.dot(angularVelocity(w.center.body)));
  }
  return speed;
}

// A locked differential passes on whatever torque it takes to keep its wheels
// turning together, so one that hangs in the air does not take the drive away.
void Simulation::applyLocks() {
  std::vector<StepEquations::ShaftEnd> ends;
  for (size_t i = 0; i < assembly_.locks.size(); ++i) {
    ends.clear();
    for (const auto& end : assembly_.locks[i].ends) {
      const WheelMount& w = assembly_.wheels[static_cast<size_t>(end.wheel)];
      ends.push_back({end.wheel, w.center.body, state_.poses[static_cast<size_t>(w.center.body)].R * w.axis, end.share});
    }
    const double speed = lockSpeed(assembly_.locks[i]);
    const double coming = state_.lockTwist[i] + h_ * speed;  // at the end of the step, if nothing changes
    equations_.addShaft(ends, -(kShaftStiffness * coming + kShaftDamping * speed),
                        -(kShaftStiffness * h_ + kShaftDamping), 1);
  }
}

// Stops the body and the skids from sinking into the ground, with some friction.
void Simulation::applyHardPoints() {
  bodyContact_ = skidContact_ = 0;
  constexpr double friction = 0.4;
  for (const auto& hard : assembly_.hardPoints) {
    const Vec3 p = state_.poses[static_cast<size_t>(hard.at.body)].toWorld(hard.at.local);
    const double under = ground_->height(p.x(), p.y()) - p.z();
    if (under <= 0) continue;
    const double stiffness = hard.steel ? 1e6 : 1.5e5, damping = hard.steel ? 2e4 : 4000;
    constexpr double e = 0.05;
    const Vec3 n = Vec3(ground_->height(p.x() - e, p.y()) - ground_->height(p.x() + e, p.y()),
                        ground_->height(p.x(), p.y() - e) - ground_->height(p.x(), p.y() + e), 2 * e)
                       .normalized();
    // The way out is square to the surface, which is far shorter than straight
    // up when the side of a rock is hit.
    const double depth = under - ground_->raycast(p + under * n, -n, under).value_or(under);
    const Vec3 v = equations_.pointVelocity(hard.at.body, p);
    const double push = std::max(0.0, stiffness * depth - damping * n.dot(v));
    if (push == 0) continue;
    (hard.at.body == assembly_.chassis ? bodyContact_ : skidContact_) += push;
    const Mat3 along = n * n.transpose(), across = Mat3::Identity() - along;
    const Vec3 slide = across * v;
    // Friction that fades in with sliding speed, so it never overshoots.
    const double rub = friction * push / std::max(slide.norm(), 0.1);
    equations_.addForce(kGround, p, hard.at.body, p, push * n - rub * slide, -stiffness * along,
                        -damping * along - rub * across, 1);
  }
}

// Turns the steering racks towards where the controls want them.
void Simulation::moveRacks() {
  for (size_t s = 0; s < racks_.size(); ++s) {
    if (assembly_.suspensions[s].steerLinks.empty()) continue;
    const double most = kRackSpeed * h_;
    const double move = std::clamp(controls.rack[s] - racks_[s], -most, most);
    racks_[s] += move;
    assembly_.setRack(static_cast<int>(s), racks_[s], move / h_);
  }
}

// Carries the slip of each tire, the grip of each brake and the twist of each
// shaft over to the next step.
void Simulation::finishWheels() {
  for (size_t i = 0; i < assembly_.locks.size(); ++i) state_.lockTwist[i] += h_ * lockSpeed(assembly_.locks[i]);
  for (size_t i = 0; i < frames_.size(); ++i) {
    if (controls.brake[i] > 0) {
      const WheelMount& w = assembly_.wheels[i];
      const Vec3 axle = state_.poses[static_cast<size_t>(w.center.body)].R * w.axis;
      const double speed = wheelSpin(static_cast<int>(i)) - axle.dot(angularVelocity(w.center.body));
      const double limit = controls.brake[i] / kBrakeStiffness;
      state_.brakeTwist[i] = std::clamp(state_.brakeTwist[i] + h_ * speed, -limit, limit);
    }
    WheelFrame& f = frames_[i];
    if (!f.gripping) {
      state_.slip[i] = {};  // the tread springs back as soon as it leaves the ground
      continue;
    }
    const Vec3 slide = f.map.velocity(state_.velocity);
    f.input.slideX = f.forward.dot(slide);
    f.input.slideY = f.left.dot(slide);
    state_.slip[i] = advanceSlip(assembly_.wheels[i].spec.tire, state_.slip[i], f.input);
  }
}

// Lets a free vehicle go, dropping the guide's rows from the joint forces.
void Simulation::release() {
  if (assembly_.guide && assembly_.freeVehicle && assembly_.guide->active) {
    const int held = assembly_.guide->rows();  // the guide comes first
    if (jointForces_.size() >= held) jointForces_ = VecX(jointForces_.tail(jointForces_.size() - held));
    assembly_.guide->active = false;
  }
  impulse_ = jointForces_ * h_;
}

void Simulation::placeAt(double x, double y) {
  const Vec3 shift(x, y, ground_->height(x, y));
  for (size_t b = 0; b < state_.poses.size(); ++b) {
    if (assembly_.system.offset(static_cast<int>(b)) >= 0) state_.poses[b].p += shift;
  }
  if (assembly_.guide) assembly_.guide->position += shift;
  refresh();
}

void Simulation::setSpeed(double speed) {
  if (assembly_.guide && !assembly_.freeVehicle) assembly_.guide->velocity = Vec3(speed, 0, 0);
  state_.velocity.setZero();
  for (size_t b = 0; b < state_.poses.size(); ++b) {
    const int at = assembly_.system.offset(static_cast<int>(b));
    if (at >= 0) state_.velocity[at] = speed;
  }
  for (size_t i = 0; i < assembly_.wheels.size(); ++i) {
    const double radius = assembly_.wheels[i].spec.radius - wheels_[i].contact.depth;
    state_.velocity[bodyVelocities_ + static_cast<int>(i)] = speed / radius;
    state_.slip[i] = {};
  }
  velocityBefore_ = state_.velocity;
  refresh();
}

void Simulation::assemble(StepEquations::Purpose purpose, double h) {
  equations_.begin(assembly_.system, spinInertias_, state_.poses, state_.velocity, gravity, h, purpose);
  applyForceElements(assembly_, state_.poses, state_.settledSpeed, equations_, forces_);
  applyWheels(purpose);
  applyHardPoints();
  if (purpose == StepEquations::Purpose::Motion) {
    applyDriveAndBrakes();
    applyLocks();
  }
}

void Simulation::refresh() {
  assemble(StepEquations::Purpose::Motion, h_);
  stackConstraints(assembly_.system, constraints_, state_.poses, now_);
  padJacobian(now_.jacobian, static_cast<int>(state_.velocity.size()));
  jointError_ = now_.error.size() ? now_.error.lpNorm<Eigen::Infinity>() : 0;
}

void Simulation::advance(const std::vector<Pose>& from, const VecX& velocity, double h,
                         std::vector<Pose>& to) const {
  to = from;
  for (size_t b = 0; b < to.size(); ++b) {
    const int at = assembly_.system.offset(static_cast<int>(b));
    if (at >= 0) to[b].advance(h * velocity.segment<3>(at), h * velocity.segment<3>(at + 3));
  }
}

void Simulation::moveGuide(double h) {
  if (assembly_.guide) assembly_.guide->position += h * assembly_.guide->velocity;
}

MatX Simulation::couple(const MatX& jacobian, const MatX& response) const {
  MatX out = MatX::Zero(jacobian.rows(), response.cols());
  int row = 0;
  for (const auto* c : constraints_) {
    const int rows = c->rows();
    for (int body : {c->bodyA, c->bodyB}) {
      const int at = assembly_.system.offset(body);
      if (at < 0 || rows == 0) continue;
      out.middleRows(row, rows).noalias() += jacobian.block(row, at, rows, 6) * response.middleRows<6>(at);
    }
    row += rows;
  }
  return out;
}

std::string Simulation::worstJoint() const {
  int row = 0;
  double worst = -1;
  std::string name = "?";
  for (const auto* c : constraints_) {
    const double e = next_.error.segment(row, c->rows()).lpNorm<Eigen::Infinity>();
    if (e > worst) worst = e, name = c->name;
    row += c->rows();
  }
  return name;
}

void Simulation::step() {
  velocityBefore_ = state_.velocity;
  assemble(StepEquations::Purpose::Motion, h_);
  followSpeed(assembly_, forces_, h_, state_.settledSpeed);
  const Eigen::PartialPivLU<MatX> mass(equations_.matrix());
  const VecX pushed = mass.solve(equations_.rhs());  // velocity change without joints
  const int rows = static_cast<int>(now_.error.size());
  moveGuide(h_);
  moveRacks();

  if (rows == 0) {
    advance(state_.poses, state_.velocity + 0.5 * pushed, h_, trial_);
    state_.velocity += pushed;
    state_.poses.swap(trial_);
  } else {
    // Velocity change per unit of impulse in each joint equation.
    const MatX response = mass.solve(now_.jacobian.transpose());
    MatX coupling = couple(now_.jacobian, response);
    soften(coupling);
    const Eigen::PartialPivLU<MatX> joints(coupling);

    // First half: impulses that make the joints fit at the end of the step.
    // Starting from the last step's answer leaves little to correct.
    VecX half;
    for (int i = 0;; ++i) {
      half = 0.5 * (pushed - response * impulse_);
      advance(state_.poses, state_.velocity + half, h_, trial_);
      stackConstraints(assembly_.system, constraints_, trial_, next_);
      jointError_ = next_.error.lpNorm<Eigen::Infinity>();
      if (jointError_ < kJointTolerance || i == kMaxCorrections || !std::isfinite(jointError_)) break;
      impulse_ += (2.0 / h_) * joints.solve(next_.error);
    }
    if (!(jointError_ < kBrokenJoint)) {
      char text[160];
      std::snprintf(text, sizeof text,
                    "the simulation broke down at t = %.3f s: joint '%s' could not be kept closed",
                    state_.time, worstJoint().c_str());
      throw std::runtime_error(text);
    }
    padJacobian(next_.jacobian, static_cast<int>(state_.velocity.size()));

    // Second half: remove the velocity that would open the joints again.
    VecX velocity = state_.velocity + pushed - 0.5 * (response * impulse_);
    VecX second = VecX::Zero(rows);
    for (int i = 0; i < kMaxCorrections; ++i) {
      const VecX drift = next_.jacobian * velocity + next_.rate;
      if (drift.lpNorm<Eigen::Infinity>() < kJointTolerance) break;
      const VecX correction = joints.solve(drift);
      velocity -= mass.solve(next_.jacobian.transpose() * correction);
      second += correction;
    }
    jointForces_ = (0.5 * impulse_ + second) / h_;
    state_.velocity = velocity;
    state_.poses.swap(trial_);
    std::swap(now_, next_);
  }

  if (!state_.velocity.allFinite() || state_.velocity.head(bodyVelocities_).lpNorm<Eigen::Infinity>() > 1e4) {
    char text[96];
    std::snprintf(text, sizeof text, "the simulation broke down at t = %.3f s: speeds are out of range",
                  state_.time);
    throw std::runtime_error(text);
  }
  finishWheels();
  for (size_t i = 0; i < assembly_.wheels.size(); ++i) {
    const WheelMount& w = assembly_.wheels[i];
    const Vec3 axle = state_.poses[static_cast<size_t>(w.center.body)].R * w.axis;
    const double carried = axle.dot(angularVelocity(w.center.body));
    state_.wheelAngle[i] =
        std::remainder(state_.wheelAngle[i] + h_ * (wheelSpin(static_cast<int>(i)) - carried), 2 * kPi);
  }
  for (size_t i = 0; i < sensors_.size(); ++i) {
    sensors_[i] = sensorFilters_[i].next(acceleration(assembly_.sensors[i].at).z());
  }
  state_.time += h_;
}

SettleResult Simulation::settle() {
  SettleResult result;
  double weight = 0;
  for (const auto& b : assembly_.system.bodies()) {
    if (!b.fixed) weight += b.mass * gravity.norm();
  }
  const double enough = 1e-9 * std::max(weight, 1.0);

  // Each iteration is one implicit time step that starts from rest. A small
  // step acts like a heavily damped fall, which is safe from anywhere; a large
  // one approaches Newton's method, which finishes quickly. So the step grows
  // while the imbalance shrinks, and is cut when it jumps, which happens when
  // a tire or a stop makes contact.
  constexpr double kMaxMove = 0.03, kMinStep = 0.002;  // m or rad; s
  if (assembly_.guide && assembly_.freeVehicle) {
    // Hold the vehicle where it stands: nothing else stops it from drifting.
    const Vec3 at = state_.poses[static_cast<size_t>(assembly_.chassis)].p;
    assembly_.guide->position = Vec3(at.x(), at.y(), 0);
    assembly_.guide->active = true;
    jointForces_ = VecX::Zero(countRows(constraints_));
  }
  state_.velocity.setZero();
  double h = 0.02, before = std::numeric_limits<double>::infinity();
  jointForces_.setZero();
  const auto stack = [&] {
    stackConstraints(assembly_.system, constraints_, state_.poses, now_);
    padJacobian(now_.jacobian, static_cast<int>(state_.velocity.size()));
  };
  stack();
  for (; result.iterations < 500; ++result.iterations) {
    assemble(StepEquations::Purpose::Balance, h);
    const Eigen::PartialPivLU<MatX> mass(equations_.matrix());
    VecX move = mass.solve(equations_.rhs());
    VecX left = equations_.rhs();
    double error = 0;
    if (now_.error.size()) {
      const MatX response = mass.solve(now_.jacobian.transpose());
      MatX coupling = couple(now_.jacobian, response);
      const VecX give = soften(coupling);
      // Counting the give from the previous answer makes it vanish as the
      // solution settles; otherwise the large steps used here would show it.
      const VecX impulse = coupling.partialPivLu().solve(now_.jacobian * move + now_.error / h +
                                                         give.cwiseProduct(h * jointForces_));
      move -= response * impulse;
      left -= now_.jacobian.transpose() * impulse;
      jointForces_ = impulse / h;
      error = now_.error.lpNorm<Eigen::Infinity>();
    }
    result.imbalance = left.head(bodyVelocities_).lpNorm<Eigen::Infinity>() / h;
    if (result.imbalance < enough && error < kJointTolerance) {
      result.converged = true;
      break;
    }
    // Large moves must be made in short steps. A long step ignores inertia, so
    // it would happily head for an unstable balance, such as on two wheels.
    const double size = h * move.lpNorm<Eigen::Infinity>();
    if (size > kMaxMove) {
      if (h > kMinStep) {
        h = std::max(0.9 * h * std::sqrt(kMaxMove / size), kMinStep);
        continue;
      }
      move *= kMaxMove / size;  // closing a badly assembled joint
    }
    advance(state_.poses, move, h, trial_);
    state_.poses.swap(trial_);
    stack();
    h = std::clamp(h * (result.imbalance > 2 * before ? 0.4 : 1.5), kMinStep, 2.0);
    before = result.imbalance;
  }
  // On jagged ground the last few newtons may never settle, because the push
  // changes direction from one spoke to the next. That is still at rest.
  if (result.imbalance < 1e-3 * weight && now_.error.size() &&
      now_.error.lpNorm<Eigen::Infinity>() < 1e-6) {
    result.converged = true;
  }
  release();
  velocityBefore_ = state_.velocity;
  refresh();
  return result;
}

bool Simulation::letDown() {
  double lift = 0;
  for (const auto& w : assembly_.wheels) {
    const Vec3 c = state_.poses[static_cast<size_t>(w.center.body)].toWorld(w.center.local);
    for (double along = -1; along <= 1; along += 0.25) {
      for (double across : {-0.5, 0.0, 0.5}) {
        const double under = ground_->height(c.x() + along * w.spec.radius, c.y() + across * w.spec.width);
        lift = std::max(lift, under + w.spec.radius - c.z());
      }
    }
  }
  for (const auto& hard : assembly_.hardPoints) {
    const Vec3 p = state_.poses[static_cast<size_t>(hard.at.body)].toWorld(hard.at.local);
    lift = std::max(lift, ground_->height(p.x(), p.y()) - p.z());
  }
  for (size_t b = 0; b < state_.poses.size(); ++b) {
    if (assembly_.system.offset(static_cast<int>(b)) >= 0) state_.poses[b].p.z() += lift;
  }
  state_.velocity.setZero();
  state_.time = 0;
  refresh();

  const std::vector<double> brake = controls.brake;
  controls.brake.assign(brake.size(), 1e5);  // N m, more than any tire can turn
  // First on a crane that slows every movement down, then by itself.
  const double slow = std::pow(0.97, h_ / 0.001);
  constexpr double still = 0.01, crane = 6, alone = 6;  // m/s or rad/s, s
  int quiet = 0;
  const auto fastest = [&] { return state_.velocity.head(bodyVelocities_).lpNorm<Eigen::Infinity>(); };
  while (state_.time < crane && quiet < 200) {
    step();
    state_.velocity *= slow;
    quiet = fastest() < still ? quiet + 1 : 0;
  }
  const double let = state_.time;
  for (quiet = 0; state_.time < let + alone && quiet < 200;) {
    step();
    quiet = fastest() < still ? quiet + 1 : 0;
  }

  controls.brake = brake;
  state_.time = 0;
  state_.velocity.setZero();
  state_.wheelAngle.assign(state_.wheelAngle.size(), 0.0);
  for (size_t i = 0; i < sensors_.size(); ++i) sensorFilters_[i] = LowPass(assembly_.sensors[i].filter, h_);
  sensors_.assign(sensors_.size(), 0.0);
  velocityBefore_ = state_.velocity;
  refresh();
  return quiet >= 200;
}

}  // namespace susp
