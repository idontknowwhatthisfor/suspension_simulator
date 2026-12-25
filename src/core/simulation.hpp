// Moves a model through time.
//
// Joints are kept closed by the RATTLE method: each step solves for the joint
// forces that make the new positions fit exactly, then removes any velocity
// that would pull the joints apart. It does not lose or gain energy over time.
#pragma once

#include <memory>
#include <string>
#include <vector>

#include "core/assembly.hpp"
#include "core/forces.hpp"
#include "core/ground.hpp"
#include "core/step_equations.hpp"

namespace susp {

struct SimulationState {
  double time = 0;
  std::vector<Pose> poses;
  VecX velocity;  // 6 per moving body, then the spin of each wheel (rad/s)
  std::vector<double> wheelAngle;  // rad each wheel has rolled
};

// What a wheel is doing, updated by every step.
struct WheelOutput {
  WheelContact contact;
  double load = 0;             // N pressing it onto the ground
  Vec3 force = Vec3::Zero();   // N from the ground, world axes
};

struct SettleResult {
  bool converged = false;
  int iterations = 0;
  double imbalance = 0;  // N, largest force left over
};

class Simulation {
 public:
  Simulation(Assembly assembly, std::shared_ptr<const Ground> ground, double timeStep = 0.001);

  // Finds the position where every force balances, at rest, and starts there.
  SettleResult settle();

  // Advances by one time step. Throws std::runtime_error if the motion becomes
  // impossible to follow (joints pulled apart, or values out of range).
  void step();

  const Assembly& assembly() const { return assembly_; }
  const Ground& ground() const { return *ground_; }
  const SimulationState& state() const { return state_; }
  double timeStep() const { return h_; }

  // For setting up tests and starting speeds. Call `refresh` afterwards.
  SimulationState& editState() { return state_; }
  // Recomputes the forces for the current state.
  void refresh();

  const std::vector<WheelOutput>& wheels() const { return wheels_; }
  const std::vector<ForceOutput>& forces() const { return forces_; }
  // Force or torque carried by every joint equation, in the order of
  // Assembly::system.constraints().
  const VecX& jointForces() const { return jointForces_; }
  double jointError() const { return jointError_; }  // m or rad, after the last step
  // Acceleration of a body's centre of mass over the last step, m/s^2.
  Vec3 acceleration(int body) const;

  Vec3 gravity{0, 0, -kGravity};

  // Velocities of a body in world axes.
  Vec3 linearVelocity(int body) const;
  Vec3 angularVelocity(int body) const;
  double wheelSpin(int wheel) const;

 private:
  void assemble(StepEquations::Purpose purpose, double h);
  void applyWheels();
  void advance(const std::vector<Pose>& from, const VecX& velocity, double h,
               std::vector<Pose>& to) const;
  void moveGuide(double h);
  // Name of the joint with the largest error.
  std::string worstJoint() const;

  Assembly assembly_;
  std::shared_ptr<const Ground> ground_;
  double h_;
  std::vector<const Constraint*> constraints_;
  std::vector<double> spinInertias_;
  int bodyVelocities_ = 0;

  SimulationState state_;
  std::vector<WheelOutput> wheels_;
  std::vector<ForceOutput> forces_;
  VecX jointForces_;
  double jointError_ = 0;

  // Work space, kept between steps to avoid allocating.
  StepEquations equations_;
  StackedConstraints now_, next_;
  VecX impulse_, velocityBefore_;
  std::vector<Pose> trial_;
};

}  // namespace susp
