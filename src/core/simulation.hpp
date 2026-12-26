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
#include "core/filter.hpp"
#include "core/forces.hpp"
#include "core/ground.hpp"
#include "core/step_equations.hpp"
#include "core/tire.hpp"

namespace susp {

struct SimulationState {
  double time = 0;
  std::vector<Pose> poses;
  VecX velocity;  // 6 per moving body, then the spin of each wheel (rad/s)
  std::vector<double> wheelAngle;  // rad each wheel has rolled
  std::vector<TireSlip> slip;      // of each tire
  std::vector<double> brakeTwist;  // rad each brake disc has wound up while gripped
  std::vector<double> lockTwist;   // rad the shaft of each locked differential has wound up
  std::vector<double> settledSpeed;  // m/s that each damper with a lag has got used to
};

// What a wheel is doing, updated by every step.
struct WheelOutput {
  WheelContact contact;
  double load = 0;             // N pressing it onto the ground
  double gripX = 0, gripY = 0;  // N along and across the wheel; + is forwards and left
  Vec3 force = Vec3::Zero();   // N from the ground in total, world axes
};

// What a driver or a test does to the model. Kept until changed.
struct Controls {
  std::vector<double> drive;  // N m turning each wheel forwards
  std::vector<double> brake;  // N m each brake can hold
  std::vector<double> rack;   // m, wanted steering rack position of each suspension
};

struct SettleResult {
  bool converged = false;
  int iterations = 0;
  double imbalance = 0;  // N, largest force left over
};

class Simulation {
 public:
  Simulation(Assembly assembly, std::shared_ptr<const Ground> ground, double timeStep = 0.001);

  // Moves the whole model to stand over (x, y), at its design height above the
  // ground there.
  void placeAt(double x, double y);

  // Finds the position where every force balances, at rest, and starts there.
  SettleResult settle();

  // Lets the model down from just above the ground with its wheels held, and starts
  // where it comes to rest. For rocks so jagged that settle() finds no balance.
  // Returns false if it keeps moving.
  bool letDown();

  // Sets the whole model moving forwards with its wheels rolling.
  void setSpeed(double speed);

  // Advances by one time step. Throws std::runtime_error if the motion becomes
  // impossible to follow (joints pulled apart, or values out of range).
  void step();

  Controls controls;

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
  double jointError() const { return jointError_; }  // m or rad, after the last step
  // Acceleration of a body's centre of mass, or of a point on it, over the last
  // step, m/s^2.
  Vec3 acceleration(int body) const;
  Vec3 acceleration(const BodyPoint& point) const;
  // Vertical acceleration at each of the model's sensors, after its filter, m/s^2.
  const std::vector<double>& sensors() const { return sensors_; }

  // N with which the ground pushes on the body itself, and on the skids of its
  // axles and arms; 0 unless they scrape.
  double bodyContact() const { return bodyContact_; }
  double skidContact() const { return skidContact_; }
  // Position of a suspension's steering rack, m.
  double rack(int suspension) const { return racks_[static_cast<size_t>(suspension)]; }

  Vec3 gravity{0, 0, -kGravity};

  // Velocities of a body in world axes.
  Vec3 linearVelocity(int body) const;
  Vec3 angularVelocity(int body) const;
  double wheelSpin(int wheel) const;

 private:
  void assemble(StepEquations::Purpose purpose, double h);
  void applyWheels(StepEquations::Purpose purpose);
  void applyDriveAndBrakes();
  void applyLocks();
  double lockSpeed(const ShaftLock& lock) const;  // rad/s at which it twists
  void applyHardPoints();
  void moveRacks();
  void finishWheels();
  void advance(const std::vector<Pose>& from, const VecX& velocity, double h,
               std::vector<Pose>& to) const;
  void moveGuide(double h);
  void release();
  // jacobian * response, using that each joint only involves two bodies.
  MatX couple(const MatX& jacobian, const MatX& response) const;
  // Name of the joint with the largest error.
  std::string worstJoint() const;

  Assembly assembly_;
  std::shared_ptr<const Ground> ground_;
  double h_;
  std::vector<const Constraint*> constraints_;
  std::vector<double> spinInertias_;
  std::vector<WheelProbe> probes_;
  int bodyVelocities_ = 0;

  SimulationState state_;
  std::vector<WheelOutput> wheels_;
  std::vector<ForceOutput> forces_;
  VecX jointForces_;  // N or N m carried by each joint equation
  double jointError_ = 0, bodyContact_ = 0, skidContact_ = 0;
  std::vector<double> racks_;
  std::vector<LowPass> sensorFilters_;
  std::vector<double> sensors_;

  // Work space, kept between steps to avoid allocating.
  StepEquations equations_;
  StackedConstraints now_, next_;
  VecX impulse_, velocityBefore_;
  struct WheelFrame {  // directions at the contact, kept until the step ends
    bool gripping = false;
    StepEquations::WheelMap map;
    Vec3 forward, left;
    TireInput input;
  };
  std::vector<WheelFrame> frames_;
  std::vector<Pose> trial_;
};

}  // namespace susp
