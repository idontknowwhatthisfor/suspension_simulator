// Builds the linear equations for one time step.
//
// Every force is linearised about the start of the step, so stiff springs and
// dampers are solved together with the motion they cause and cannot blow up:
//
//   (M - w1 dF/dv - w2 dF/dx) * dv = h F + w3 dF/dx * v
//
// The weights come from `theta`, chosen per force: 0.5 averages the force over
// the step (second-order accurate), 1 uses its value at the end of the step
// (strongly damped; for friction).
#pragma once

#include <vector>

#include "core/system.hpp"

namespace susp {

class StepEquations {
 public:
  enum class Purpose {
    Motion,   // a time step
    Balance,  // one iteration of the static solver, starting from rest
  };

  // `spins` extra velocities, one per wheel, follow those of the bodies.
  // With `withMatrix` false only the right-hand side is built.
  void begin(const System& system, const std::vector<double>& spinInertias,
             const std::vector<Pose>& poses, const VecX& velocity, const Vec3& gravity, double h,
             Purpose purpose);

  // `force` on body b at world point pb, and its opposite on body a at pa.
  // dFdx and dFdv say how it changes with the motion of pb relative to pa.
  void addForce(int a, const Vec3& pa, int b, const Vec3& pb, const Vec3& force, const Mat3& dFdx,
                const Mat3& dFdv, double theta);

  // `torque` on body b and its opposite on body a, world axes.
  void addTorque(int a, int b, const Vec3& torque, const Mat3& dTdAngle, const Mat3& dTdOmega,
                 double theta);

  // A force that acts along a single combined motion of several bodies, such
  // as the twist of an anti-roll bar. Each part is a direction at a body point.
  struct Part {
    int body;
    Vec3 point;      // world
    Vec3 direction;  // world
  };
  void addAlong(const std::vector<Part>& parts, double force, double dFdx, double dFdv, double theta);

  // How the velocity of a point on a wheel follows from the velocities of its
  // body and its spin. The wheel turns with its body except about its axle.
  struct WheelMap {
    int bodyAt = 0, spinAt = 0;
    Eigen::Matrix<double, 3, 6> body;
    Vec3 spin;
    Vec3 velocity(const VecX& v) const { return body * v.segment<6>(bodyAt) + spin * v[spinAt]; }
  };
  WheelMap wheelMap(int body, int wheel, const Vec3& center, const Vec3& axle, const Vec3& p) const;

  // Force of the ground on a wheel at the mapped point.
  void addWheelForce(const WheelMap& map, const Vec3& force, const Mat3& dFdx, const Mat3& dFdv,
                     double theta);

  // Torque on a wheel about its axle, reacted by `reaction` (kGround for none).
  void addSpinTorque(int wheel, int reaction, const Vec3& axle, double torque, double dTdOmega,
                     double theta);

  // Torque of a shaft that joins several wheels, which twists at the sum of
  // share x spin. Spins count from the bodies that carry the wheels.
  struct ShaftEnd {
    int wheel, carrier;
    Vec3 axle;  // world
    double share;
  };
  void addShaft(const std::vector<ShaftEnd>& ends, double torque, double dTdOmega, double theta);

  // Resistance of a spinning wheel to being turned.
  void addGyroscope(int body, const Vec3& angularMomentum);

  const MatX& matrix() const { return matrix_; }
  const VecX& rhs() const { return rhs_; }

  // Velocity of a point fixed in a body.
  Vec3 pointVelocity(int body, const Vec3& p) const;
  Vec3 angularVelocity(int body) const;  // world axes
  double spin(int wheel) const { return velocity_->operator[](bodyVelocities_ + wheel); }

 private:
  using Row3 = Eigen::Matrix<double, 3, 6>;
  Row3 pointMap(int body, const Vec3& p) const;
  double forceWeight() const { return h_; }
  double positionWeight(double theta) const {
    return purpose_ == Purpose::Motion ? 0.5 * theta * h_ * h_ : h_ * h_;
  }
  double velocityWeight(double theta) const { return purpose_ == Purpose::Motion ? theta * h_ : 0; }
  double carryWeight(double theta) const {
    return purpose_ == Purpose::Motion ? theta * h_ * h_ : 0;
  }
  // The turning of a body changes the leverage of a force and the direction
  // of a torque, as seen in body axes.
  void addRotationStiffness(int body, const Mat3& dQdAngle);

  const System* system_ = nullptr;
  const std::vector<Pose>* poses_ = nullptr;
  const VecX* velocity_ = nullptr;
  double h_ = 0;
  Purpose purpose_ = Purpose::Motion;
  int bodyVelocities_ = 0;
  MatX matrix_;
  VecX rhs_;
};

}  // namespace susp
