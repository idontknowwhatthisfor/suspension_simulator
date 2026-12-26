#include "core/step_equations.hpp"

namespace susp {

void StepEquations::begin(const System& system, const std::vector<double>& spinInertias,
                          const std::vector<Pose>& poses, const VecX& velocity, const Vec3& gravity,
                          double h, Purpose purpose) {
  system_ = &system;
  poses_ = &poses;
  velocity_ = &velocity;
  h_ = h;
  purpose_ = purpose;
  bodyVelocities_ = system.velocityCount();
  const int n = bodyVelocities_ + static_cast<int>(spinInertias.size());
  matrix_.setZero(n, n);
  rhs_.setZero(n);
  for (size_t i = 0; i < system.bodies().size(); ++i) {
    const int at = system.offset(static_cast<int>(i));
    if (at < 0) continue;
    const Body& body = system.bodies()[i];
    matrix_.block<3, 3>(at, at).diagonal().setConstant(body.mass);
    matrix_.block<3, 3>(at + 3, at + 3) = body.inertia;
    rhs_.segment<3>(at) = h * body.mass * gravity;
    if (purpose == Purpose::Motion) {
      const Vec3 w = velocity.segment<3>(at + 3);
      const Vec3 momentum = body.inertia * w;
      const Mat3 change = skew(momentum) - skew(w) * body.inertia;
      rhs_.segment<3>(at + 3) = -h * w.cross(momentum);
      matrix_.block<3, 3>(at + 3, at + 3) -= velocityWeight(0.5) * change;
    }
  }
  for (size_t i = 0; i < spinInertias.size(); ++i) {
    const int at = bodyVelocities_ + static_cast<int>(i);
    matrix_(at, at) = spinInertias[i];
  }
}

StepEquations::Row3 StepEquations::pointMap(int body, const Vec3& p) const {
  const Pose& pose = (*poses_)[static_cast<size_t>(body)];
  Row3 map;
  map.leftCols<3>().setIdentity();
  map.rightCols<3>() = -skew(p - pose.p) * pose.R;
  return map;
}

Vec3 StepEquations::angularVelocity(int body) const {
  const int at = system_->offset(body);
  if (at < 0) return Vec3::Zero();
  return (*poses_)[static_cast<size_t>(body)].R * velocity_->segment<3>(at + 3);
}

Vec3 StepEquations::pointVelocity(int body, const Vec3& p) const {
  const int at = system_->offset(body);
  if (at < 0) return Vec3::Zero();
  return velocity_->segment<3>(at) +
         angularVelocity(body).cross(p - (*poses_)[static_cast<size_t>(body)].p);
}

void StepEquations::addRotationStiffness(int body, const Mat3& dQdAngle) {
  const int at = system_->offset(body) + 3;
  matrix_.block<3, 3>(at, at) -= positionWeight(0.5) * dQdAngle;
  if (const double w = carryWeight(0.5); w > 0) {
    rhs_.segment<3>(at) += w * (dQdAngle * velocity_->segment<3>(at));
  }
}

void StepEquations::addForce(int a, const Vec3& pa, int b, const Vec3& pb, const Vec3& force,
                             const Mat3& dFdx, const Mat3& dFdv, double theta) {
  const int oa = system_->offset(a), ob = system_->offset(b);
  const Vec3 impulse = forceWeight() * force +
                       carryWeight(theta) * (dFdx * (pointVelocity(b, pb) - pointVelocity(a, pa)));
  const Mat3 coupling = velocityWeight(theta) * dFdv + positionWeight(theta) * dFdx;
  Row3 ma, mb;
  if (oa >= 0) ma = -pointMap(a, pa);
  if (ob >= 0) mb = pointMap(b, pb);
  if (oa >= 0) {
    rhs_.segment<6>(oa) += ma.transpose() * impulse;
    matrix_.block<6, 6>(oa, oa) -= ma.transpose() * coupling * ma;
  }
  if (ob >= 0) {
    rhs_.segment<6>(ob) += mb.transpose() * impulse;
    matrix_.block<6, 6>(ob, ob) -= mb.transpose() * coupling * mb;
  }
  if (oa >= 0 && ob >= 0) {
    matrix_.block<6, 6>(oa, ob) -= ma.transpose() * coupling * mb;
    matrix_.block<6, 6>(ob, oa) -= mb.transpose() * coupling * ma;
  }
  const auto leverage = [&](int body, const Vec3& p, const Vec3& f) {
    const Pose& pose = (*poses_)[static_cast<size_t>(body)];
    addRotationStiffness(body, skew(pose.R.transpose() * (p - pose.p)) * skew(pose.R.transpose() * f));
  };
  if (oa >= 0) leverage(a, pa, -force);
  if (ob >= 0) leverage(b, pb, force);
}

void StepEquations::addTorque(int a, int b, const Vec3& torque, const Mat3& dTdAngle,
                              const Mat3& dTdOmega, double theta) {
  const int oa = system_->offset(a), ob = system_->offset(b);
  const Vec3 impulse =
      forceWeight() * torque + carryWeight(theta) * (dTdAngle * (angularVelocity(b) - angularVelocity(a)));
  const Mat3 coupling = velocityWeight(theta) * dTdOmega + positionWeight(theta) * dTdAngle;
  const Mat3 ra = oa >= 0 ? (*poses_)[static_cast<size_t>(a)].R : Mat3(Mat3::Zero());
  const Mat3 rb = ob >= 0 ? (*poses_)[static_cast<size_t>(b)].R : Mat3(Mat3::Zero());
  if (oa >= 0) {
    rhs_.segment<3>(oa + 3) -= ra.transpose() * impulse;
    matrix_.block<3, 3>(oa + 3, oa + 3) -= ra.transpose() * coupling * ra;
    addRotationStiffness(a, skew(ra.transpose() * -torque));
  }
  if (ob >= 0) {
    rhs_.segment<3>(ob + 3) += rb.transpose() * impulse;
    matrix_.block<3, 3>(ob + 3, ob + 3) -= rb.transpose() * coupling * rb;
    addRotationStiffness(b, skew(rb.transpose() * torque));
  }
  if (oa >= 0 && ob >= 0) {
    matrix_.block<3, 3>(oa + 3, ob + 3) += ra.transpose() * coupling * rb;
    matrix_.block<3, 3>(ob + 3, oa + 3) += rb.transpose() * coupling * ra;
  }
}

void StepEquations::addAlong(const std::vector<Part>& parts, double force, double dFdx, double dFdv,
                             double theta) {
  double speed = 0;
  for (const auto& p : parts) speed += p.direction.dot(pointVelocity(p.body, p.point));
  const double impulse = forceWeight() * force + carryWeight(theta) * dFdx * speed;
  const double coupling = velocityWeight(theta) * dFdv + positionWeight(theta) * dFdx;
  for (const auto& p : parts) {
    const int op = system_->offset(p.body);
    if (op < 0) continue;
    const Eigen::Matrix<double, 6, 1> row = pointMap(p.body, p.point).transpose() * p.direction;
    rhs_.segment<6>(op) += impulse * row;
    for (const auto& q : parts) {
      const int oq = system_->offset(q.body);
      if (oq < 0) continue;
      const Eigen::Matrix<double, 6, 1> other = pointMap(q.body, q.point).transpose() * q.direction;
      matrix_.block<6, 6>(op, oq) -= coupling * row * other.transpose();
    }
  }
}

StepEquations::WheelMap StepEquations::wheelMap(int body, int wheel, const Vec3& center,
                                                const Vec3& axle, const Vec3& p) const {
  const Pose& pose = (*poses_)[static_cast<size_t>(body)];
  const Vec3 arm = p - center;
  WheelMap map;
  map.bodyAt = system_->offset(body);
  map.spinAt = bodyVelocities_ + wheel;
  map.body.leftCols<3>().setIdentity();
  map.body.rightCols<3>() =
      -(skew(center - pose.p) + skew(arm) * (Mat3::Identity() - axle * axle.transpose())) * pose.R;
  map.spin = axle.cross(arm);
  return map;
}

void StepEquations::addWheelForce(const WheelMap& map, const Vec3& force, const Mat3& dFdx,
                                  const Mat3& dFdv, double theta) {
  const int at = map.bodyAt, spinAt = map.spinAt;
  const Vec3 impulse = forceWeight() * force + carryWeight(theta) * (dFdx * map.velocity(*velocity_));
  const Mat3 coupling = velocityWeight(theta) * dFdv + positionWeight(theta) * dFdx;
  rhs_.segment<6>(at) += map.body.transpose() * impulse;
  rhs_[spinAt] += map.spin.dot(impulse);
  matrix_.block<6, 6>(at, at) -= map.body.transpose() * coupling * map.body;
  matrix_.block<6, 1>(at, spinAt) -= map.body.transpose() * coupling * map.spin;
  matrix_.block<1, 6>(spinAt, at) -= map.spin.transpose() * coupling * map.body;
  matrix_(spinAt, spinAt) -= map.spin.dot(coupling * map.spin);
}

void StepEquations::addSpinTorque(int wheel, int reaction, const Vec3& axle, double torque,
                                  double dTdOmega, double theta) {
  const int spinAt = bodyVelocities_ + wheel;
  const double coupling = velocityWeight(theta) * dTdOmega;
  rhs_[spinAt] += forceWeight() * torque;
  matrix_(spinAt, spinAt) -= coupling;
  const int at = system_->offset(reaction);
  if (at < 0) return;
  const Vec3 local = (*poses_)[static_cast<size_t>(reaction)].R.transpose() * axle;
  rhs_.segment<3>(at + 3) -= forceWeight() * torque * local;
  matrix_.block<3, 3>(at + 3, at + 3) -= coupling * local * local.transpose();
  matrix_.block<3, 1>(at + 3, spinAt) += coupling * local;
  matrix_.block<1, 3>(spinAt, at + 3) += coupling * local.transpose();
}

void StepEquations::addShaft(const std::vector<ShaftEnd>& ends, double torque, double dTdOmega, double theta) {
  std::vector<std::pair<int, double>> row;  // how much each velocity adds to the twisting speed
  for (const auto& e : ends) {
    row.emplace_back(bodyVelocities_ + e.wheel, e.share);
    const int at = system_->offset(e.carrier);
    if (at < 0) continue;
    const Vec3 local = (*poses_)[static_cast<size_t>(e.carrier)].R.transpose() * e.axle;
    for (int k = 0; k < 3; ++k) row.emplace_back(at + 3 + k, -e.share * local[k]);
  }
  const double impulse = forceWeight() * torque, coupling = velocityWeight(theta) * dTdOmega;
  for (const auto& [i, a] : row) {
    rhs_[i] += impulse * a;
    for (const auto& [j, b] : row) matrix_(i, j) -= coupling * a * b;
  }
}

void StepEquations::addGyroscope(int body, const Vec3& angularMomentum) {
  const int at = system_->offset(body);
  if (at < 0 || purpose_ != Purpose::Motion) return;
  const Vec3 local = (*poses_)[static_cast<size_t>(body)].R.transpose() * angularMomentum;
  const Vec3 w = velocity_->segment<3>(at + 3);
  rhs_.segment<3>(at + 3) += h_ * local.cross(w);
  matrix_.block<3, 3>(at + 3, at + 3) -= velocityWeight(0.5) * skew(local);
}

}  // namespace susp
