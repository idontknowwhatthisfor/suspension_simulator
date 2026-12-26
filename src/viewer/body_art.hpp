// A see-through car body or an open tube frame, so the suspension stays visible.
#pragma once

#include "core/body.hpp"
#include "core/vehicle_spec.hpp"
#include "viewer/render.hpp"

namespace susp {

class BodyArt {
 public:
  explicit BodyArt(const VehicleSpec& vehicle);
  ~BodyArt();
  BodyArt(const BodyArt&) = delete;
  BodyArt& operator=(const BodyArt&) = delete;

  // Draw after everything solid.
  void draw(Renderer& r, const Pose& chassis) const;
  GroundShadow shadow(const Pose& chassis) const;

 private:
  void shapeCar(const VehicleSpec& vehicle);
  void shapeBuggy(const VehicleSpec& vehicle);

  bool buggy_;
  Mesh shell_{};    // of a car, or the frame of a buggy
  Mesh fittings_{};  // of a buggy: engine, seats, tank and skid plate
  Vec3 middle_ = Vec3::Zero();  // of the body, from the chassis centre of mass
  double halfLength_, halfWidth_;
};

}  // namespace susp
