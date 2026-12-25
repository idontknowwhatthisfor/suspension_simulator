// A see-through car body, so the suspension stays visible.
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
  Mesh shell_{};
  Vec3 middle_ = Vec3::Zero();  // of the body, from the chassis centre of mass
  double halfLength_, halfWidth_;
};

}  // namespace susp
