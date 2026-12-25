// Springs, dampers, stops, anti-roll bars, torsion springs and bushings.
#pragma once

#include <vector>

#include "core/assembly.hpp"
#include "core/step_equations.hpp"

namespace susp {

// What a force element is doing right now.
struct ForceOutput {
  double length = 0;  // m between its ends; twist in rad for torsion springs,
                      // height difference in m for anti-roll bars
  double speed = 0;   // rate of change of `length`
  double force = 0;   // N pushing the ends apart (N m for torsion springs)
};

// Adds every force element of the model to the equations. `settled` holds the
// speed that each damper with a lag has got used to; see followSpeed.
void applyForceElements(const Assembly& assembly, const std::vector<Pose>& poses,
                        const std::vector<double>& settled, StepEquations& equations,
                        std::vector<ForceOutput>& outputs);

// Lets the dampers with a lag get used to their speed over a time step.
void followSpeed(const Assembly& assembly, const std::vector<ForceOutput>& outputs, double timeStep,
                 std::vector<double>& settled);

// The push of a spring_damper or bump_stop at a given length and lengthening
// speed, with its slopes.
struct PushLaw {
  double force = 0, perLength = 0, perSpeed = 0;
};
PushLaw evaluatePush(const ForceMount& mount, double length, double speed, double settled);

}  // namespace susp
