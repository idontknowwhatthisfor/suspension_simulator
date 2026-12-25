// Counts the ways a linkage can move, to catch missing or surplus joints
// before anything is simulated.
#pragma once

#include <string>
#include <vector>

#include "core/assembly.hpp"
#include "core/diagnostics.hpp"

namespace susp {

struct Mobility {
  int unknowns = 0;       // 6 per moving body
  int equations = 0;      // from all joints
  int independent = 0;    // equations that are not repeats of others
  int redundant = 0;      // repeats, not counting those of rubber bushings,
                          // which share load by giving way
  int wheelMotions = 0;   // independent ways the wheels can move
  std::vector<bool> canTravel;          // per wheel: can it move up and down?
  std::vector<std::string> idleBodies;  // can move while every wheel stays still

  int freedoms() const { return unknowns - independent; }
  int idle() const { return freedoms() - wheelMotions; }
};

// Analyses the joints at the design position with the steering held.
Mobility analyseMobility(const Assembly& assembly);

// Reports a linkage that cannot work as a suspension.
void judgeMobility(const Assembly& assembly, const Mobility& mobility, const std::string& file,
                   Diagnostics& diag);

}  // namespace susp
