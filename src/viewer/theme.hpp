// Colours shared by the 3D scene and the charts.
#pragma once

#include <raylib.h>

namespace susp::theme {

// Interface
inline constexpr Color kSurface{255, 255, 255, 255};
inline constexpr Color kInk{25, 25, 25, 255};
inline constexpr Color kInkSoft{102, 102, 102, 255};
inline constexpr Color kGrid{231, 231, 231, 255};
inline constexpr Color kAxis{194, 194, 194, 255};
inline constexpr Color kBorder{11, 11, 11, 26};
inline constexpr Color kAccent{37, 125, 224, 255};
inline constexpr Color kAccentPale{204, 227, 253, 255};
inline constexpr Color kWarning{251, 179, 21, 255};
inline constexpr Color kCritical{220, 60, 61, 255};

// One colour per wheel, used for its line in every chart and its hub cap in
// the 3D scene. The order is checked for colour-blind safety; keep it.
inline constexpr Color kSeries[4] = {
    {37, 125, 224, 255},   // blue: (front) left
    {244, 114, 48, 255},   // orange: (front) right
    {0, 184, 148, 255},    // aqua: rear left
    {242, 166, 0, 255},    // yellow: rear right
};

// Scene
inline constexpr Color kSky{236, 239, 242, 255};
inline constexpr Color kGround{214, 218, 222, 255};
inline constexpr Color kGroundLine{186, 192, 198, 255};
inline constexpr Color kFrame{176, 184, 192, 255};   // chassis
inline constexpr Color kPart{120, 131, 142, 255};    // arms and uprights
inline constexpr Color kLink{88, 98, 108, 255};      // rods
inline constexpr Color kSteering{106, 76, 226, 255};  // steered rods
inline constexpr Color kJoint{52, 58, 64, 255};
inline constexpr Color kSpring{214, 62, 58, 255};
inline constexpr Color kDamper{70, 76, 82, 255};
inline constexpr Color kBar{0, 138, 23, 255};        // anti-roll bar
inline constexpr Color kTire{44, 47, 51, 255};
inline constexpr Color kRim{205, 210, 215, 255};

}  // namespace susp::theme
