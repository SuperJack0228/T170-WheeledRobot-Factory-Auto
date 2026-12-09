#pragma once
#include "LowerBody.h"
#include <array>
#include <string>
#include <vector>

namespace t170::motion {
// Same ordering/signs as WaistRobot: ankle, knee, hip, roll, yaw.
inline constexpr std::array<unsigned, 5> waist_bootstrap_ids{4, 3, 2, 5, 1};
inline constexpr std::array<double, 5> waist_bootstrap_directions{-1, -1, 1, 1, 1};
struct WaistBootstrapOptions {
    double height_m = .35;
    double linear_speed_m_s = .015;
    double joint_speed_rad_s = .08;
    double period_s = .02;
};
struct WaistBootstrapSample {
    LowerBody::Joints5 joints;
    double time_s = 0;
    int phase = 0; // 0: initial, 1: lift at fixed XY, 2: recenter X at lifted Z.
};
struct WaistBootstrapPlan {
    std::vector<WaistBootstrapSample> samples;
    double duration_s = 0;
};
// Driver limits are inclusive, WITHOUT a safety inset. A measured start beyond
// a bound is allowed only while its existing violation monotonically decreases.
WaistBootstrapPlan plan_waist_bootstrap(const LowerBody::Joints5 &start,
    const LowerBody::Joints5 &minimum, const LowerBody::Joints5 &maximum,
    const WaistBootstrapOptions &options = {});
}
