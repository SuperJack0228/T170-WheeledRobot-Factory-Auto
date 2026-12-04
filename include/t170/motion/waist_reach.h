#pragma once
#include <algorithm>
#include <cmath>
namespace t170::motion {
// Absolute positions prevent adding the same allowance again after RETRY or
// when changing from near rows to the existing far-row forward position.
inline double reach_forward_delta(double current,double nominal,double allowance,
                                   double step,double maximum) {
    if(!std::isfinite(current) || !std::isfinite(nominal) || !std::isfinite(allowance) ||
       !std::isfinite(step) || !std::isfinite(maximum) || allowance<0 || step<=0)return 0;
    const double cap=std::min(nominal+allowance,maximum);
    return std::max(0.,std::min(step,cap-current));
}
}
