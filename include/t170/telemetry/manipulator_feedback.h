#pragma once
#include <array>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <optional>

namespace t170::telemetry {
struct ActualArmFeedback {
    std::array<double,7> device_rad{};
    std::chrono::steady_clock::time_point sampled_at{};
    std::uint64_t generation=0;
};

// Only accepted measured frames enter this cache, never command references.
// Both reader and writer use try_lock: telemetry cannot make the control loop
// wait or add device queries. Contention drops a telemetry sample, not motion.
class ManipulatorFeedbackCache {
    struct Slot {std::mutex mutex;ActualArmFeedback value;};
    std::array<Slot,2> slots_; // 0 left, 1 right, each in J1..J7 order.
public:
    bool publish(int hand,const std::array<double,7> &device_rad) {
        if(hand<0 || hand>1)return false;
        for(double value:device_rad)if(!std::isfinite(value))return false;
        auto &slot=slots_[hand];std::unique_lock lock(slot.mutex,std::try_to_lock);
        if(!lock)return false;
        slot.value.device_rad=device_rad;
        slot.value.sampled_at=std::chrono::steady_clock::now();
        ++slot.value.generation;return true;
    }
    std::optional<ActualArmFeedback> read(int hand) {
        if(hand<0 || hand>1)return {};
        auto &slot=slots_[hand];std::unique_lock lock(slot.mutex,std::try_to_lock);
        if(!lock || !slot.value.generation)return {};
        return slot.value;
    }
};
inline ManipulatorFeedbackCache &manipulator_feedback_cache() {
    static ManipulatorFeedbackCache cache;return cache;
}

// Binary display state, independent of grasp success/part presence. The
// midpoint handles both calibrated endpoint directions, with a small deadband.
class GripperOpenSwitch {
    std::optional<bool> state_;
public:
    std::optional<bool> update(double measured_rad,double open_rad,double close_rad,bool valid) {
        if(!valid || !std::isfinite(measured_rad) || !std::isfinite(open_rad) ||
           !std::isfinite(close_rad) || std::abs(open_rad-close_rad)<1e-6)return {};
        const double span=open_rad-close_rad;
        const double opening=(measured_rad-close_rad)/span;
        const double deadband=std::min(.05,.15/std::abs(span));
        if(!state_)state_=opening>=.5;
        else if(opening>=.5+deadband)state_=true;
        else if(opening<=.5-deadband)state_=false;
        return state_;
    }
};
inline std::optional<bool> both_grippers_open(std::optional<bool> left,std::optional<bool> right) {
    if((left && !*left) || (right && !*right))return false;
    if(left && right)return *left && *right;
    return {}; // Keep the SDK's previous value if the state is unknown.
}
} // namespace t170::telemetry
