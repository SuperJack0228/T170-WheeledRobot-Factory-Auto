#include "internal/runtime.h"
#include "t170/telemetry/dispatch_metrics.h"
#include "t170/telemetry/manipulator_feedback.h"
#include "t170/common/units.h"
#include "t170/hardware/gripper.hpp"
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>

namespace orch {
namespace {
std::atomic<bool> reporter_stopping{false};
std::mutex reporter_mutex;
std::thread reporter_thread;
}

void publish_dispatch_pose(double x,double y,double angle,const std::string &station) {dispatch_gateway().update_pose(x,y,angle,station);}

void publish_dispatch_battery(double level)
{
    if (!std::isfinite(level))
        return;
    double pct = level;
    if (pct <= 1.5)
        pct *= 100.0;
    pct = std::clamp(pct, 0.0, 100.0);
    dispatch_gateway().update_battery(static_cast<int>(std::lround(pct)));
}

void publish_dispatch_manipulators()
{
    if(!dispatch_board_snapshot().active || !g_hw)return;
    // Dispatch entry also seeds the fields before constructing the SDK client.
    // Serialize these two publishers without ever waiting on motion/control.
    static std::mutex publication_mutex;
    std::unique_lock publication(publication_mutex,std::try_to_lock);
    if(!publication)return;
    t170::integration::dispatch::ManipulatorStatus status;
    auto &cache=t170::telemetry::manipulator_feedback_cache();
    for(int hand=0;hand<2;++hand) {
        const auto actual=cache.read(hand);
        if(!actual)continue; // Never fabricate a zero pose or use commanded angles.
        std::array<float,7> degrees;
        for(int j=0;j<7;++j)degrees[j]=static_cast<float>(actual->device_rad[j]*rad2deg);
        (hand==0?status.left_joint_angles_deg:status.right_joint_angles_deg)=degrees;
    }
    // feedback() only copies the gripper controller's cached state under its
    // short mutex; it never opens the port or sends a gripper command.
    static t170::telemetry::GripperOpenSwitch switches[2];
    std::optional<bool> open[2];
    if(g_hw->g) {
        const auto &cfg=g_hw->g->config();
        for(int hand=0;hand<2;++hand) {
            const auto fb=g_hw->g->feedback(hand==0?gripper::Side::Left:gripper::Side::Right);
            open[hand]=switches[hand].update(fb.position_rad,cfg.open_position_rad,cfg.close_position_rad,
                fb.have_feedback && fb.io_ok && fb.merror==0);
        }
    }
    // The SDK has one switch. Unknown/missing feedback cannot assert both open.
    status.is_gripper_open=t170::telemetry::both_grippers_open(open[0],open[1]).value_or(false);
    dispatch_gateway().update_manipulators(status);
}

namespace {
void chassis_status_loop()
{
    while (!reporter_stopping.load())
    {
        // Independent of chassis connectivity, task waits and the hardware
        // action mutex. The existing SDK POSE sender owns the 2-second wire cycle.
        try {publish_dispatch_manipulators();}
        catch(const std::exception &e) {
            std::cerr<<"[dispatch_telemetry] manipulator publication failed: "<<e.what()<<'\n';
        }
        catch(...) {std::cerr<<"[dispatch_telemetry] manipulator publication failed\n";}
        if (ensure_chassis())
        {
            Chassis &robot = chassis_seer();
            double x = 0, y = 0, angle = 0, confidence = 0;
            std::string cur, last;
            int loc_state = 0;
            bool in_forbidden = false;
            if (robot.GetLocation(x, y, angle, cur, last, confidence, loc_state, in_forbidden) == 0)
                publish_dispatch_pose(x, y, angle, cur);
            double level = 0, voltage = 0, current = 0, temp = 0;
            bool charging = false;
            int cycle = 0;
            if (robot.GetBattery(level, charging, voltage, current, temp, cycle) == 0)
                publish_dispatch_battery(level);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(500));
    }
}
}

void start_chassis_status_reporter()
{
    std::lock_guard<std::mutex> lock(reporter_mutex);
    if(reporter_thread.joinable()) return;
    reporter_stopping=false;
    reporter_thread=std::thread(chassis_status_loop);
    std::cout << "[orch] 状态缓存更新已启动：2Hz 底盘/电量/站名；调度期间同步双臂实测电机角(度)和双爪开关，沿用SDK的2秒发送周期\n";
}
}

namespace orch {
void stop_chassis_status_reporter() {
    std::lock_guard<std::mutex> lock(reporter_mutex);
    reporter_stopping=true;
    if(reporter_thread.joinable()) reporter_thread.join();
}
}
