#include "t170/app/maintenance.h"
#include "../../tasks/internal/runtime.h"
#include "t170/common/paths.h"
#include "t170/hardware/device_bus.h"
#include "t170/skills/legacy/profiles.h"
#include "t170/skills/legacy/runtime.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <mutex>
#include <thread>

namespace orch {
namespace {
constexpr double kStopBatteryPct = 5.0;
constexpr int kSamplePeriodMs = 10000;
constexpr int kHoldMs = 2000;

struct BatterySample {
    bool ok = false;
    double pct = 0;
    double voltage = 0;
    bool charging = false;
};

bool read_battery(BatterySample &out)
{
    out = {};
    if (!ensure_chassis())
        return false;
    double level = 0, voltage = 0, current = 0, temp = 0;
    bool charging = false;
    int cycle = 0;
    if (chassis_seer().GetBattery(level, charging, voltage, current, temp, cycle) != 0)
        return false;
    if (!std::isfinite(level))
        return false;
    double pct = level;
    if (pct <= 1.5)
        pct *= 100.0;
    if (pct < 0.0)
        pct = 0.0;
    if (pct > 100.0)
        pct = 100.0;
    out.ok = true;
    out.pct = pct;
    out.voltage = voltage;
    out.charging = charging;
    return true;
}

class BatteryLog {
    std::chrono::steady_clock::time_point start_;
    std::ofstream file_;
    std::mutex mutex_;
    std::atomic<bool> low_{false};
    std::atomic<bool> stop_{false};
    std::thread sampler_;

    double elapsed_s() const
    {
        return std::chrono::duration<double>(std::chrono::steady_clock::now() - start_).count();
    }
    void write(const char *event, const BatterySample &sample)
    {
        const double t = elapsed_s();
        std::lock_guard<std::mutex> lock(mutex_);
        std::cout << std::fixed << std::setprecision(1)
                  << "[endurance] t_s=" << t
                  << " battery_pct=" << (sample.ok ? sample.pct : -1.0)
                  << " voltage_v=" << sample.voltage
                  << " charging=" << (sample.charging ? 1 : 0)
                  << " event=" << event << "\n";
        if (!file_)
            return;
        file_ << std::fixed << std::setprecision(3) << t << ','
              << std::setprecision(2) << (sample.ok ? sample.pct : -1.0) << ','
              << sample.voltage << ',' << (sample.charging ? 1 : 0) << ','
              << event << '\n';
        file_.flush();
    }
public:
    bool open()
    {
        start_ = std::chrono::steady_clock::now();
        const auto dir = t170::paths::log_directory();
        std::error_code ec;
        std::filesystem::create_directories(dir, ec);
        const auto stamp = std::chrono::system_clock::now();
        const std::time_t clock = std::chrono::system_clock::to_time_t(stamp);
        std::tm local{};
        localtime_r(&clock, &local);
        char name[64];
        std::strftime(name, sizeof(name), "endurance_%Y%m%d_%H%M%S.csv", &local);
        const auto path = dir / name;
        file_.open(path);
        if (!file_)
        {
            std::cerr << "[endurance] 无法写电量记录 " << path << "\n";
            return false;
        }
        file_ << "elapsed_s,battery_pct,voltage_v,charging,event\n";
        std::cout << "[endurance] 电量记录 " << path << "\n";
        return true;
    }
    void note(const char *event)
    {
        BatterySample sample;
        read_battery(sample);
        if (sample.ok && sample.pct <= kStopBatteryPct)
            low_.store(true);
        write(event, sample);
    }
    void start_sampler()
    {
        sampler_ = std::thread([this] {
            while (!stop_.load())
            {
                for (int waited = 0; waited < kSamplePeriodMs && !stop_.load(); waited += 100)
                    std::this_thread::sleep_for(std::chrono::milliseconds(100));
                if (stop_.load())
                    break;
                note("sample");
            }
        });
    }
    void stop_sampler()
    {
        stop_.store(true);
        if (sampler_.joinable())
            sampler_.join();
    }
    bool low() const { return low_.load(); }
    bool stop_requested() const { return low() || hardware_abort_requested(); }
};

int hold_pose(BatteryLog &log)
{
    for (int waited = 0; waited < kHoldMs; waited += 100)
    {
        if (log.stop_requested())
            return log.low() ? 1 : -4;
        hardware_abort_sleep_ms(100);
    }
    return log.stop_requested() ? (log.low() ? 1 : -4) : 0;
}

int move_pair(bool grasp_pose, BatteryLog &log)
{
    if (log.stop_requested())
        return log.low() ? 1 : -4;
    const double z = grasp_pose ? waist_ready_z() : g_move_cfg.waist.layer3_home(2);
    const char *pose = grasp_pose ? "传送带抓取准备" : "home";
    std::cout << "[endurance] 同时运动 " << pose
              << "，腰只升降到 z=" << std::fixed << std::setprecision(4) << z << " m\n";
    std::atomic<int> arm_rc{0};
    std::atomic<int> waist_rc{0};
    std::thread arms([&] {
        try
        {
            const bool ok = grasp_pose
                                ? move_box::move_arms_to_belt_ready(
                                      *g_hw->arm_r, *g_hw->arm_l, g_move_cfg.conveyor)
                                : move_box::move_arms_to_home(*g_hw->arm_r, *g_hw->arm_l);
            arm_rc.store(ok && !hardware_abort_requested() ? 0 : (hardware_abort_requested() ? -4 : -5));
        }
        catch (const std::exception &ex)
        {
            std::cerr << "[endurance] 手臂异常: " << ex.what() << "\n";
            arm_rc.store(-5);
        }
    });
    std::thread waist([&] {
        try
        {
            const bool ok = move_box::waist_layer3_move_z_only(
                *g_hw->waist, *g_hw->layer3, z, false, false);
            waist_rc.store(ok && !hardware_abort_requested() ? 0 : (hardware_abort_requested() ? -4 : -5));
        }
        catch (const std::exception &ex)
        {
            std::cerr << "[endurance] 腰升降异常: " << ex.what() << "\n";
            waist_rc.store(-5);
        }
    });
    arms.join();
    waist.join();
    if (arm_rc.load() != 0)
        return arm_rc.load();
    if (waist_rc.load() != 0)
        return waist_rc.load();
    log.note(grasp_pose ? "pose_grasp_ready" : "pose_home");
    return hold_pose(log);
}
}

int go_endurance()
{
    if (g_hw == nullptr || g_hw->arm_r == nullptr || g_hw->arm_l == nullptr ||
        g_hw->waist == nullptr || g_hw->layer3 == nullptr)
    {
        std::cerr << "[endurance] 手臂或腰未初始化\n";
        return -1;
    }
    BatteryLog log;
    if (!log.open())
        return -1;
    BatterySample first;
    if (!read_battery(first))
    {
        std::cerr << "[endurance] 读不到底盘电量，不开始运动\n";
        log.note("battery_unavailable");
        return -6;
    }
    log.note("start");
    std::cout << std::fixed << std::setprecision(1)
              << "[endurance] 开始计时，初始电量 " << first.pct
              << "%，低于等于 " << kStopBatteryPct << "% 停止\n"
              << "[endurance] 手臂：传送带一准备 tcp ↔ 关节 Home，到位停 2s\n"
              << "[endurance] 腰：只升降 home z=" << std::setprecision(4)
              << g_move_cfg.waist.layer3_home(2) << " m ↔ 抓取 z="
              << waist_ready_z() << " m，与手臂同时动\n";
    if (first.pct <= kStopBatteryPct)
    {
        log.note("stop_low_battery");
        std::cout << "[endurance] 电量已不高于 " << kStopBatteryPct << "%，不运动\n";
        return 1;
    }
    log.start_sampler();
    int rc = 0;
    for (int cycle = 1; rc == 0; ++cycle)
    {
        std::cout << "\n======== [endurance] 第 " << cycle << " 圈 ========\n";
        rc = move_pair(true, log);
        if (rc != 0)
            break;
        rc = move_pair(false, log);
    }
    log.stop_sampler();
    if (rc == 1 || log.low())
    {
        log.note("stop_low_battery");
        std::cout << "[endurance] 电量降至 " << kStopBatteryPct << "% 或以下，停止运动\n";
        return 1;
    }
    if (rc == -4 || hardware_abort_requested())
    {
        log.note("stop_abort");
        std::cout << "[endurance] 已中止\n";
        return -4;
    }
    log.note("stop_motion_fail");
    std::cerr << "[endurance] 运动失败 code=" << rc << "\n";
    return rc == 0 ? -5 : rc;
}
}
