#include "internal/state.h"
#include "t170/config/access.h"
#include "t170/common/logging.h"
#include "t170/hardware/device_bus.h"
#include "t170/motion/servo.h"
#include "t170/vision/debug.h"
#include <cmath>
#include <cstdlib>
#include <exception>
#include <iostream>
#include <thread>
#include <yaml-cpp/yaml.h>
#include <fstream>

namespace t170::app::detail {
bool init_hardware(std::string &err)
{
    if (!load_move_box_config(default_move_box_config_path(), g_move_cfg, err))
        return false;
    std::cout << "[paths] root=" << project_root_dir()
              << " config=" << t170::paths::config_directory()
              << " logs=" << t170::paths::log_directory() << std::endl;
    print_move_box_config(g_move_cfg);
    t170::config::capture_startup_resources(t170::paths::config_directory().string());
    // Pure algorithm construction/readback before enabling grippers or motion.
    const std::string arm_yaml=t170::paths::config_file("Robot_Model.yaml").string();
    const auto arm_model=YAML::LoadFile(t170::paths::config_file("arm_model_metadata.yaml").string())["model_id"].as<std::string>();
    state().robot_id=g_move_cfg.chassis.sequence_number;state().robot_model=arm_model;
    g_arm_r=std::make_unique<Arm>("T7_170",arm_model,"right",arm_yaml);
    g_arm_l=std::make_unique<Arm>("T7_170",arm_model,"left",arm_yaml);
    vision_debug_init_from_env();
    pose_vis_set_save_debug(vision_debug_save_pairs());
    pose_vis_set_gui_enabled(vision_debug_gui());

    if (!init_socketcan())
    {
        err = device_scan_error();
        return false;
    }
    hand_socketid_bind();
    try {
        YAML::Node snapshot;snapshot["schema_version"]=1;snapshot["robot_id"]=g_move_cfg.chassis.sequence_number;
        snapshot["robot_model"]=arm_model;snapshot["joint_coordinates"]="sdk_mdh_model_rad";
        for(Arm *arm:{g_arm_r.get(),g_arm_l.get()}) {
            if(arm->definition().hand==1 && right_arm_motors_locked())continue;
            t170::motion::ArmJoints low,high;
            for(int j=0;j<7;++j)
                if(!motor_read_position_limits(arm->can_id_list[j],low(j),high(j)))
                    throw std::runtime_error("Cannot read arm driver limits, id="+std::to_string(arm->can_id_list[j]));
            arm->install_device_limits(low,high);
            const auto bounds=arm->effective_limits();
            std::cout<<"[arm_limits] side="<<arm->definition().side<<" device_min_deg="<<low*180/M_PI
                <<" device_max_deg="<<high*180/M_PI<<" effective_model_min_deg="<<bounds.minimum*180/M_PI
                <<" effective_model_max_deg="<<bounds.maximum*180/M_PI<<'\n';
            if(arm->Check_Joint_Limit(arm->definition().home))
                throw std::runtime_error("Configured joint Home outside effective limits: "+arm->definition().side);
            // Seed read-only dispatch telemetry before any task/control loop.
            // Failure only postpones telemetry; normal motion owns its IO checks.
            try {
                wrist_servo::Joints actual;
                if(!wrist_servo::read_joint_feedback(arm->definition().hand,actual))
                    std::cerr<<"[dispatch_telemetry] initial arm feedback unavailable side="<<arm->definition().side<<'\n';
            } catch(const std::exception &e) {
                std::cerr<<"[dispatch_telemetry] initial sample skipped side="<<arm->definition().side<<" reason="<<e.what()<<'\n';
            }
            auto node=snapshot[arm->definition().side];node["can_ids"]=arm->can_id_list;
            for(int j=0;j<7;++j) {
                node["device_min_rad"].push_back(low(j));node["device_max_rad"].push_back(high(j));
                node["effective_model_min_rad"].push_back(bounds.minimum(j));
                node["effective_model_max_rad"].push_back(bounds.maximum(j));
                node["home_model_rad"].push_back(arm->definition().home(j));
            }
        }
        const auto path=t170::logging::file("arm_limits.yaml");std::ofstream out(path);out<<snapshot;
        if(out)std::cout<<"[arm_limits] snapshot="<<path<<'\n';
        else std::cerr<<"[arm_limits] snapshot write failed: "<<path<<'\n';
    }catch(const std::exception &e){err=e.what();return false;}

    gripper::Config grip_cfg;
    grip_cfg.grasp_torque_limit_nm = 4.5;
    grip_cfg.soft_torque_limit_nm = 4.0;
    grip_cfg.pos_filter = 0.5;
    grip_cfg.soft_slew_rate = 100.0;
    grip_cfg.soft_coast_margin_rad = 0.12;
    grip_cfg.detect_retries = 2;
    try
    {
        g_grip = std::make_unique<gripper::Gripper>(grip_cfg);
        if (!g_grip->start())
        {
            err = "夹爪启动失败：一个夹爪都没有";
            return false;
        }
    }
    catch (const std::exception &ex)
    {
        err = std::string("夹爪初始化失败: ") + ex.what();
        return false;
    }

    g_pipeline = std::make_unique<PosePipeline>();
    if (!g_pipeline->init(err))
        return false;

    g_waist = std::make_unique<WaistRobot>();
    rev_motor_error(0);
    rev_motor_error(1);
    motor_speed_change();

    // 腰的 layer3 是绝对笛卡尔位姿，不能假设上电时它在 home：上一次进程可能把它停在别处，
    // 按错误的起点算出的"降腰"目标会把躯干移到非预期高度。这里只回读不运动。
    g_layer3 = g_move_cfg.waist.layer3_home;
    if (!move_box::sync_waist_layer3_from_encoders(*g_waist, g_layer3, "启动"))
    {
        g_layer3 = g_move_cfg.waist.layer3_home;
        std::cerr << "[waist] 警告：腰部位置未知，抓取流程中的腰部运动已禁用，请先执行 home\n";
    }
    g_session.g = g_grip.get();
    g_session.arm_r = g_arm_r.get();
    g_session.arm_l = g_arm_l.get();
    g_session.waist = g_waist.get();
    g_session.layer3 = &g_layer3;
    g_session.pipeline = g_pipeline.get();
    g_session.abort = &g_abort;
    orch::g_hw = &g_session;
    state().chassis=t170::hardware::make_seer_chassis(g_move_cfg.chassis.host);
    state().gateway=t170::integration::dispatch::make_robot_client_gateway();
    state().services=std::make_unique<t170::tasks::Services>(t170::tasks::Services{*state().chassis,*state().gateway});
    t170::tasks::bind_services(state().services.get());
    can_io_fault_clear();
    return true;
}
}
