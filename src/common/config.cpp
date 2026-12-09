#include "t170/common/config.h"

#include "t170/common/paths.h"
#include "t170/calibration/identity.h"
#include <filesystem>

#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <utility>

namespace
{

constexpr double kDegToRad = M_PI / 180.0;

template <typename T>
void read_value(const YAML::Node &node, const char *key, T &out)
{
    if (node && node[key])
        out = node[key].as<T>();
}

bool read_pose(const YAML::Node &node, Eigen::Matrix<double, 1, 6> &out)
{
    if (!node || !node.IsSequence() || node.size() != 6)
        return false;
    for (int i = 0; i < 3; ++i)
        out(i) = node[static_cast<size_t>(i)].as<double>();
    for (int i = 3; i < 6; ++i)
        out(i) = node[static_cast<size_t>(i)].as<double>() * kDegToRad;
    return true;
}

int clamp_algorithm_id(int value)
{
    // -1=沿用模型配置；0=PnP；1=mask重心；2=检测框中心
    if (value == 0 || value == 1 || value == 2)
        return value;
    return -1;
}

void load_conveyor_station(const YAML::Node &node, ConveyorStationConfig &dst, const char *name)
{
    if (!node)
        return;
    read_value(node, "waist_x", dst.waist_x);
    read_value(node, "waist_z", dst.waist_z);
    read_value(node, "head_yaw_deg", dst.head_yaw_deg);
    read_value(node, "head_pitch_deg", dst.head_pitch_deg);
    read_value(node, "head_roll_deg", dst.head_roll_deg);
    if (node["tcp"])
    {
        if (!read_pose(node["tcp"]["right"], dst.tcp.right) ||
            !read_pose(node["tcp"]["left"], dst.tcp.left))
            throw std::runtime_error(std::string(name) + ".tcp.left/right 必须各有 6 个数");
    }
    if (node["place_tcp"])
    {
        if (!read_pose(node["place_tcp"]["right"], dst.place_tcp.right) ||
            !read_pose(node["place_tcp"]["left"], dst.place_tcp.left))
            throw std::runtime_error(std::string(name) + ".place_tcp.left/right 必须各有 6 个数");
    }
    else if (node["tcp"])
        dst.place_tcp = dst.tcp;
    if (node["offset"])
    {
        read_value(node["offset"]["right"], "x", dst.offset_right.x);
        read_value(node["offset"]["right"], "y", dst.offset_right.y);
        read_value(node["offset"]["right"], "z", dst.offset_right.z);
        read_value(node["offset"]["left"], "x", dst.offset_left.x);
        read_value(node["offset"]["left"], "y", dst.offset_left.y);
        read_value(node["offset"]["left"], "z", dst.offset_left.z);
    }
    read_value(node, "prefer_belt", dst.prefer_belt);
    auto read_grasp_rpy = [](const YAML::Node &rpy, GraspRpyDeg &out) -> bool {
        if (!rpy || !rpy.IsSequence() || rpy.size() < 3)
            return false;
        out.rx = rpy[0].as<double>();
        out.ry = rpy[1].as<double>();
        out.rz = rpy[2].as<double>();
        return true;
    };
    if (node["grasp_rpy_deg"])
    {
        if (node["grasp_rpy_deg"]["left"] &&
            !read_grasp_rpy(node["grasp_rpy_deg"]["left"], dst.grasp_rpy_left))
            throw std::runtime_error(std::string(name) + ".grasp_rpy_deg.left 必须是 3 个数");
        if (node["grasp_rpy_deg"]["right"] &&
            !read_grasp_rpy(node["grasp_rpy_deg"]["right"], dst.grasp_rpy_right))
            throw std::runtime_error(std::string(name) + ".grasp_rpy_deg.right 必须是 3 个数");
    }
    if (node["grasp_offset"])
    {
        const YAML::Node go = node["grasp_offset"];
        if (go["left"] || go["right"])
        {
            read_value(go["left"], "x", dst.grasp_offset_left.x);
            read_value(go["left"], "y", dst.grasp_offset_left.y);
            read_value(go["left"], "z", dst.grasp_offset_left.z);
            read_value(go["right"], "x", dst.grasp_offset_right.x);
            read_value(go["right"], "y", dst.grasp_offset_right.y);
            read_value(go["right"], "z", dst.grasp_offset_right.z);
        }
        else
        {
            read_value(go, "x", dst.grasp_offset_left.x);
            read_value(go, "y", dst.grasp_offset_left.y);
            read_value(go, "z", dst.grasp_offset_left.z);
            dst.grasp_offset_right = dst.grasp_offset_left;
        }
    }
    if (node["grasp_tcp"])
    {
        if (!read_pose(node["grasp_tcp"]["right"], dst.grasp_tcp.right) ||
            !read_pose(node["grasp_tcp"]["left"], dst.grasp_tcp.left))
            throw std::runtime_error(std::string(name) + ".grasp_tcp.left/right 必须各有 6 个数");
    }
    else if (node["tcp"])
        dst.grasp_tcp = dst.tcp;
    read_value(node, "grasp_hover_above_m", dst.grasp_hover_above_m);
    read_value(node, "place_hover_above_m", dst.place_hover_above_m);
    read_value(node, "place_approach_vel_m_s", dst.place_approach_vel_m_s);
    read_value(node, "place_retract_vel_m_s", dst.place_retract_vel_m_s);
    read_value(node, "place_release_close_ratio", dst.place_release_close_ratio);
    if (!std::isfinite(dst.place_release_close_ratio) || dst.place_release_close_ratio < 0 ||
        dst.place_release_close_ratio > 1)
        throw std::runtime_error(std::string(name) + ".place_release_close_ratio 必须在 [0,1] 内");
    read_value(node, "grasp_approach_vel_m_s", dst.grasp_approach_vel_m_s);
    read_value(node, "grasp_retract_vel_m_s", dst.grasp_retract_vel_m_s);
    read_value(node, "grasp_descend_vel_m_s", dst.grasp_descend_vel_m_s);
    read_value(node, "next_hand_clearance_m", dst.next_hand_clearance_m);
    read_value(node, "next_hand_clearance_timeout_s", dst.next_hand_clearance_timeout_s);
    if (!std::isfinite(dst.next_hand_clearance_m) || dst.next_hand_clearance_m <= 0 ||
        !std::isfinite(dst.next_hand_clearance_timeout_s) || dst.next_hand_clearance_timeout_s <= 0)
        throw std::runtime_error("conveyor next-hand clearance/timeout must be positive");
    read_value(node, "grasp_waist_yaw_deg", dst.grasp_waist_yaw_deg);
    read_value(node, "grasp_ready_close_ratio", dst.grasp_ready_close_ratio);
    read_value(node, "yolo_roi_enable", dst.yolo_roi_enable);
    const auto read_window = [&](const char *key, ConveyorMarkerWindow &window) {
        const auto n = node[key];
        if (!n) return;
        if (!n.IsMap()) throw std::runtime_error(std::string(name) + "." + key + " 必须是对象");
        const auto range = [&](const char *axis, std::array<double, 2> &values) {
            const auto v = n[axis];
            if (!v || !v.IsSequence() || v.size() != 2)
                throw std::runtime_error(std::string(name) + "." + key + "." + axis + " 必须为 [最小值,最大值]（米）");
            const double lo = v[0].as<double>(), hi = v[1].as<double>();
            if (!std::isfinite(lo) || !std::isfinite(hi) || lo >= hi)
                throw std::runtime_error(std::string(name) + "." + key + "." + axis + " 范围无效");
            values = {lo, hi};
        };
        range("x_m", window.x_m);
        range("y_m", window.y_m);
    };
    read_window("grasp_window", dst.grasp_window);
    read_window("place_check_window", dst.place_check_window);
    read_value(node, "yolo_min_conf", dst.yolo_min_conf);
    if (node["yolo_part_class_ids"] && node["yolo_part_class_ids"].IsSequence())
    {
        dst.yolo_part_class_ids.clear();
        for (const auto &item : node["yolo_part_class_ids"])
            dst.yolo_part_class_ids.push_back(item.as<int>());
    }
    if (!(dst.yolo_min_conf > 0.0) || !std::isfinite(dst.yolo_min_conf))
        dst.yolo_min_conf = 0.25;
    read_value(node, "use_fixed_origin_z", dst.use_fixed_origin_z);
    read_value(node, "fixed_origin_z_m", dst.fixed_origin_z_m);
    read_value(node, "fixed_origin_ref_waist_z_m", dst.fixed_origin_ref_waist_z_m);
    read_value(node, "photo_after_arrival_sec", dst.photo_after_arrival_sec);
    read_value(node, "grasp_photo_settle_sec", dst.grasp_photo_settle_sec);
    if (dst.photo_after_arrival_sec < 0.0)
        dst.photo_after_arrival_sec = 0.0;
    if (dst.grasp_photo_settle_sec < 0.0)
        dst.grasp_photo_settle_sec = 0.0;
    auto clamp_vel = [](double &v) {
        if (!(v > 0.0) || !std::isfinite(v))
            v = 0.25;
        if (v < 0.02)
            v = 0.02;
        if (v > 0.50)
            v = 0.50;
    };
    clamp_vel(dst.place_approach_vel_m_s);
    clamp_vel(dst.place_retract_vel_m_s);
    clamp_vel(dst.grasp_approach_vel_m_s);
    auto clamp_fast = [](double &v) {
        if (!(v > 0.0) || !std::isfinite(v))
            v = 0.25;
        if (v < 0.02)
            v = 0.02;
        if (v > 0.80)
            v = 0.80;
    };
    clamp_fast(dst.grasp_retract_vel_m_s);
    clamp_fast(dst.grasp_descend_vel_m_s);
}

void print_conveyor_station(const ConveyorStationConfig &c, const char *name)
{
    std::cout << std::fixed << std::setprecision(4)
              << "[cfg] " << name << " station x=" << c.waist_x
              << " z=" << c.waist_z
              << "m head yaw=" << c.head_yaw_deg
              << " pitch=" << c.head_pitch_deg
              << " roll=" << c.head_roll_deg << " deg\n"
              << "[cfg] " << name << " tcp right=" << c.tcp.right << "\n"
              << "[cfg] " << name << " tcp left=" << c.tcp.left << "\n"
              << "[cfg] " << name << " grasp_tcp right=" << c.grasp_tcp.right << "\n"
              << "[cfg] " << name << " grasp_tcp left=" << c.grasp_tcp.left << "\n"
              << "[cfg] " << name << " place_tcp right=" << c.place_tcp.right << "\n"
              << "[cfg] " << name << " place_tcp left=" << c.place_tcp.left << "\n"
              << "[cfg] " << name << " offset right=(" << c.offset_right.x
              << "," << c.offset_right.y << "," << c.offset_right.z
              << ") left=(" << c.offset_left.x << ","
              << c.offset_left.y << "," << c.offset_left.z
              << ") prefer=" << c.prefer_belt << "\n"
              << "[cfg] " << name << " grasp_rpy_deg 右=(" << c.grasp_rpy_right.rx
              << "," << c.grasp_rpy_right.ry << "," << c.grasp_rpy_right.rz
              << ") 左=(" << c.grasp_rpy_left.rx << ","
              << c.grasp_rpy_left.ry << "," << c.grasp_rpy_left.rz
              << ") offset_识别系 左=(" << c.grasp_offset_left.x << ","
              << c.grasp_offset_left.y << "," << c.grasp_offset_left.z
              << ") 右=(" << c.grasp_offset_right.x << ","
              << c.grasp_offset_right.y << "," << c.grasp_offset_right.z
              << ") hover=" << c.grasp_hover_above_m
              << "m place_vel approach=" << c.place_approach_vel_m_s
              << " retract=" << c.place_retract_vel_m_s
              << " grasp_vel approach=" << c.grasp_approach_vel_m_s
              << " retract=" << c.grasp_retract_vel_m_s
              << "m/s yaw_left=" << c.grasp_waist_yaw_deg
              << "deg ready_grip=" << c.grasp_ready_close_ratio
              << " belt_detect=" << (c.yolo_roi_enable ? "on" : "off")
              << " min_conf=" << c.yolo_min_conf
              << " fixed_z=" << (c.use_fixed_origin_z ? "on" : "off")
              << " 标定 " << c.fixed_origin_z_m << "m@腰" << c.fixed_origin_ref_waist_z_m
              << "m 当前 " << c.fixed_plane_z() << "m"
              << " 到站放置等=" << c.photo_after_arrival_sec
              << "s 抓取拍照等=" << c.grasp_photo_settle_sec << "s\n";
}

} // namespace

MoveBoxConfig default_move_box_config()
{
    MoveBoxConfig cfg;
    cfg.standby.right << 0.45, -0.30, -0.25, 0.0, 45.0 * kDegToRad, 40.0 * kDegToRad;
    cfg.standby.left << 0.45, 0.30, -0.25, 0.0, 45.0 * kDegToRad, -40.0 * kDegToRad;
    cfg.home_tcp.right.setZero();
    cfg.home_tcp.left.setZero();
    cfg.waist.layer3_home << 0.0, 0.0, 0.55, 0.0, 0.0, 0.0;
    for (int g = 0; g < 3; ++g)
    {
        cfg.head_grasp.left_row_rpy_deg[g] = {0.0, 60.0, -45.0};
        cfg.head_grasp.right_row_rpy_deg[g] = {0.0, 60.0, 45.0};
    }
    cfg.head_grasp.left_row6_rpy_deg = {0.0, 30.0, -20.0};
    cfg.head_grasp.right_row6_rpy_deg = {0.0, 30.0, 20.0};
    for (int g = 0; g < 3; ++g)
    {
        cfg.tray2_place.left_row_rpy_deg[g] = cfg.head_grasp.left_row_rpy_deg[g];
        cfg.tray2_place.right_row_rpy_deg[g] = cfg.head_grasp.right_row_rpy_deg[g];
    }
    cfg.tray2_place.left_row6_rpy_deg = cfg.head_grasp.left_row6_rpy_deg;
    cfg.tray2_place.right_row6_rpy_deg = cfg.head_grasp.right_row6_rpy_deg;
    cfg.conveyor.tcp.right << 0.45, -0.30, -0.25, 0.0, 45.0 * kDegToRad, 40.0 * kDegToRad;
    cfg.conveyor.tcp.left << 0.45, 0.30, -0.25, 0.0, 45.0 * kDegToRad, -40.0 * kDegToRad;
    cfg.conveyor.place_tcp = cfg.conveyor.tcp;
    cfg.conveyor.grasp_rpy_left = {0.0, 45.0, -30.0};
    cfg.conveyor.grasp_rpy_right = {0.0, 45.0, 30.0};
    cfg.conveyor.grasp_offset_left = {0.050, 0.120, 0.0};
    cfg.conveyor.grasp_offset_right = {-0.030, 0.120, 0.0};
    cfg.conveyor.grasp_tcp = cfg.conveyor.tcp;
    cfg.conveyor.offset_right = {0.0, -0.015, 0.0};
    cfg.conveyor.offset_left = {-0.070, -0.015, 0.0};
    cfg.conveyor.grasp_hover_above_m = 0.06;
    cfg.conveyor.place_hover_above_m = 0.06;
    cfg.conveyor.place_approach_vel_m_s = 0.25;
    cfg.conveyor.place_retract_vel_m_s = 0.25;
    cfg.conveyor.grasp_approach_vel_m_s = 0.25;
    cfg.conveyor.grasp_retract_vel_m_s = 0.25;
    cfg.conveyor.grasp_waist_yaw_deg = 0.0;
    cfg.conveyor.grasp_ready_close_ratio = 0.30;
    cfg.conveyor2 = cfg.conveyor;
    cfg.conveyor2.prefer_belt = "belt1";
    cfg.conveyor2.height_profile = "conveyor2";
    return cfg;
}

std::string default_move_box_config_path()
{
    return t170::paths::config_file("effective_params.yaml").string();
}

namespace {
bool parse_move_box_config(const std::string &path, MoveBoxConfig &cfg, std::string &err)
{
    cfg = default_move_box_config();
    err.clear();
    try
    {
        const YAML::Node root = YAML::LoadFile(path);
        {
            const auto node=root["retract_motion"];
            auto &c=cfg.retract_motion;
            auto joints=[&](const char *key,Eigen::Matrix<double,1,7> &out) {
                if(!node || !node[key]) return;
                const auto values=node[key];
                if(!values.IsSequence() || values.size()!=7)
                    throw std::runtime_error(std::string("retract_motion.")+key+" 必须有7个电机角");
                for(int j=0;j<7;++j) {
                    const double value=values[j].as<double>();
                    if(!std::isfinite(value)) throw std::runtime_error("nonfinite retract joint");
                    out(j)=value*kDegToRad;
                }
            };
            joints("ready_right_deg",c.ready_right); joints("ready_left_deg",c.ready_left);
            if(!node || !node["ready_right_deg"] || !node["ready_left_deg"])
                throw std::runtime_error("Deployment requires both taught ready targets");
            const std::string coordinates=node["joint_coordinates"]?node["joint_coordinates"].as<std::string>():"legacy_device";
            if(coordinates=="legacy_device") {
                const auto binding=YAML::LoadFile((std::filesystem::path(path).parent_path()/"arm_binding.yaml").string());
                for(const std::string side:{"left","right"}) {
                    auto &q=side=="left"?c.ready_left:c.ready_right;
                    for(int j=0;j<7;++j) q(j)=(q(j)-binding[side]["model_to_device_offset_rad"][j].as<double>())/binding[side]["model_to_device_direction"][j].as<double>();
                }
            } else if(coordinates!="sdk_mdh_model") throw std::runtime_error("Unknown ready joint coordinates");
            read_value(node,"max_joint_velocity_rad_s",c.max_joint_velocity_rad_s);
            read_value(node,"max_joint_acceleration_rad_s2",c.max_joint_acceleration_rad_s2);
            read_value(node,"max_joint_jerk_rad_s3",c.max_joint_jerk_rad_s3);
            read_value(node,"home_time_scale",c.home_time_scale);
            if(!std::isfinite(c.home_time_scale) || c.home_time_scale<1.0 || c.home_time_scale>5.0)
                throw std::runtime_error("home_time_scale 必须在 [1,5]");
            read_value(node,"arrival_joint_tolerance_rad",c.arrival_joint_tolerance_rad);
            read_value(node,"settle_timeout_s",c.settle_timeout_s);
            read_value(node,"feedback_timeout_s",c.feedback_timeout_s);
            read_value(node,"stable_samples",c.stable_samples);
            for(double value:{c.max_joint_velocity_rad_s,c.max_joint_acceleration_rad_s2,
                              c.max_joint_jerk_rad_s3,c.arrival_joint_tolerance_rad,
                              c.settle_timeout_s,c.feedback_timeout_s})
                if(!std::isfinite(value) || value<=0)
                    throw std::runtime_error("retract_motion 参数必须是有限正数");
            if(c.stable_samples<1 || c.stable_samples>50)
                throw std::runtime_error("retract_motion.stable_samples 必须在1..50内");
        }
        if (!read_pose(root["standby"]["right"], cfg.standby.right) ||
            !read_pose(root["standby"]["left"], cfg.standby.left))
            throw std::runtime_error("standby.left/right 必须各有 6 个数");
        if (root["home_tcp"])
        {
            if (!read_pose(root["home_tcp"]["right"], cfg.home_tcp.right) ||
                !read_pose(root["home_tcp"]["left"], cfg.home_tcp.left))
                throw std::runtime_error("home_tcp.left/right 必须各有 6 个数");
        }

        const YAML::Node tray = root["tray"];
        read_value(tray, "z_ref_m", cfg.tray.z_ref_m);
        read_value(tray, "z_ref_waist_z_m", cfg.tray.z_ref_waist_z_m);
        read_value(tray, "part_above_tray_m", cfg.tray.part_above_tray_m);
        read_value(tray, "z_refine_max_m", cfg.tray.z_refine_max_m);
        read_value(tray, "fuse_frames", cfg.tray.fuse_frames);

        const YAML::Node head = root["head"];
        read_value(head, "yaw_deg", cfg.head.yaw_deg);
        read_value(head, "pitch_deg", cfg.head.pitch_deg);
        read_value(head, "far_pitch_deg", cfg.head.far_pitch_deg);
        read_value(head, "roll_deg", cfg.head.roll_deg);
        read_value(head, "speed_deg_s", cfg.head.speed_deg_s);
        if (cfg.head.speed_deg_s <= 1e-6)
            throw std::runtime_error("head.speed_deg_s 必须为正");

        const YAML::Node hg = root["head_grasp"];
        read_value(hg, "hover_above_m", cfg.head_grasp.hover_above_m);
        read_value(hg, "goal_z_base", cfg.head_grasp.goal_z_base);
        read_value(hg, "goal_x_offset", cfg.head_grasp.goal_x_offset);
        read_value(hg, "goal_y_offset", cfg.head_grasp.goal_y_offset);
        read_value(hg, "goal_z_extra", cfg.head_grasp.goal_z_extra);
        read_value(hg, "right_rx_deg", cfg.head_grasp.right_rx_deg);
        read_value(hg, "right_ry_deg", cfg.head_grasp.right_ry_deg);
        read_value(hg, "right_rz_deg", cfg.head_grasp.right_rz_deg);
        read_value(hg, "left_rx_deg", cfg.head_grasp.left_rx_deg);
        read_value(hg, "left_ry_deg", cfg.head_grasp.left_ry_deg);
        read_value(hg, "left_rz_deg", cfg.head_grasp.left_rz_deg);
        read_value(hg, "approach_nostop", cfg.head_grasp.approach_nostop);
        for (int g = 0; g < 3; ++g)
        {
            cfg.head_grasp.left_row_rpy_deg[g] = {
                cfg.head_grasp.left_rx_deg,
                cfg.head_grasp.left_ry_deg,
                cfg.head_grasp.left_rz_deg};
            cfg.head_grasp.right_row_rpy_deg[g] = {
                cfg.head_grasp.right_rx_deg,
                cfg.head_grasp.right_ry_deg,
                cfg.head_grasp.right_rz_deg};
        }
        auto read_row_rpy_list = [](const YAML::Node &node, GraspRpyDeg out[3]) {
            if (!node || !node.IsSequence())
                return;
            const int n = std::min(3, static_cast<int>(node.size()));
            for (int g = 0; g < n; ++g)
            {
                const YAML::Node item = node[static_cast<size_t>(g)];
                if (!item || !item.IsSequence() || item.size() != 3)
                    continue;
                out[g].rx = item[0].as<double>();
                out[g].ry = item[1].as<double>();
                out[g].rz = item[2].as<double>();
            }
        };
        read_row_rpy_list(hg["row_grasp_rpy_deg"]["left"], cfg.head_grasp.left_row_rpy_deg);
        if (hg["row_grasp_rpy_deg"]["right"] && hg["row_grasp_rpy_deg"]["right"].IsSequence())
        {
            read_row_rpy_list(hg["row_grasp_rpy_deg"]["right"], cfg.head_grasp.right_row_rpy_deg);
        }
        else
        {
            for (int g = 0; g < 3; ++g)
            {
                cfg.head_grasp.right_row_rpy_deg[g] = cfg.head_grasp.left_row_rpy_deg[g];
                cfg.head_grasp.right_row_rpy_deg[g].rz = -cfg.head_grasp.left_row_rpy_deg[g].rz;
            }
            std::cout << "[cfg] 未读到 row_grasp_rpy_deg.right，用左手 rz 取反\n";
        }
        cfg.head_grasp.left_row6_rpy_deg = cfg.head_grasp.left_row_rpy_deg[0];
        cfg.head_grasp.right_row6_rpy_deg = cfg.head_grasp.right_row_rpy_deg[0];
        auto read_one_rpy = [](const YAML::Node &node, GraspRpyDeg &out) -> bool {
            YAML::Node seq = node;
            if (node && node.IsMap() && node["left"] && node["left"].IsSequence())
                seq = node["left"];
            if (!seq || !seq.IsSequence() || seq.size() < 3)
                return false;
            out.rx = seq[0].as<double>();
            out.ry = seq[1].as<double>();
            out.rz = seq[2].as<double>();
            return true;
        };
        if (!read_one_rpy(hg["row1_rpy_deg"]["left"], cfg.head_grasp.left_row6_rpy_deg) &&
            !read_one_rpy(hg["row1_rpy_deg"], cfg.head_grasp.left_row6_rpy_deg) &&
            !read_one_rpy(hg["row6_rpy_deg"]["left"], cfg.head_grasp.left_row6_rpy_deg) &&
            !read_one_rpy(hg["row6_rpy_deg"], cfg.head_grasp.left_row6_rpy_deg))
        {
            std::cerr << "[cfg] 未读到 row1_rpy_deg.left，最远行暂用 ready1 "
                      << cfg.head_grasp.left_row6_rpy_deg.rx << ","
                      << cfg.head_grasp.left_row6_rpy_deg.ry << ","
                      << cfg.head_grasp.left_row6_rpy_deg.rz << "\n";
        }
        else
        {
            std::cout << std::fixed << std::setprecision(1)
                      << "[cfg] 已加载 最远行 row1_rpy_deg.left=("
                      << cfg.head_grasp.left_row6_rpy_deg.rx << ","
                      << cfg.head_grasp.left_row6_rpy_deg.ry << ","
                      << cfg.head_grasp.left_row6_rpy_deg.rz << ")\n";
        }
        if (read_one_rpy(hg["row1_rpy_deg"]["right"], cfg.head_grasp.right_row6_rpy_deg) ||
            read_one_rpy(hg["row6_rpy_deg"]["right"], cfg.head_grasp.right_row6_rpy_deg))
        {
            std::cout << std::fixed << std::setprecision(1)
                      << "[cfg] 已加载 最远行 row1_rpy_deg.right=("
                      << cfg.head_grasp.right_row6_rpy_deg.rx << ","
                      << cfg.head_grasp.right_row6_rpy_deg.ry << ","
                      << cfg.head_grasp.right_row6_rpy_deg.rz << ")\n";
        }
        else
        {
            cfg.head_grasp.right_row6_rpy_deg = cfg.head_grasp.left_row6_rpy_deg;
            cfg.head_grasp.right_row6_rpy_deg.rz = -cfg.head_grasp.left_row6_rpy_deg.rz;
            std::cout << std::fixed << std::setprecision(1)
                      << "[cfg] 未读到 row1_rpy_deg.right，用左手 rz 取反 ("
                      << cfg.head_grasp.right_row6_rpy_deg.rx << ","
                      << cfg.head_grasp.right_row6_rpy_deg.ry << ","
                      << cfg.head_grasp.right_row6_rpy_deg.rz << ")\n";
        }
        for (int g = 0; g < 3; ++g)
        {
            cfg.tray2_place.left_row_rpy_deg[g] = cfg.head_grasp.left_row_rpy_deg[g];
            cfg.tray2_place.right_row_rpy_deg[g] = cfg.head_grasp.right_row_rpy_deg[g];
        }
        cfg.tray2_place.left_row6_rpy_deg = cfg.head_grasp.left_row6_rpy_deg;
        cfg.tray2_place.right_row6_rpy_deg = cfg.head_grasp.right_row6_rpy_deg;
        const YAML::Node t2 = root["tray2_place"];
        if (t2)
        {
            read_value(t2,"retract_lift_m",cfg.tray2_place.retract_lift_m);
            read_value(t2,"retract_lift_vel_m_s",cfg.tray2_place.retract_lift_vel_m_s);
            read_value(t2,"retract_return_vel_m_s",cfg.tray2_place.retract_return_vel_m_s);
            read_value(t2,"pre_open_settle_sec",cfg.tray2_place.pre_open_settle_sec);
            read_value(t2,"open_tolerance_rad",cfg.tray2_place.open_tolerance_rad);
            read_value(t2,"open_timeout_ms",cfg.tray2_place.open_timeout_ms);
            read_value(t2,"release_q_rad",cfg.tray2_place.release_q_rad);
            const auto &p=cfg.tray2_place;
            if(!std::isfinite(p.retract_lift_m) || p.retract_lift_m<=0 ||
               !std::isfinite(p.retract_lift_vel_m_s) || p.retract_lift_vel_m_s<=0 ||
               !std::isfinite(p.retract_return_vel_m_s) || p.retract_return_vel_m_s<=0 ||
               !std::isfinite(p.pre_open_settle_sec) || p.pre_open_settle_sec<0 ||
               !std::isfinite(p.open_tolerance_rad) || p.open_tolerance_rad<=0 || p.open_timeout_ms<1 ||
               !std::isfinite(p.release_q_rad) || p.release_q_rad<0 || p.release_q_rad>6.0)
                throw std::runtime_error("invalid tray2_place retract/open parameters");
            const auto legacy_rows=t2["row_place_rpy_deg"]?t2["row_place_rpy_deg"]:YAML::Node(YAML::NodeType::Map);
            const auto legacy_first=t2["row1_rpy_deg"]?t2["row1_rpy_deg"]:YAML::Node(YAML::NodeType::Map);
            read_row_rpy_list(legacy_rows["left"], cfg.tray2_place.left_row_rpy_deg);
            if (legacy_rows["right"] && legacy_rows["right"].IsSequence())
                read_row_rpy_list(legacy_rows["right"], cfg.tray2_place.right_row_rpy_deg);
            else
            {
                for (int g = 0; g < 3; ++g)
                {
                    cfg.tray2_place.right_row_rpy_deg[g] = cfg.tray2_place.left_row_rpy_deg[g];
                    cfg.tray2_place.right_row_rpy_deg[g].rz = -cfg.tray2_place.left_row_rpy_deg[g].rz;
                }
            }
            if (read_one_rpy(legacy_first["left"], cfg.tray2_place.left_row6_rpy_deg) ||
                read_one_rpy(legacy_first, cfg.tray2_place.left_row6_rpy_deg))
            {
                std::cout << std::fixed << std::setprecision(1)
                          << "[cfg] 已加载 tray2 最远行 row1_rpy_deg.left=("
                          << cfg.tray2_place.left_row6_rpy_deg.rx << ","
                          << cfg.tray2_place.left_row6_rpy_deg.ry << ","
                          << cfg.tray2_place.left_row6_rpy_deg.rz << ")\n";
            }
            if (read_one_rpy(legacy_first["right"], cfg.tray2_place.right_row6_rpy_deg))
            {
                std::cout << std::fixed << std::setprecision(1)
                          << "[cfg] 已加载 tray2 最远行 row1_rpy_deg.right=("
                          << cfg.tray2_place.right_row6_rpy_deg.rx << ","
                          << cfg.tray2_place.right_row6_rpy_deg.ry << ","
                          << cfg.tray2_place.right_row6_rpy_deg.rz << ")\n";
            }
            else
            {
                cfg.tray2_place.right_row6_rpy_deg = cfg.tray2_place.left_row6_rpy_deg;
                cfg.tray2_place.right_row6_rpy_deg.rz = -cfg.tray2_place.left_row6_rpy_deg.rz;
            }
            // Ordinary rows share one orientation. The farthest row keeps row1_rpy_deg when present.
            auto left=cfg.tray2_place.left_row_rpy_deg[1],right=cfg.tray2_place.right_row_rpy_deg[1];
            if(t2["rpy_deg"]) {
                if(!read_one_rpy(t2["rpy_deg"]["left"],left) || !read_one_rpy(t2["rpy_deg"]["right"],right))
                    throw std::runtime_error("tray2_place.rpy_deg requires left/right three-angle lists");
            }
            for(const auto &r:{left,right}) if(!std::isfinite(r.rx) || !std::isfinite(r.ry) || !std::isfinite(r.rz))
                throw std::runtime_error("tray2_place unified RPY must be finite");
            for(int group=0;group<3;++group) {
                cfg.tray2_place.left_row_rpy_deg[group]=left;cfg.tray2_place.right_row_rpy_deg[group]=right;
            }
            const bool keep_far=t2["row1_rpy_deg"] && (t2["row1_rpy_deg"]["left"] || t2["row1_rpy_deg"].IsSequence());
            if(!keep_far) {
                cfg.tray2_place.left_row6_rpy_deg=left;cfg.tray2_place.right_row6_rpy_deg=right;
            }
            // ready1 is shared by robot-facing rows 3 and 6. Override only
            // that group after normalizing ordinary rows; row1 stays separate.
            if (t2["near_rpy_deg"]) {
                GraspRpyDeg near_left, near_right;
                if (!t2["near_rpy_deg"].IsMap() ||
                    !t2["near_rpy_deg"]["left"].IsSequence() || t2["near_rpy_deg"]["left"].size()!=3 ||
                    !t2["near_rpy_deg"]["right"].IsSequence() || t2["near_rpy_deg"]["right"].size()!=3 ||
                    !read_one_rpy(t2["near_rpy_deg"]["left"], near_left) ||
                    !read_one_rpy(t2["near_rpy_deg"]["right"], near_right))
                    throw std::runtime_error("tray2_place.near_rpy_deg requires left/right three-angle lists");
                for (const auto &r : {near_left, near_right})
                    if (!std::isfinite(r.rx) || !std::isfinite(r.ry) || !std::isfinite(r.rz))
                        throw std::runtime_error("tray2_place.near_rpy_deg must be finite");
                cfg.tray2_place.left_row_rpy_deg[0] = near_left;
                cfg.tray2_place.right_row_rpy_deg[0] = near_right;
            }
            if (t2["offset"])
            {
                const YAML::Node off = t2["offset"];
                read_value(off["left"], "x", cfg.tray2_place.goal_x_offset);
                read_value(off["left"], "y", cfg.tray2_place.goal_y_offset);
                read_value(off["left"], "z", cfg.tray2_place.grasp_z_offset_m);
                read_value(off["right"], "x", cfg.tray2_place.right_goal_x_offset);
                read_value(off["right"], "y", cfg.tray2_place.right_goal_y_offset);
                read_value(off["right"], "z", cfg.tray2_place.right_grasp_z_offset_m);
            }
            read_value(t2, "far_row_forward_m", cfg.tray2_place.far_row_forward_m);

        }
        read_value(hg, "adaptive_pitch_down_deg", cfg.head_grasp.adaptive_pitch_down_deg);
        read_value(hg, "adaptive_yaw_max_deg", cfg.head_grasp.adaptive_yaw_max_deg);
        read_value(hg, "adaptive_min_horiz_m", cfg.head_grasp.adaptive_min_horiz_m);
        read_value(hg, "adaptive_approach_xyz_tol_m", cfg.head_grasp.adaptive_approach_xyz_tol_m);
        read_value(hg, "adaptive_approach_rpy_tol_deg", cfg.head_grasp.adaptive_approach_rpy_tol_deg);
        read_value(hg, "head_approach_z_descend", cfg.head_grasp.head_approach_z_descend);
        read_value(hg, "grasp_z_offset_m", cfg.head_grasp.grasp_z_offset_m);
        cfg.head_grasp.right_goal_x_offset = cfg.head_grasp.goal_x_offset;
        cfg.head_grasp.right_goal_y_offset = -cfg.head_grasp.goal_y_offset;
        cfg.head_grasp.right_grasp_z_offset_m = cfg.head_grasp.grasp_z_offset_m;
        read_value(hg, "right_goal_x_offset", cfg.head_grasp.right_goal_x_offset);
        read_value(hg, "right_goal_y_offset", cfg.head_grasp.right_goal_y_offset);
        read_value(hg, "right_grasp_z_offset_m", cfg.head_grasp.right_grasp_z_offset_m);

        read_value(hg, "lift_after_grasp_z", cfg.head_grasp.lift_after_grasp_z);
        read_value(hg, "bezier_endpoint_xyz_tol_m", cfg.head_grasp.bezier_endpoint_xyz_tol_m);
        read_value(hg, "bezier_endpoint_rpy_tol_deg", cfg.head_grasp.bezier_endpoint_rpy_tol_deg);
        read_value(hg, "approach_vel_m_s", cfg.head_grasp.approach_vel_m_s);
        read_value(hg, "descend_vel_m_s", cfg.head_grasp.descend_vel_m_s);
        read_value(hg, "lift_vel_m_s", cfg.head_grasp.lift_vel_m_s);
        read_value(hg, "return_vel_m_s", cfg.head_grasp.return_vel_m_s);
        read_value(hg, "retract_lift_vel_m_s", cfg.head_grasp.retract_lift_vel_m_s);
        read_value(hg, "rise_waist_with_lift", cfg.head_grasp.rise_waist_with_lift);
        read_value(hg, "waist_lift_start_clearance_m", cfg.head_grasp.waist_lift_start_clearance_m);
        read_value(hg, "retract_arrival_tolerance_m", cfg.head_grasp.retract_arrival_tolerance_m);
        read_value(hg, "retract_arrival_timeout_s", cfg.head_grasp.retract_arrival_timeout_s);
        read_value(hg, "retract_connector_speed_rad_s", cfg.head_grasp.retract_connector_speed_rad_s);
        read_value(hg, "retract_connector_accel_rad_s2", cfg.head_grasp.retract_connector_accel_rad_s2);
        read_value(hg, "retract_connector_jerk_rad_s3", cfg.head_grasp.retract_connector_jerk_rad_s3);
        read_value(hg, "retract_connector_max_s", cfg.head_grasp.retract_connector_max_s);
        // Reject bad configuration at startup; never silently turn zero into a fast move.
        auto require_positive = [](double v, const char *key) {
            if (!std::isfinite(v) || v <= 0.0)
                throw std::runtime_error(std::string("head_grasp.")+key+" 必须为有限正数");
        };
        require_positive(cfg.head_grasp.retract_lift_vel_m_s, "retract_lift_vel_m_s");
        require_positive(cfg.head_grasp.waist_lift_start_clearance_m, "waist_lift_start_clearance_m");
        require_positive(cfg.head_grasp.retract_arrival_tolerance_m, "retract_arrival_tolerance_m");
        require_positive(cfg.head_grasp.retract_arrival_timeout_s, "retract_arrival_timeout_s");
        require_positive(cfg.head_grasp.retract_connector_speed_rad_s, "retract_connector_speed_rad_s");
        require_positive(cfg.head_grasp.retract_connector_accel_rad_s2, "retract_connector_accel_rad_s2");
        require_positive(cfg.head_grasp.retract_connector_jerk_rad_s3, "retract_connector_jerk_rad_s3");
        if (!std::isfinite(cfg.head_grasp.retract_connector_max_s) ||
            cfg.head_grasp.retract_connector_max_s<.02 || cfg.head_grasp.retract_connector_max_s>1.0)
            throw std::runtime_error("head_grasp.retract_connector_max_s 必须在 0.02 到 1.0 秒之间");
        read_value(hg, "pre_grasp_settle_sec", cfg.head_grasp.pre_grasp_settle_sec);
        const YAML::Node valid = root["grasp_valid"];
        read_value(valid, "z_min", cfg.grasp_valid.z_min);
        read_value(valid, "z_max", cfg.grasp_valid.z_max);
        read_value(valid, "x_min", cfg.grasp_valid.x_min);
        read_value(valid, "x_max", cfg.grasp_valid.x_max);
        read_value(valid, "right_y_min", cfg.grasp_valid.right_y_min);
        read_value(valid, "right_y_max", cfg.grasp_valid.right_y_max);
        read_value(valid, "left_y_min", cfg.grasp_valid.left_y_min);
        read_value(valid, "left_y_max", cfg.grasp_valid.left_y_max);

        const YAML::Node zone = root["grasp_zone"];
        read_value(zone, "y_max_abs", cfg.grasp_zone.y_max_abs);
        read_value(zone, "x_min", cfg.grasp_zone.x_min);
        read_value(zone, "x_max", cfg.grasp_zone.x_max);
        read_value(zone, "edge_margin_frac", cfg.grasp_zone.edge_margin_frac);
        read_value(zone, "cam_xy_over_z_max", cfg.grasp_zone.cam_xy_over_z_max);
        read_value(zone, "front_row_tolerance_m", cfg.grasp_zone.front_row_tolerance_m);
        read_value(zone, "column_split_y", cfg.grasp_zone.column_split_y);
        read_value(zone, "hole_pitch_m", cfg.grasp_zone.hole_pitch_m);
        read_value(zone, "column_count", cfg.grasp_zone.column_count);
        read_value(zone, "min_simultaneous_col_delta", cfg.grasp_zone.min_simultaneous_col_delta);
        read_value(zone, "far_row_max", cfg.grasp_zone.far_row_max);

        const YAML::Node waist = root["waist"];
        if (!read_pose(waist["layer3_home"], cfg.waist.layer3_home))
            throw std::runtime_error("waist.layer3_home 必须有 6 个数");
        read_value(waist, "stagger_step_x", cfg.waist.stagger_step_x);
        read_value(waist, "stagger_max_steps", cfg.waist.stagger_max_steps);
        read_value(waist, "move_settle_sec", cfg.waist.move_settle_sec);
        read_value(waist, "x_min", cfg.waist.x_min);
        read_value(waist, "x_max", cfg.waist.x_max);
        read_value(waist, "z_min", cfg.waist.z_min);
        read_value(waist, "z_max", cfg.waist.z_max);
        read_value(waist, "grasp_object_z_min", cfg.waist.grasp_object_z_min);
        read_value(waist, "grasp_lower_z", cfg.waist.grasp_lower_z);
        read_value(waist, "ready_z_m", cfg.waist.ready_z_m);
        read_value(waist, "ready_forward_m", cfg.waist.ready_forward_m);
        read_value(waist, "far_row_forward_m", cfg.waist.far_row_forward_m);
        read_value(waist, "reach_step_m", cfg.waist.reach_step_m);
        read_value(waist, "reach_near_extra_m", cfg.waist.reach_near_extra_m);
        read_value(waist, "reach_far_extra_m", cfg.waist.reach_far_extra_m);
        if(!std::isfinite(cfg.waist.reach_step_m) || cfg.waist.reach_step_m<=0 ||
           !std::isfinite(cfg.waist.reach_near_extra_m) || cfg.waist.reach_near_extra_m<0 || cfg.waist.reach_near_extra_m>.05 ||
           !std::isfinite(cfg.waist.reach_far_extra_m) || cfg.waist.reach_far_extra_m<0 || cfg.waist.reach_far_extra_m>.02)
            throw std::runtime_error("腰部规划补偿：步长须为正，近排上限≤0.05m，远排上限≤0.02m");

        load_conveyor_station(root["conveyor"], cfg.conveyor, "conveyor");
        cfg.conveyor2 = cfg.conveyor;
        load_conveyor_station(root["conveyor2"], cfg.conveyor2, "conveyor2");

        const YAML::Node chassis = root["chassis"];
        read_value(chassis, "host", cfg.chassis.host);
        read_value(chassis, "robot_type", cfg.chassis.robot_type);
        read_value(chassis, "sequence_number", cfg.chassis.sequence_number);
        read_value(chassis, "tray_station", cfg.chassis.tray_station);
        read_value(chassis, "dispatch_wait_station", cfg.chassis.dispatch_wait_station);
        read_value(chassis, "charge_station", cfg.chassis.charge_station);
        read_value(chassis, "charge_wait_station", cfg.chassis.charge_wait_station);
        read_value(chassis, "charge_done_percent", cfg.chassis.charge_done_percent);
        if (cfg.chassis.charge_done_percent < 1.0)
            cfg.chassis.charge_done_percent = 1.0;
        if (cfg.chassis.charge_done_percent > 100.0)
            cfg.chassis.charge_done_percent = 100.0;
        read_value(chassis, "tray2_station", cfg.chassis.tray2_station);
        read_value(chassis, "belt_station", cfg.chassis.belt_station);
        read_value(chassis, "out_station", cfg.chassis.out_station);
        read_value(chassis, "nav_timeout_ms", cfg.chassis.nav_timeout_ms);
        if (cfg.chassis.nav_timeout_ms < 1000)
            cfg.chassis.nav_timeout_ms = 1000;

        read_value(root["stagger"], "head_x_threshold", cfg.stagger.head_x_threshold);
        read_value(root["gripper_check"], "enable", cfg.gripper_check.enable);
        read_value(root["gripper_check"], "empty_q_rad", cfg.gripper_check.empty_q_rad);
        read_value(root["gripper_check"], "hold_q_max_rad", cfg.gripper_check.hold_q_max_rad);
        read_value(root["gripper_check"], "max_empty_retry", cfg.gripper_check.max_empty_retry);
        if (cfg.gripper_check.max_empty_retry < 0)
            cfg.gripper_check.max_empty_retry = 0;
        if (cfg.gripper_check.hold_q_max_rad < cfg.gripper_check.empty_q_rad)
            cfg.gripper_check.hold_q_max_rad = cfg.gripper_check.empty_q_rad;
        read_value(root["cameras"], "width", cfg.cameras.width);
        read_value(root["cameras"], "height", cfg.cameras.height);
        read_value(root["cameras"], "head_fps", cfg.cameras.head_fps);
        read_value(root["cameras"], "hand_fps", cfg.cameras.hand_fps);
        read_value(root["cameras"], "hand_live_preview", cfg.cameras.hand_live_preview);
        read_value(root["cameras"], "hand_descent_correct", cfg.cameras.hand_descent_correct);
        read_value(root["cameras"], "left_gripper_u", cfg.cameras.left_gripper_u);
        read_value(root["cameras"], "left_gripper_v", cfg.cameras.left_gripper_v);
        read_value(root["cameras"], "right_gripper_u", cfg.cameras.right_gripper_u);
        read_value(root["cameras"], "right_gripper_v", cfg.cameras.right_gripper_v);
        cfg.visual_servo.profiles[0].reference_px << cfg.cameras.left_gripper_u, cfg.cameras.left_gripper_v;
        cfg.visual_servo.profiles[1].reference_px << cfg.cameras.right_gripper_u, cfg.cameras.right_gripper_v;
        cfg.visual_servo.profiles[2].reference_px = cfg.visual_servo.profiles[0].reference_px;
        cfg.visual_servo.profiles[3].reference_px = cfg.visual_servo.profiles[1].reference_px;
        wrist_servo::load_config(root["visual_servo"], cfg.visual_servo);
        if (!std::isfinite(cfg.head_grasp.descend_vel_m_s) || cfg.head_grasp.descend_vel_m_s <= 0)
            throw std::runtime_error("head_grasp.descend_vel_m_s 必须为有限正数，禁止静默提速");

        int algorithm = cfg.vision_detect.head_grasp;
        read_value(root["vision_detect"], "head_grasp", algorithm);
        cfg.vision_detect.head_grasp = clamp_algorithm_id(algorithm);
        algorithm = cfg.vision_detect.right_hand_grasp;
        read_value(root["vision_detect"], "right_hand_grasp", algorithm);
        cfg.vision_detect.right_hand_grasp = clamp_algorithm_id(algorithm);
        algorithm = cfg.vision_detect.left_hand_grasp;
        read_value(root["vision_detect"], "left_hand_grasp", algorithm);
        cfg.vision_detect.left_hand_grasp = clamp_algorithm_id(algorithm);

        if (cfg.grasp_valid.x_min >= cfg.grasp_valid.x_max ||
            cfg.grasp_valid.z_min >= cfg.grasp_valid.z_max ||
            cfg.grasp_valid.right_y_min >= cfg.grasp_valid.right_y_max ||
            cfg.grasp_valid.left_y_min >= cfg.grasp_valid.left_y_max)
            throw std::runtime_error("grasp_valid 的 min 必须小于 max");
        if (cfg.waist.x_min >= cfg.waist.x_max || cfg.waist.z_min >= cfg.waist.z_max)
            throw std::runtime_error("waist 的 min 必须小于 max");
        if (cfg.waist.stagger_max_steps < 0)
            throw std::runtime_error("腰进步数不能为负数");
        if (cfg.grasp_zone.front_row_tolerance_m < 0.0)
            throw std::runtime_error("前排容差不能为负数");
        if (cfg.tray.z_refine_max_m < 0.0)
            throw std::runtime_error("tray.z_refine_max_m 不能为负数");
        if (cfg.tray.part_above_tray_m < 0.0)
            throw std::runtime_error("tray.part_above_tray_m 不能为负数");
        if (cfg.tray.fuse_frames < 1)
            throw std::runtime_error("tray.fuse_frames 必须 >= 1");
        if (cfg.grasp_zone.hole_pitch_m <= 1e-6 || cfg.grasp_zone.column_count < 2)
            throw std::runtime_error("hole_pitch_m 必须为正，column_count 至少为 2");
        if (cfg.grasp_zone.min_simultaneous_col_delta < 1)
            throw std::runtime_error("min_simultaneous_col_delta 必须 >= 1");
        if (cfg.grasp_zone.far_row_max < 0)
            throw std::runtime_error("far_row_max 不能为负数");
        if (cfg.waist.far_row_forward_m < 0.0)
            throw std::runtime_error("far_row_forward_m 不能为负数");
        if (cfg.tray2_place.far_row_forward_m < 0.0)
            throw std::runtime_error("tray2_place.far_row_forward_m 不能为负数");
        if (cfg.waist.ready_forward_m < 0.0)
            throw std::runtime_error("ready_forward_m 不能为负数");
        if (cfg.waist.ready_z_m < cfg.waist.z_min || cfg.waist.ready_z_m > cfg.waist.z_max)
            throw std::runtime_error("ready_z_m 必须在 z_min 与 z_max 之间");
        if (cfg.grasp_valid.right_y_max + 1e-9 < cfg.grasp_zone.column_split_y)
            throw std::runtime_error("grasp_valid.right_y_max 不能小于 column_split_y，否则右三列会被包络裁掉");
        if (cfg.grasp_valid.left_y_min > cfg.grasp_zone.column_split_y + 1e-9)
            throw std::runtime_error("grasp_valid.left_y_min 不能大于 column_split_y，否则左三列会被包络裁掉");
        if (cfg.cameras.width <= 0 || cfg.cameras.height <= 0 ||
            cfg.cameras.head_fps <= 0 || cfg.cameras.hand_fps <= 0)
            throw std::runtime_error("相机分辨率和帧率必须为正数");
        return true;
    }
    catch (const std::exception &ex)
    {
        err = std::string("读取配置失败: ") + ex.what();
        return false;
    }
}

} // namespace

bool load_move_box_config(const std::string &path, MoveBoxConfig &cfg, std::string &err)
{
    // A rejected file must not replace a caller's last complete configuration.
    MoveBoxConfig candidate;
    if (!parse_move_box_config(path, candidate, err))
        return false;
    try {
        const auto directory=std::filesystem::path(path).parent_path();
        candidate.conveyor.height_profile="conveyor";
        candidate.conveyor2.height_profile="conveyor2";
        const auto heights=directory/"conveyor_heights.yaml";
        if(std::filesystem::is_regular_file(heights))
            candidate.conveyor_heights=t170::config::load_conveyor_heights(heights.string());
        // Task-local catalog: never overwrite the four legacy/global image profiles,
        // which are also used by conveyor sessions.
        for(const std::string task:{"grasp","placement"}) for(int hand=0;hand<2;++hand) {
            const std::string side=hand?"right":"left";
            const auto catalog=directory/"calibration"/task;
            std::vector<std::filesystem::path> files;
            const auto canonical=catalog/(side+".yaml");
            if(std::filesystem::is_regular_file(canonical)) files.push_back(canonical);
            for(const auto &file:files) {
                const auto n=YAML::LoadFile(file.string());
                const int schema=n["schema_version"].as<int>();
                const bool need_image=candidate.cameras.hand_descent_correct &&
                    (task!="placement" || candidate.visual_servo.tray_place.enabled);
                const auto cameras=YAML::LoadFile((directory/"realsense_cameras.yaml").string());
                if((schema!=1 && schema!=2) || (schema==1 && task!="placement") || !n["validated"].as<bool>() ||
                   n["hand"].as<int>()!=hand || n["robot_id"].as<std::string>()!=candidate.chassis.sequence_number ||
                   (need_image && (n["camera_serial"].as<std::string>()!=cameras["realsense"][side+"_hand"]["serial"].as<std::string>() ||
                   n["width"].as<int>()!=candidate.cameras.width || n["height"].as<int>()!=candidate.cameras.height)) ||
                   (schema==2 && (n["task"].as<std::string>()!=task || n["scope"].as<std::string>()!="tray_only" ||
                                  n["validation_kind"].as<std::string>()!="manual_at_D")))
                    throw std::runtime_error("料盘标定与任务/机器人/相机/工具模型不匹配: "+file.string());
                if(n["model_fingerprint"].as<std::string>()!=t170::calibration::fingerprint(directory/"Robot_Model.yaml")) {
                    candidate.pending_model_calibrations.push_back(file.string());
                    std::cerr<<"[calibration_pending] model changed; ignored old geometry-dependent reference: "<<file<<'\n';
                    continue;
                }
                if(need_image && n["eye_fingerprint"].as<std::string>()!=t170::calibration::fingerprint(directory/(side+"_hand_to_base_result.yaml")))
                    throw std::runtime_error("手眼标定指纹不匹配: "+file.string());
                wrist_servo::PlacementCalibrationProfile entry;
                entry.universal=schema==2;
                const double x=n["compensation_xy_upright_m"][0].as<double>();
                const double y=n["compensation_xy_upright_m"][1].as<double>();
                if(!std::isfinite(x) || !std::isfinite(y) || std::hypot(x,y)>.10)
                    throw std::runtime_error("料盘示教XY补偿越界/非有限值: "+file.string());
                entry.head_xy_bias<<x,y;
                if(!need_image && schema==2) {
                    auto &entries=task=="placement"?candidate.visual_servo.calibrated_placement[hand]:candidate.visual_servo.calibrated_tray_grasp[hand];
                    entries.push_back(entry);
                    std::cout<<"[tray_calibration] task="<<task<<" hand="<<hand<<" mode=xy_only xy_m="
                        <<x<<','<<y<<" source="<<file<<'\n';
                    continue;
                }
                entry.image=candidate.visual_servo.profiles[(task=="placement"?2:0)+hand];
                auto &profile=entry.image;profile.knots.clear();
                profile.mode="geometry";profile.plane_relative_reference=true;
                profile.reference_tcp_above_plane_m=n["reference_tcp_above_plane_m"].as<double>();
                profile.reference_px<<n["reference_px"][0].as<double>(),n["reference_px"][1].as<double>();
                profile.constrain_reference_tilt=schema==1;
                profile.reference_roll_rad=n["reference_pose_tcp"][3].as<double>();
                profile.reference_pitch_rad=n["reference_pose_tcp"][4].as<double>();
                if(!std::isfinite(x) || !std::isfinite(y) || std::hypot(x,y)>.10 ||
                   !profile.reference_px.allFinite() || profile.reference_px.x()<0 || profile.reference_px.y()<0 ||
                   profile.reference_px.x()>=candidate.cameras.width || profile.reference_px.y()>=candidate.cameras.height ||
                   !std::isfinite(profile.reference_tcp_above_plane_m) || !std::isfinite(profile.reference_roll_rad) ||
                   !std::isfinite(profile.reference_pitch_rad))
                    throw std::runtime_error("料盘标定数据越界/非有限值: "+file.string());
                entry.head_xy_bias<<x,y;
                auto &entries=task=="placement"?candidate.visual_servo.calibrated_placement[hand]:candidate.visual_servo.calibrated_tray_grasp[hand];
                entries.push_back(entry);
            }
        }
        if(!wrist_servo::validate_config(candidate.visual_servo,err)) return false;
    } catch(const std::exception &ex) {err=ex.what();return false;}
    cfg = std::move(candidate);
    return true;
}

void print_move_box_config(const MoveBoxConfig &cfg)
{
    std::cout<<"[conveyor_height] enabled="<<cfg.conveyor_heights.enabled
             <<" reference="<<cfg.conveyor_heights.reference_machine<<" machines="<<cfg.conveyor_heights.machines.size()<<'\n';
    std::cout<<"[arm_coordinates] sdk_mdh_model_rad pending_task_references="<<cfg.pending_model_calibrations.size()<<'\n';
    std::cout<<"[calibration] placement tilt families left="<<cfg.visual_servo.calibrated_placement[0].size()
             <<" right="<<cfg.visual_servo.calibrated_placement[1].size()<<"; tray grasp left="<<cfg.visual_servo.calibrated_tray_grasp[0].size()
             <<" right="<<cfg.visual_servo.calibrated_tray_grasp[1].size()<<" (tray-only; belt profiles unchanged)\n";
    std::cout<<"[cfg] retract_motion fixed_ready_model_rad right="<<cfg.retract_motion.ready_right
             <<" left="<<cfg.retract_motion.ready_left<<" limits_v_a_j="
             <<cfg.retract_motion.max_joint_velocity_rad_s<<","<<cfg.retract_motion.max_joint_acceleration_rad_s2
             <<","<<cfg.retract_motion.max_joint_jerk_rad_s3<<" arrival_rad="
             <<cfg.retract_motion.arrival_joint_tolerance_rad<<" timeout_s="<<cfg.retract_motion.settle_timeout_s<<"\n";
    std::cout << "[cfg] standby right=" << cfg.standby.right << "\n"
              << "[cfg] standby left=" << cfg.standby.left << "\n"
              << "[cfg] home_tcp right=" << cfg.home_tcp.right << "\n"
              << "[cfg] home_tcp left=" << cfg.home_tcp.left << "\n"
              << "[cfg] 工作包络 grasp_valid x=[" << cfg.grasp_valid.x_min << ','
              << cfg.grasp_valid.x_max << "] z=[" << cfg.grasp_valid.z_min << ','
              << cfg.grasp_valid.z_max << "] y右=[" << cfg.grasp_valid.right_y_min << ','
              << cfg.grasp_valid.right_y_max << "] y左=[" << cfg.grasp_valid.left_y_min << ','
              << cfg.grasp_valid.left_y_max << "]；ArUco 列已分配时不再用盘心Y拒目标\n"
              << "[cfg] target select=同行最近、满排同时(3-6/2-5/1-4) front_row_tol="
              << cfg.grasp_zone.front_row_tolerance_m
              << "m\n"
              << "[cfg] columns 分列=ArUco列号(1-3右/4-6左) yaml回退split_y="
              << cfg.grasp_zone.column_split_y
              << " pitch=" << cfg.grasp_zone.hole_pitch_m
              << "m 右列1-" << (cfg.grasp_zone.column_count / 2)
              << " 左列" << (cfg.grasp_zone.column_count / 2 + 1) << "-" << cfg.grasp_zone.column_count
              << " 同时最小列差=" << cfg.grasp_zone.min_simultaneous_col_delta
              << " (如 1-4,2-5,3-6)"
              << " 远三排=row1-" << cfg.grasp_zone.far_row_max
              << " 近三排=row" << (cfg.grasp_zone.far_row_max + 1) << "-6\n"
              << "[cfg] waist home xyz=(" << cfg.waist.layer3_home(0) << ","
              << cfg.waist.layer3_home(1) << "," << cfg.waist.layer3_home(2)
              << ") x=[" << cfg.waist.x_min << "," << cfg.waist.x_max
              << "] z=[" << cfg.waist.z_min << "," << cfg.waist.z_max << "]\n"
              << "[cfg] waist grasp_z_target=" << cfg.waist.grasp_object_z_min
              << "m lower_step=" << cfg.waist.grasp_lower_z << "m z_min=" << cfg.waist.z_min
              << "m ready_z=" << cfg.waist.ready_z_m
              << "m ready_forward=" << cfg.waist.ready_forward_m
              << "m far_row_forward=" << cfg.waist.far_row_forward_m << "m\n";
    print_conveyor_station(cfg.conveyor, "conveyor");
    print_conveyor_station(cfg.conveyor2, "conveyor2");
    std::cout << std::fixed << std::setprecision(4)
              << "[cfg] chassis host=" << cfg.chassis.host
              << " type=" << cfg.chassis.robot_type
              << " seq=" << cfg.chassis.sequence_number
              << " tray=" << cfg.chassis.tray_station
              << " tray2=" << cfg.chassis.tray2_station
              << " belt=" << cfg.chassis.belt_station
              << " out=" << cfg.chassis.out_station
              << " nav_timeout_ms=" << cfg.chassis.nav_timeout_ms << "\n"
              << "[cfg] head yaw=" << cfg.head.yaw_deg
              << " pitch=" << cfg.head.pitch_deg
              << " far_pitch=" << cfg.head.far_pitch_deg
              << " roll=" << cfg.head.roll_deg
              << " deg speed=" << cfg.head.speed_deg_s << " deg/s\n"
              << "[cfg] tray z_ref=" << cfg.tray.z_ref_m
              << "m at waist_z=" << cfg.tray.z_ref_waist_z_m
              << "m part_above=" << cfg.tray.part_above_tray_m
              << "m refine_max=" << cfg.tray.z_refine_max_m
              << "m fuse_frames=" << cfg.tray.fuse_frames << "\n"
              << "[cfg] hand_z hover_above=" << cfg.head_grasp.hover_above_m
              << "m z_offset=" << cfg.head_grasp.grasp_z_offset_m
              << "\n"
              << "[cfg] grasp offset left xyz=(" << cfg.head_grasp.goal_x_offset
              << "," << cfg.head_grasp.goal_y_offset << ","
              << cfg.head_grasp.grasp_z_offset_m << ") right xyz=("
              << cfg.head_grasp.right_goal_x_offset << ","
              << cfg.head_grasp.right_goal_y_offset << ","
              << cfg.head_grasp.right_grasp_z_offset_m << ")"
              << "m\n"
              << "[cfg] row_rpy left"
              << " ready1(row3/6)=(" << cfg.head_grasp.left_row_rpy_deg[0].rx << ","
              << cfg.head_grasp.left_row_rpy_deg[0].ry << ","
              << cfg.head_grasp.left_row_rpy_deg[0].rz << ")"
              << " ready2(row2/5)=(" << cfg.head_grasp.left_row_rpy_deg[1].rx << ","
              << cfg.head_grasp.left_row_rpy_deg[1].ry << ","
              << cfg.head_grasp.left_row_rpy_deg[1].rz << ")"
              << " ready3(row4)=(" << cfg.head_grasp.left_row_rpy_deg[2].rx << ","
              << cfg.head_grasp.left_row_rpy_deg[2].ry << ","
              << cfg.head_grasp.left_row_rpy_deg[2].rz << ")"
              << " row1最远=(" << cfg.head_grasp.left_row6_rpy_deg.rx << ","
              << cfg.head_grasp.left_row6_rpy_deg.ry << ","
              << cfg.head_grasp.left_row6_rpy_deg.rz << ") deg\n"
              << "[cfg] row_rpy right"
              << " ready1(row3/6)=(" << cfg.head_grasp.right_row_rpy_deg[0].rx << ","
              << cfg.head_grasp.right_row_rpy_deg[0].ry << ","
              << cfg.head_grasp.right_row_rpy_deg[0].rz << ")"
              << " ready2(row2/5)=(" << cfg.head_grasp.right_row_rpy_deg[1].rx << ","
              << cfg.head_grasp.right_row_rpy_deg[1].ry << ","
              << cfg.head_grasp.right_row_rpy_deg[1].rz << ")"
              << " ready3(row4)=(" << cfg.head_grasp.right_row_rpy_deg[2].rx << ","
              << cfg.head_grasp.right_row_rpy_deg[2].ry << ","
              << cfg.head_grasp.right_row_rpy_deg[2].rz << ")"
              << " row1最远=(" << cfg.head_grasp.right_row6_rpy_deg.rx << ","
              << cfg.head_grasp.right_row6_rpy_deg.ry << ","
              << cfg.head_grasp.right_row6_rpy_deg.rz << ") deg\n"
              << "[cfg] tray2_place left"
              << " ready1=(" << cfg.tray2_place.left_row_rpy_deg[0].rx << ","
              << cfg.tray2_place.left_row_rpy_deg[0].ry << ","
              << cfg.tray2_place.left_row_rpy_deg[0].rz << ")"
              << " ready2=(" << cfg.tray2_place.left_row_rpy_deg[1].rx << ","
              << cfg.tray2_place.left_row_rpy_deg[1].ry << ","
              << cfg.tray2_place.left_row_rpy_deg[1].rz << ")"
              << " ready3=(" << cfg.tray2_place.left_row_rpy_deg[2].rx << ","
              << cfg.tray2_place.left_row_rpy_deg[2].ry << ","
              << cfg.tray2_place.left_row_rpy_deg[2].rz << ")"
              << " row1=(" << cfg.tray2_place.left_row6_rpy_deg.rx << ","
              << cfg.tray2_place.left_row6_rpy_deg.ry << ","
              << cfg.tray2_place.left_row6_rpy_deg.rz << ") deg\n"
              << "[cfg] tray2_place right"
              << " ready1=(" << cfg.tray2_place.right_row_rpy_deg[0].rx << ","
              << cfg.tray2_place.right_row_rpy_deg[0].ry << ","
              << cfg.tray2_place.right_row_rpy_deg[0].rz << ")"
              << " ready2=(" << cfg.tray2_place.right_row_rpy_deg[1].rx << ","
              << cfg.tray2_place.right_row_rpy_deg[1].ry << ","
              << cfg.tray2_place.right_row_rpy_deg[1].rz << ")"
              << " ready3=(" << cfg.tray2_place.right_row_rpy_deg[2].rx << ","
              << cfg.tray2_place.right_row_rpy_deg[2].ry << ","
              << cfg.tray2_place.right_row_rpy_deg[2].rz << ")"
              << " row1=(" << cfg.tray2_place.right_row6_rpy_deg.rx << ","
              << cfg.tray2_place.right_row6_rpy_deg.ry << ","
              << cfg.tray2_place.right_row6_rpy_deg.rz << ") deg\n"
              << "[cfg] tray2 offset left xyz=(" << cfg.tray2_place.goal_x_offset
              << "," << cfg.tray2_place.goal_y_offset << ","
              << cfg.tray2_place.grasp_z_offset_m << ") right xyz=("
              << cfg.tray2_place.right_goal_x_offset << ","
              << cfg.tray2_place.right_goal_y_offset << ","
              << cfg.tray2_place.right_grasp_z_offset_m
              << "[cfg] endpoint_tol=" << cfg.head_grasp.bezier_endpoint_xyz_tol_m << "m/"
              << cfg.head_grasp.bezier_endpoint_rpy_tol_deg << "deg\n"
              << "[cfg] arm vel approach=" << cfg.head_grasp.approach_vel_m_s
              << " descend=" << cfg.head_grasp.descend_vel_m_s
              << " lift=" << cfg.head_grasp.lift_vel_m_s
              << " return=" << cfg.head_grasp.return_vel_m_s
              << " grasp_retract_lift=" << cfg.head_grasp.retract_lift_vel_m_s
              << " m/s pre_grasp_settle=" << cfg.head_grasp.pre_grasp_settle_sec << "s\n"
              << "[cfg] retract connector v=" << cfg.head_grasp.retract_connector_speed_rad_s
              << " rad/s a=" << cfg.head_grasp.retract_connector_accel_rad_s2
              << " rad/s2 j=" << cfg.head_grasp.retract_connector_jerk_rad_s3
              << " rad/s3 max=" << cfg.head_grasp.retract_connector_max_s << "s\n"
              << "[cfg] cameras " << cfg.cameras.width << 'x' << cfg.cameras.height
              << " head=" << cfg.cameras.head_fps << "fps hand=" << cfg.cameras.hand_fps
              << "fps hand_live_preview=" << (cfg.cameras.hand_live_preview ? "on" : "off")
              << " hand_descent_correct="
              << (cfg.cameras.hand_descent_correct ? "on" : "off")
              << " grasp_px L=(" << cfg.cameras.left_gripper_u << ","
              << cfg.cameras.left_gripper_v << ") R=("
              << cfg.cameras.right_gripper_u << ","
              << cfg.cameras.right_gripper_v << ")"
              << " place_px L=(" << cfg.visual_servo.profiles[2].reference_px.x() << ","
              << cfg.visual_servo.profiles[2].reference_px.y() << ") R=("
              << cfg.visual_servo.profiles[3].reference_px.x() << ","
              << cfg.visual_servo.profiles[3].reference_px.y() << ")\n";
}
