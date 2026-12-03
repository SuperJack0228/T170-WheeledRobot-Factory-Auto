#pragma once
#include <memory>
#include <string>
#include <array>
#include <optional>

namespace t170::integration::dispatch {
inline constexpr char kReportRetry[] = "RETRY";
inline constexpr char kReportSkip[] = "SKIP";
inline constexpr char kReportOffline[] = "OFFLINE";
struct Snapshot {
    bool is_map_updated=false;
    std::string raw_material_point,well_done_point,standby_point,charge_point;
    std::string sequence_one_port_one,sequence_one_port_two,sequence_two_port_one,sequence_two_port_two;
};
struct ManipulatorStatus {
    // Actual output-shaft device angles in degrees, never SDK model angles.
    // Missing observations do not overwrite the SDK's last measured state.
    std::optional<std::array<float,7>> left_joint_angles_deg,right_joint_angles_deg;
    // Each side is published on its own. A missing sample leaves that side unset
    // so the SDK keeps its last confirmed value.
    std::optional<bool> is_left_gripper_open,is_right_gripper_open;
};
class Client {
public:
    virtual ~Client()=default;
    virtual std::string apply_mission()=0;
    virtual bool apply_place_raw_material(int timeout_ms)=0;
    virtual bool apply_pick_up_half_done(int timeout_ms)=0;
    virtual bool apply_place_half_done(int timeout_ms)=0;
    virtual bool apply_pick_up_well_done(int timeout_ms)=0;
    virtual bool mission_done()=0;
    virtual bool pick_up_done()=0;
    virtual bool place_done()=0;
    virtual bool raw_material_empty()=0;
    virtual bool well_done_material_full()=0;
    // Blocks until the operator chooses. RETRY, SKIP, or OFFLINE.
    // An empty message, a send failure, or a disconnect returns an empty string.
    virtual std::string report_exception(const std::string &message)=0;
    // Disconnect first, then join the task receiver, then destroy this wrapper.
    virtual void close() noexcept=0;
};
class Gateway {
public:
    virtual ~Gateway()=default;
    virtual std::unique_ptr<Client> connect(const std::string &robot_type,const std::string &serial)=0;
    virtual Snapshot snapshot() const=0;
    virtual void update_pose(double x,double y,double yaw,const std::string &station)=0;
    virtual void update_battery(int percent)=0;
    virtual void update_manipulators(const ManipulatorStatus &)=0;
    virtual void mark_map_current()=0;
};
std::unique_ptr<Gateway> make_robot_client_gateway();
} // namespace t170::integration::dispatch
