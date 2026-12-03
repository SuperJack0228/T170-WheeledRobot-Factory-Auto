// Actual status reporter + cached IO ports. No motion/SDK/device transport is linked.
#include "support/factory_ports.h"
#include "../src/tasks/internal/runtime.h"
#include "t170/telemetry/manipulator_feedback.h"
#include "t170/common/units.h"
#include <iostream>
#include <stdexcept>
MoveBoxConfig g_move_cfg;
namespace {
gripper::SideFeedback feedbacks[2];
bool active=false;
void check(bool ok,const char *message){if(!ok)throw std::runtime_error(message);}
struct Gateway : factory_test::Gateway {
    std::atomic<int> publications{0};bool throw_on_publish=false;
    t170::integration::dispatch::ManipulatorStatus latest;
    void update_manipulators(const t170::integration::dispatch::ManipulatorStatus &status) override {
        ++publications;latest=status;if(throw_on_publish)throw std::runtime_error("synthetic report failure");
    }
};
}
namespace gripper {
struct Gripper::SideImpl {};
Gripper::Gripper(const Config &cfg):config_(cfg){}
Gripper::~Gripper()=default;
SideFeedback Gripper::feedback(Side side) const {return feedbacks[side==Side::Left?0:1];}
}
namespace orch {
HwSession *g_hw=nullptr;
DispatchBoard dispatch_board_snapshot(){DispatchBoard board;board.active=active;return board;}
Chassis &chassis_seer(){return t170::tasks::services().chassis;}
bool ensure_chassis(){return false;} // Disconnected chassis must not suppress arm publication.
}
int main(){try {
    using namespace t170::telemetry;
    ManipulatorFeedbackCache isolated;
    check(!isolated.read(0) && !isolated.read(1),"startup fabricated zero angle measurements");
    std::array<double,7> bad{};bad[3]=NAN;
    check(!isolated.publish(0,bad) && !isolated.read(0),"invalid feedback entered cache");
    check(!isolated.publish(-1,{}) && !isolated.read(2),"invalid hand entered cache");
    GripperOpenSwitch sw;
    check(sw.update(5.5,5.5,0,true)==true && sw.update(3,5.5,0,true)==true,"normal open/release not recognized");
    check(sw.update(1.4,5.5,0,true)==false && sw.update(0,5.5,0,true)==false,"holding or empty closed claw called open");
    check(sw.update(2.8,5.5,0,true)==false && sw.update(3,5.5,0,true)==true,"binary switch chatters near midpoint");
    check(!sw.update(5.5,5.5,0,false).has_value(),"failed IO claimed an observed open state");
    GripperOpenSwitch reversed;
    check(reversed.update(0,0,5.5,true)==true && reversed.update(5.5,0,5.5,true)==false,"calibrated endpoint direction ignored");
    factory_test::Chassis chassis;Gateway gateway;
    t170::tasks::Services services{chassis,gateway};t170::tasks::bind_services(&services);
    gripper::Gripper g;orch::HwSession hw;hw.g=&g;orch::g_hw=&hw;
    for(auto &fb:feedbacks){fb.have_feedback=fb.io_ok=true;fb.position_rad=5.5;}
    orch::publish_dispatch_manipulators();check(!gateway.publications,"maintenance mode published manipulator state");
    active=true;orch::publish_dispatch_manipulators();
    check(gateway.publications==1 && !gateway.latest.left_joint_angles_deg &&
          !gateway.latest.right_joint_angles_deg && gateway.latest.is_left_gripper_open==true &&
          gateway.latest.is_right_gripper_open==true,"unmeasured arm was replaced with zeros");
    auto &cache=manipulator_feedback_cache();
    std::array<double,7> left{-.5,.8,-1.,1.2,1.4,-1.6,2.},right{.6,-.9,1.1,-1.3,-1.5,1.7,-2.1};
    cache.publish(0,left);cache.publish(1,right);
    orch::publish_dispatch_manipulators();
    for(int j=0;j<7;++j){
        check(std::abs(gateway.latest.left_joint_angles_deg->at(j)-left[j]*rad2deg)<1e-4,"left order/sign/degree conversion");
        check(std::abs(gateway.latest.right_joint_angles_deg->at(j)-right[j]*rad2deg)<1e-4,"right order/sign/degree conversion");
    }
    feedbacks[1].position_rad=1.3;orch::publish_dispatch_manipulators();
    check(gateway.latest.is_left_gripper_open==true && gateway.latest.is_right_gripper_open==false,
          "right close changed the left gripper state");
    feedbacks[1].position_rad=3.;orch::publish_dispatch_manipulators();
    check(gateway.latest.is_left_gripper_open==true && gateway.latest.is_right_gripper_open==true,
          "right release did not update only the right gripper");
    feedbacks[0].io_ok=false;orch::publish_dispatch_manipulators();
    check(!gateway.latest.is_left_gripper_open.has_value() && gateway.latest.is_right_gripper_open==true,
          "missing left feedback cleared the right gripper or invented a left state");
    active=false;const int previous=gateway.publications;
    orch::publish_dispatch_manipulators();check(gateway.publications==previous,"publication continued after dispatch exit");
    active=true;gateway.throw_on_publish=true;
    orch::start_chassis_status_reporter();
    const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(2);
    while(gateway.publications<previous+2 && std::chrono::steady_clock::now()<deadline)
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    orch::stop_chassis_status_reporter();
    check(gateway.publications>=previous+2,"telemetry exception killed the background reporter");
    orch::g_hw=nullptr;t170::tasks::bind_services(nullptr);
    std::cout<<"dispatch telemetry: measured device degrees, per-hand gripper switches, invalid samples and maintenance gating passed; no device transport linked\n";
}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}}
