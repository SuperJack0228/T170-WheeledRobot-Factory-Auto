// Real gesture entry points, model conversion and effective limits; fake IO only.
#include "t170/app/diagnostic_gestures.h"
#include "../src/motion/internal/arm_internal.h"
#include "support/reference_arm.h"
#include <filesystem>
#include <iostream>
#include <stdexcept>

using t170::motion::ArmJoints;
namespace {
bool aborted=false,stop_direct=false,locked=false;
int direct_writes=0;
ArmJoints actual[2];
std::vector<std::pair<int,Eigen::MatrixXd>> played;
void check(bool ok,const char *message) {if(!ok)throw std::runtime_error(message);}
}
int head_id=1,waist_id=2;
bool hardware_abort_requested(){return aborted;}
void hardware_abort_sleep_ms(int){}
bool can_io_faulted(){return false;}
std::string can_io_fault_message(){return {};}
bool right_arm_motors_locked(){return locked;}
bool motor_enable_id(std::uint32_t){return true;}
void enable_waist_motors(){}
int smooth_motor_move_deg(int,int,std::uint32_t*,const double*,double,int){return 0;}
int socketcan_sendcommand(int,int,std::uint32_t*,std::uint8_t,int*){return 0;}
void get_motor_waist_position(int *q){for(int i=0;i<5;++i)q[i]=0;}
void set_waist_motor_position(int*){}
void save_arm_last_commanded_position(int,const int*){}
void set_motor_position(int *counts,int hand) {
    ++direct_writes;
    ArmJoints device;
    for(int i=0;i<7;++i)device(i)=counts[i]*2*M_PI/(4*65536.);
    const auto next=t170::motion::device_to_model(hand,device);
    check((next-actual[hand]).cwiseAbs().maxCoeff()<.01,"gesture handoff jumped coordinate systems");
    actual[hand]=next;
    if(stop_direct)aborted=true;
}
namespace orch {void wave_grip_ratio(bool,double){}}
namespace t170::motion::detail {
int arm_hand_side(const Arm &arm){return arm.definition().hand;}
int rad_to_encoder_cnt(double q){return static_cast<int>(q*4*65536/(2*M_PI));}
Eigen::MatrixXd arm_read_model_joints(int hand){return actual[hand];}
int execute_arm_trajectory(const Eigen::MatrixXd &path,int hand,double,Arm*,
    const std::function<void(const wrist_servo::Joints&)> &,
    const std::function<void()> &,int) {
    const auto bounds=t170::motion::effective_arm_bounds(t170::motion::arm_definition(hand));
    check(path.rows()>1 && path.cols()==7 && path.allFinite(),"invalid gesture trajectory");
    // Same MODEL contract as the production player. Old DEVICE input fails here.
    for(int i=0;i<path.rows();++i)
        if((path.row(i).array()<bounds.minimum.array()-1e-8).any() ||
           (path.row(i).array()>bounds.maximum.array()+1e-8).any())return -3;
    check((path.row(0)-actual[hand]).norm()<1e-9,"gesture did not start at measured MODEL joints");
    actual[hand]=path.bottomRows(1);played.emplace_back(hand,path);return 0;
}
}
int main(int argc,char **argv) {
    try {
        check(argc==2,"runtime required");setenv("T170_ROOT",argv[1],1);unsetenv("T170_CONFIG_DIR");
        auto ld=t170::motion::arm_definition(0),rd=t170::motion::arm_definition(1);
        Arm left(ld,std::make_shared<ReferenceBackend>(ld)),right(rd,std::make_shared<ReferenceBackend>(rd));
        const auto reset=[&] {
            actual[0]=ld.home;actual[1]=rd.home;aborted=false;stop_direct=false;direct_writes=0;played.clear();
        };
        reset();check(arm_wave_hang(right,left)==0,"wave preparation rejected valid Home start");
        check(played.size()==2,"preparation did not move both arms");
        ArmJoints hang;hang<<-.0140,1.3142,-.5882,.2129,-.5777,.3019,.0925;
        check(actual[1].isApprox(right.to_model(hang),1e-12) && actual[0].isApprox(left.to_model(-hang),1e-12),
              "preparation changed taught DEVICE endpoints");
        // Wave lift uses the common model player; stop on its first synchronized
        // nod tick to exercise the real boundary without spending 3.3s waving.
        reset();stop_direct=true;
        check(arm_wave_right(right,left)==-4 && played.size()==3 && direct_writes==1,
              "wave did not pass preparation/lift or ignored STOP");
        reset();stop_direct=true;
        check(arm_welcome(right,left)==-4 && played.size()==2 && direct_writes==1,
              "welcome rejected valid start or ignored STOP");
        reset();aborted=true;
        check(arm_wave_hang(right,left)==-4 && played.empty() && direct_writes==0,"STOP allowed preparation");
        reset();locked=true;
        check(arm_wave_right(right,left)==-6 && played.empty() && direct_writes==0,"locked arm allowed wave");
        std::cout<<"gesture preparation/wave/welcome MODEL handoff, taught endpoints and STOP checks passed (fake IO)\n";
    } catch(const std::exception &e) {std::cerr<<e.what()<<'\n';return 1;}
}
