#include "t170/motion/waist_bootstrap.h"
#include <cmath>
#include <iostream>
#include <stdexcept>
using namespace t170::motion;
namespace {
void check(bool ok,const char *reason){if(!ok)throw std::runtime_error(reason);}
LowerBody::Joints5 at(double x,double z) {
    LowerBody::Pose6 pose;pose<<x,0,z,0,0,0;
    return LowerBody().Inverse_Kinematics_Pose(pose);
}
void validate(const WaistBootstrapPlan &plan,const LowerBody::Joints5 &start) {
    LowerBody kin;auto first=kin.Forward_Kinematics(start);
    bool recenter=false;double last_z=first(2,3);
    for(size_t i=1;i<plan.samples.size();++i) {
        const auto &s=plan.samples[i], &before=plan.samples[i-1];
        const auto pose=kin.Forward_Kinematics(s.joints);
        const double dt=s.time_s-before.time_s;
        check(dt>0 && dt<=.020001,"setpoint interval not bounded");
        check((s.joints-before.joints).cwiseAbs().maxCoeff()/dt<=.080001,"joint speed limit exceeded");
        check((s.joints-before.joints).cwiseAbs().maxCoeff()<=.001601,"joint setpoint jump");
        check((pose.block<3,3>(0,0)-first.block<3,3>(0,0)).norm()<1e-8,"waist attitude changed");
        if(s.phase==1) {
            check(!recenter,"lift resumed after X motion");
            check(std::abs(pose(0,3)-first(0,3))<.0001,"X changed during lift");
            check(pose(2,3)>=last_z-1e-6,"waist lowered during lift");
            last_z=pose(2,3);
        }else {
            recenter=true;
            check(std::abs(pose(2,3)-std::max(.35,first(2,3)))<.0001,"Z changed during X recenter");
        }
    }
    auto end=kin.Forward_Kinematics(plan.samples.back().joints);
    check(std::abs(end(0,3))<1e-7 && std::abs(end(2,3)-std::max(.35,first(2,3)))<1e-7,"wrong recovery endpoint");
}
}
int main(){try {
    const auto low=LowerBody::Joints5::Constant(-M_PI).eval();
    const auto high=LowerBody::Joints5::Constant(M_PI).eval();
    const auto start=at(-.25,.18);
    check(start(0)>120*M_PI/180,"fixture is not outside normal ankle software limit");
    validate(plan_waist_bootstrap(start,low,high),start);
    auto touching=high;touching(0)=start(0);
    auto plan=plan_waist_bootstrap(start,low,touching);
    validate(plan,start);
    for(const auto &s:plan.samples)check(s.joints(0)<=touching(0)+1e-8,"moved further out of driver limit");
    // Encoder position just beyond a driver bound must be allowed to escape,
    // without an inward margin or a gate that rejects the measured start.
    touching(0)=start(0)-.00002;
    plan=plan_waist_bootstrap(start,low,touching);validate(plan,start);
    double last=.00002;
    for(const auto &s:plan.samples) {
        double excess=std::max(0.,s.joints(0)-touching(0));
        check(excess<=last+1e-8,"existing violation grew during recovery");last=excess;
    }
    check(last<1e-8,"driver-bound recovery did not reenter range");
    const auto raised=at(.1,.50);validate(plan_waist_bootstrap(raised,low,high),raised);
    check(plan_waist_bootstrap(at(0,.35),low,high).samples.size()==1,"repeated recovery moved an initialized robot");
    auto impossible=high;impossible(1)=start(1)-.2;
    bool rejected=false;try{plan_waist_bootstrap(start,low,impossible);}catch(const std::exception &){rejected=true;}
    check(rejected,"outward motion past driver limit accepted");
    auto invalid=start;invalid(0)=NAN;rejected=false;
    try{plan_waist_bootstrap(invalid,low,high);}catch(const std::exception &){rejected=true;}
    check(rejected,"invalid encoder start accepted");
    std::cout<<"first waist: low factory pose, touching/outside driver limits, Z-before-X, continuity, speed and repeated use passed\n";
}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}}
