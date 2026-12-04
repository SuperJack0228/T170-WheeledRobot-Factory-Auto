#include "t170/motion/waist_bootstrap.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace t170::motion {
namespace {
double violation(double q, double low, double high) {
    return std::max({0., low-q, q-high});
}
LowerBody::Joints5 continuous_ik(const LowerBody &kin, const Eigen::Matrix4d &target,
    const LowerBody::Joints5 &seed, const LowerBody::Joints5 &low, const LowerBody::Joints5 &high) {
    double cx=0, cz=0;
    auto waist=kin.Inverse_Waist(target.block<3,3>(0,0),cx,cz);
    const double x=target(0,3)-cx, z=target(2,3)-cz;
    const auto &p=kin.params();
    const double c=(x*x+z*z-p.L1*p.L1-p.L2*p.L2)/(2*p.L1*p.L2);
    if(!std::isfinite(c) || c < -1.-1e-9 || c > 1.+1e-9)
        throw std::runtime_error("首次动腰路径几何不可达；未执行运动");
    LowerBody::Joints5 best;
    double score=std::numeric_limits<double>::infinity();
    for(double knee : {std::acos(std::clamp(c,-1.,1.)), -std::acos(std::clamp(c,-1.,1.))}) {
        const double a=p.L1+p.L2*std::cos(knee), b=p.L2*std::sin(knee);
        const double ankle=std::atan2(-a*x-b*z,-b*x+a*z);
        LowerBody::Joints5 q;
        q<<ankle,knee,-ankle-knee-waist(0),waist(1),waist(2);
        bool allowed=q.allFinite();
        for(int j=0;j<5;++j) {
            q(j)=seed(j)+LowerBody::WrapPi(q(j)-seed(j));
            // Never reject a start merely for touching a limit. If it is
            // already outside, the escape path may not increase that violation.
            if(violation(q(j),low(j),high(j)) > violation(seed(j),low(j),high(j))+1e-8)
                allowed=false;
        }
        const double candidate=(q-seed).squaredNorm();
        if(allowed && candidate<score) {best=q;score=candidate;}
    }
    if(!std::isfinite(score))
        throw std::runtime_error("首次动腰路径会继续越过驱动限位，无法按先升Z再回X恢复；未执行运动");
    return best;
}
}

WaistBootstrapPlan plan_waist_bootstrap(const LowerBody::Joints5 &start,
    const LowerBody::Joints5 &minimum, const LowerBody::Joints5 &maximum,
    const WaistBootstrapOptions &o) {
    if(!start.allFinite() || !minimum.allFinite() || !maximum.allFinite() ||
       (minimum.array()>=maximum.array()).any() || !std::isfinite(o.height_m) ||
       o.height_m<.30 || o.height_m>.45 || !std::isfinite(o.linear_speed_m_s) ||
       o.linear_speed_m_s<=0 || o.linear_speed_m_s>.03 || !std::isfinite(o.joint_speed_rad_s) ||
       o.joint_speed_rad_s<=0 || o.joint_speed_rad_s>.15 || !std::isfinite(o.period_s) ||
       o.period_s<.005 || o.period_s>.1)
        throw std::invalid_argument("首次动腰参数或驱动限位无效");
    LowerBody kin;
    auto pose=kin.Forward_Kinematics(start);
    WaistBootstrapPlan plan;plan.samples.push_back({start,0,0});
    // An already raised robot is never lowered by this tool.
    const double height=std::max(o.height_m,pose(2,3));
    for(int phase : {1,2}) {
        auto target=pose;
        if(phase==1)target(2,3)=height;
        else target(0,3)=0;
        const double distance=(target.block<3,1>(0,3)-pose.block<3,1>(0,3)).norm();
        if(distance<1e-6)continue;
        const int count=std::max(2,static_cast<int>(std::ceil(distance/.0005)));
        std::vector<LowerBody::Joints5> path{plan.samples.back().joints};
        for(int i=1;i<=count;++i) {
            const double u=static_cast<double>(i)/count;
            const double s=u*u*u*(10+u*(-15+6*u));
            auto step=pose;
            step.block<3,1>(0,3)=pose.block<3,1>(0,3)+s*(target.block<3,1>(0,3)-pose.block<3,1>(0,3));
            path.push_back(continuous_ik(kin,step,path.back(),minimum,maximum));
        }
        // Stretch the phase rather than clipping a joint or jumping branches.
        double dt=std::max(o.period_s,1.875*distance/(o.linear_speed_m_s*count));
        for(size_t i=1;i<path.size();++i) {
            if((path[i]-path[i-1]).cwiseAbs().maxCoeff()>.2)
                throw std::runtime_error("首次动腰逆解构型不连续；未执行运动");
            dt=std::max(dt,(path[i]-path[i-1]).cwiseAbs().maxCoeff()/o.joint_speed_rad_s);
        }
        const int subdivisions=std::max(1,static_cast<int>(std::ceil(dt/o.period_s)));
        const double step_dt=dt/subdivisions;
        for(size_t i=1;i<path.size();++i) {
            for(int k=1;k<=subdivisions;++k) {
                plan.duration_s+=step_dt;
                const auto q=(path[i-1]+(static_cast<double>(k)/subdivisions)*(path[i]-path[i-1])).eval();
                plan.samples.push_back({q,plan.duration_s,phase});
            }
        }
        pose=target;
    }
    const auto &last=plan.samples.back().joints;
    if((last.array()<minimum.array()-1e-8).any() || (last.array()>maximum.array()+1e-8).any())
        throw std::runtime_error("首次动腰终点仍超出驱动限位；未执行运动");
    return plan;
}
}
