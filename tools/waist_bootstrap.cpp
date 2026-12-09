// Standalone five-motor recovery. Does not initialize arms, cameras or dispatch.
#include "t170/motion/waist_bootstrap.h"
#include "Ti5_Device_SDK.hpp"
#include <chrono>
#include <algorithm>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <thread>

namespace {
volatile std::sig_atomic_t stopped=0;
void stop(int) {stopped=1;}
using namespace t170::motion;
LowerBody::Joints5 read_actual() {
    LowerBody::Joints5 q;
    for(int j=0;j<5;++j)q(j)=waist_bootstrap_directions[j]*get_Position(waist_bootstrap_ids[j]);
    if(!q.allFinite())throw std::runtime_error("腰部编码器回读无效");
    return q;
}
void send(const LowerBody::Joints5 &q) {
    for(int j=0;j<5;++j)set_Position(waist_bootstrap_ids[j],waist_bootstrap_directions[j]*q(j));
}
void print_pose(const char *tag, const LowerBody::Joints5 &q) {
    const auto p=LowerBody().Forward_Kinematics_Pose(q);
    std::cout<<std::fixed<<std::setprecision(4)<<"[first_waist] "<<tag<<" xyz="<<p.head<3>()
             <<" geometry_rad="<<q<<'\n';
}
void settle(const WaistBootstrapSample &goal) {
    const auto target=LowerBody().Forward_Kinematics(goal.joints);
    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(5);
    while(!stopped) {
        const auto actual=read_actual();
        const auto pose=LowerBody().Forward_Kinematics(actual);
        if((pose.block<3,1>(0,3)-target.block<3,1>(0,3)).norm()<=.01 &&
           (actual-goal.joints).cwiseAbs().maxCoeff()<=.04)return;
        if(std::chrono::steady_clock::now()>=until)
            throw std::runtime_error("腰部尚未到达本阶段终点，保持实际位置；不进入下一阶段");
        send(goal.joints);std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }
    throw std::runtime_error("首次动腰已中止");
}
}
int main(int argc,char **argv) {
    bool enabled=false;
    try {
        WaistBootstrapOptions options;bool preview=false;std::string log_path;
        for(int i=1;i<argc;++i) {
            const std::string arg=argv[i];
            if(arg=="--help") {
                std::cout<<"first_waist.sh [--dry-run] [--height 0.35] [--speed 0.015] [--log FILE]\n";
                return 0;
            }
            if(arg=="--dry-run"){preview=true;continue;}
            if((arg=="--height" || arg=="--speed" || arg=="--log") && i+1<argc) {
                const std::string value=argv[++i];
                if(arg=="--log")log_path=value;
                else if(arg=="--height")options.height_m=std::stod(value);
                else options.linear_speed_m_s=std::stod(value);
            }else throw std::invalid_argument("未知参数："+arg);
        }
        std::signal(SIGINT,stop);std::signal(SIGTERM,stop);
        pair();
        LowerBody::Joints5 low,high;
        for(int j=0;j<5;++j) {
            const auto id=waist_bootstrap_ids[j];
            if(!motor_paired(id))throw std::runtime_error("未连接腰部电机 ID="+std::to_string(id));
            const double a=get_Min_Position(id),b=get_Max_Position(id),s=waist_bootstrap_directions[j];
            if(!std::isfinite(a) || !std::isfinite(b) || a>=b)
                throw std::runtime_error("驱动限位读数无效 ID="+std::to_string(id));
            low(j)=std::min(s*a,s*b);high(j)=std::max(s*a,s*b);
        }
        const auto start=read_actual();
        print_pose("起点",start);
        std::cout<<"[first_waist] driver_min_rad="<<low<<" driver_max_rad="<<high<<'\n';
        const auto plan=plan_waist_bootstrap(start,low,high,options);
        print_pose("终点",plan.samples.back().joints);
        std::cout<<"[first_waist] 先升Z、到位再回X；计划 "<<plan.duration_s<<" s，"
                 <<plan.samples.size()<<" 点；Ctrl+C 停止并保持，不自动关使能\n";
        if(preview || plan.samples.size()==1){::close();return 0;}
        std::ofstream log;
        if(!log_path.empty()) {
            log.open(log_path);if(!log)throw std::runtime_error("无法写首次动腰日志："+log_path);
            log<<"elapsed_s,plan_time_s,phase,command_x,command_z,actual_x,actual_z,ankle_rad,knee_rad,hip_rad,roll_rad,yaw_rad\n";
        }
        if(stopped)throw std::runtime_error("首次动腰已取消，未使能电机");
        // Preload measured targets before enabling: never enable an old target.
        send(start);
        enabled=true;
        for(auto id:waist_bootstrap_ids){Clear_Error(id);Motor_Enable(id);}
        const auto began=std::chrono::steady_clock::now();
        for(size_t i=1;i<plan.samples.size();++i) {
            if(stopped)throw std::runtime_error("首次动腰已中止");
            const auto &sample=plan.samples[i];
            send(sample.joints);
            if(i%5==0 || i+1==plan.samples.size() || sample.phase!=plan.samples[i-1].phase) {
                const auto actual=read_actual();
                if((actual-sample.joints).cwiseAbs().maxCoeff()>.25)
                    throw std::runtime_error("腰部跟随落后超过 0.25 rad，停止推进并保持实际位置");
                for(auto id:waist_bootstrap_ids)if(get_Error_Status(id)!=0)
                    throw std::runtime_error("腰部驱动报错 ID="+std::to_string(id));
                const auto cmd=LowerBody().Forward_Kinematics(sample.joints);
                const auto fb=LowerBody().Forward_Kinematics(actual);
                if(log) {
                    const double elapsed=std::chrono::duration<double>(std::chrono::steady_clock::now()-began).count();
                    log<<elapsed<<','<<sample.time_s<<','<<sample.phase<<','<<cmd(0,3)<<','<<cmd(2,3)<<','<<fb(0,3)<<','<<fb(2,3);
                    for(int j=0;j<5;++j)log<<','<<actual(j);log<<'\n';log.flush();
                }
            }
            // Relative waits deliberately slow down if IO is late, never catch
            // up with a burst of setpoints after a delayed encoder read.
            std::this_thread::sleep_for(std::chrono::duration<double>(sample.time_s-plan.samples[i-1].time_s));
            if(i+1==plan.samples.size() || sample.phase!=plan.samples[i+1].phase) {
                settle(sample);print_pose(sample.phase==1?"升Z到位":"X回零到位",read_actual());
            }
        }
        ::close();return 0;
    }catch(const std::exception &e) {
        std::cerr<<"[first_waist] "<<e.what()<<'\n';
        if(enabled)try{send(read_actual());}catch(...){std::cerr<<"[first_waist] 无法确认保持，请现场处理\n";}
        try{::close();}catch(...){}
        return stopped?130:2;
    }
}
