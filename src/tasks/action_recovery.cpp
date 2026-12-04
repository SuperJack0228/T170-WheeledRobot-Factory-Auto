#include "internal/runtime.h"
#include "t170/telemetry/dispatch_metrics.h"
#include <chrono>
#include <iostream>
namespace orch {
namespace {
bool recovery_stopped(){return hardware_abort_requested() || (g_hw && g_hw->abort && g_hw->abort->load());}
}
int dispatch_recover_execution(DispatchClient &client,const std::string &action,int code,
                               const std::function<int()> &prepare)
{
    if(recovery_stopped())return -4;
    // A preparation/arm failure must also stop any overlapped navigation.
    // Use the existing connection; recovery never starts a chassis connection.
    try {
        auto &base=t170::tasks::services().chassis;
        if(base.IsConnected())base.CancelNav();
    } catch(const std::exception &e) {
        std::cerr<<"[action_recovery] cancel navigation: "<<e.what()<<'\n';
    }
    std::string description=action+"失败，code="+std::to_string(code);
    if(g_hw && !g_hw->last_task_error.empty())description+="；"+g_hw->last_task_error;
    if(t170::tasks::active_recovery && !t170::tasks::active_recovery->detail.empty())
        description+="；"+t170::tasks::active_recovery->detail;
    for(;;){
        timing_event("action_failure",action,"failed",description,{{"code",double(code)}});
        std::cerr<<"[action_recovery] "<<description<<"；原地上报，5秒后回本动作准备位，不回home、不导航\n";
        // The SDK blocks for an operator choice. Keep it alive and join it before
        // leaving this scope; never detach a call retaining a Client reference.
        std::atomic<bool> finished{false};int decision=kDispatchReportFailed;
        std::thread report([&]{
            try{decision=dispatch_report_ex(client,description.c_str());}
            catch(const std::exception &e){std::cerr<<"[action_recovery] report exception: "<<e.what()<<'\n';}
            catch(...){std::cerr<<"[action_recovery] unknown report exception\n";}
            finished.store(true);
        });
        struct Join {std::thread &thread;~Join(){if(thread.joinable())thread.join();}} join{report};
        for(int elapsed=0;elapsed<5000 && !recovery_stopped();elapsed+=100){
            if(finished.load() && (decision==kDispatchOffline || decision==kDispatchReportFailed))break;
            hardware_abort_sleep_ms(100);
        }
        int ready=0;
        if(!recovery_stopped() && !(finished.load() && (decision==kDispatchOffline || decision==kDispatchReportFailed))){
            board_activity(action+"异常已上报，返回本动作准备姿态");
            timing_event("action_recovery",action,"preparing","gripper/part state retained");
            if(finished.load() && decision==0 && can_io_faulted())can_io_fault_clear();
            try{ready=prepare?prepare():0;}
            catch(const std::exception &e){ready=-32;std::cerr<<"[action_recovery] prepare: "<<e.what()<<'\n';}
            catch(...){ready=-32;}
            timing_event("action_recovery",action,ready==0?"ready":"prepare_failed","",{{"code",double(ready)}});
            board_activity(ready==0?"已回准备姿态，等待调度重试／跳过／下线":"准备姿态恢复未完成，原地等待处理");
        }
        // An operator stop forbids preparation/retry. The field SDK still owns
        // completion of its blocking report; wait without spinning or deleting it.
        while(!finished.load())std::this_thread::sleep_for(std::chrono::milliseconds(50));
        report.join();
        if(recovery_stopped())return -4;
        if(decision!=0)return decision;
        if(ready!=0){
            if(can_io_faulted())can_io_fault_clear();
            try{ready=prepare?prepare():0;}catch(...){ready=-32;}
            if(ready!=0){description=action+"返回准备姿态失败，code="+std::to_string(ready);code=ready;continue;}
        }
        timing_event("retry",action,"retrying","operator RETRY; resume this action only");
        return 0;
    }
}

}
