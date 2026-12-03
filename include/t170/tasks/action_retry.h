#pragma once
#include <functional>
#include <exception>
#include <string>
#include <utility>

namespace t170::tasks {
// A retry stays inside this call frame. Completed preceding actions are never replayed.
// The application owns reporting/preparation; manual commands run once without a context.
struct ActionRecovery {
    std::function<int(const std::string &,int,const std::function<int()> &)> resolve;
    std::function<bool()> stopped;
    std::function<bool(int)> terminal;
    std::function<int()> preparation;
    std::string detail;
    unsigned attempt=0;
};
inline thread_local ActionRecovery *active_recovery=nullptr;
class RecoveryScope {
    ActionRecovery *previous_;
public:
    explicit RecoveryScope(ActionRecovery &value):previous_(active_recovery){active_recovery=&value;}
    ~RecoveryScope(){active_recovery=previous_;}
};
class PreparationScope {
    ActionRecovery *context_;
    std::function<int()> previous_;
public:
    explicit PreparationScope(std::function<int()> prepare):context_(active_recovery) {
        if(context_){previous_=context_->preparation;context_->preparation=std::move(prepare);}
    }
    ~PreparationScope(){if(context_)context_->preparation=std::move(previous_);}
};
// Stateful vision loops retain their completed hands/holes in the caller.
inline int recover_failed_action(const std::string &name,int code,
                                 const std::function<int()> &prepare={}) {
    if(!active_recovery)return code;
    auto &context=*active_recovery;
    if((context.terminal && context.terminal(code)) || (context.stopped && context.stopped()))return code;
    return context.resolve(name,code,prepare?prepare:context.preparation);
}
inline int retry_action(const std::string &name,const std::function<int()> &action,
                        const std::function<int()> &prepare={},
                        const std::function<bool(int)> &accepted={}) {
    if(!active_recovery)return action();
    auto &context=*active_recovery;
    const auto previous=context.preparation;
    const unsigned outer_attempt=context.attempt;
    struct Restore {
        ActionRecovery &context;std::function<int()> previous;unsigned attempt;
        ~Restore(){context.preparation=std::move(previous);context.attempt=attempt;}
    } restore{context,previous,outer_attempt};
    if(prepare)context.preparation=prepare;
    context.attempt=0;
    for(;;){
        if(context.stopped && context.stopped())return -4;
        context.detail.clear();
        int code=-32;
        try{code=action();}
        catch(const std::exception &e){context.detail=e.what();}
        catch(...){context.detail="unknown execution exception";}
        if((accepted?accepted(code):code==0) || (context.terminal && context.terminal(code)))return code;
        if(context.stopped && context.stopped())return -4;
        const int decision=context.resolve(name,code,context.preparation);
        if(decision!=0)return decision;
        ++context.attempt;
    }
}
} // namespace t170::tasks
