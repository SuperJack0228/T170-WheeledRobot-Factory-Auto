#include "t170/tasks/action_retry.h"
#include "t170/motion/waist_reach.h"
#include <iostream>
#include <stdexcept>
#include <vector>
using namespace t170::tasks;
void check(bool b,const char *m){if(!b)throw std::runtime_error(m);}
int main(){try {
    int picks=0,places=0,returns=0,reports=0,prepares=0;bool held=false,released=false,stop=false;
    ActionRecovery recovery;
    recovery.stopped=[&]{return stop;};recovery.terminal=[](int c){return c>=18 && c<=20;};
    recovery.resolve=[&](const std::string &,int,const std::function<int()> &prepare){
        ++reports;check(prepare && prepare()==0,"preparation missing");return 0;
    };
    {RecoveryScope scope(recovery);
      check(retry_action("pick",[&]{++picks;held=true;return 0;})==0,"pick");
      check(retry_action("place",[&]{++places;if(places==1)return -41;held=false;released=true;return 0;},
            [&]{++prepares;check(held,"part erased before retry");return 0;})==0,"place retry");
      check(retry_action("retreat",[&]{++returns;return returns==1?-16:0;},
            [&]{++prepares;check(released && !held,"release replayed/forgotten");return 0;})==0,"retreat retry");
      check(picks==1 && places==2 && returns==2 && reports==2 && prepares==2,"completed action replayed");
      // A later failed hand cannot erase an earlier successful hand.
      bool right=true,left=false;int attempts=0;
      check(retry_action("pair",[&]{++attempts;if(!left){if(attempts==1)return -31;left=true;}return 0;},
          [&]{check(right && !left,"partial grasp state lost");return 0;})==0 && right && left && attempts==2,"partial pair");
      for(int decision:{18,19,20}) {
          recovery.resolve=[&](const auto &,int,const auto &){return decision;};int calls=0;
          check(retry_action("failed",[&]{++calls;return -41;})==decision && calls==1,"operator decision replayed action");
      }
      stop=true;check(retry_action("stopped",[]{throw 1;return 0;})==-4,"stop issued another command");stop=false;
      recovery.resolve=[](const auto &,int code,const auto &){check(code==-32,"exception not normalized");return 19;};
      check(retry_action("throw",[]{throw std::runtime_error("fault");return 0;})==19 && recovery.detail=="fault","exception lost");
    }
    check(active_recovery==nullptr,"scope leaked into manual mode");
    check(retry_action("manual",[]{return -41;})==-41,"manual command unexpectedly retried");
    using t170::motion::reach_forward_delta;
    auto equal=[](double a,double b){return std::abs(a-b)<1e-10;};
    double current=.03;for(double expected:{.02,.02,.01,0.}) {
        const auto delta=reach_forward_delta(current,.03,.05,.02,.30);check(equal(delta,expected),"near allowance accumulated");current+=delta;
    }
    check(equal(reach_forward_delta(.215,.20,.02,.02,.30),.005),"far previous advance not deducted");
    check(reach_forward_delta(.22,.20,.02,.02,.30)<1e-10,"far RETRY renewed allowance");
    check(reach_forward_delta(.24,.20,.02,.02,.30)==0,"backwards waist command");
    check(equal(reach_forward_delta(.295,.29,.05,.02,.30),.005),"physical waist limit ignored");
    check(reach_forward_delta(NAN,.03,.05,.02,.30)==0,"invalid feedback moved waist");
    std::cout<<"action-local retry, held/released states, decisions, stop and absolute waist budgets passed\n";
}catch(const std::exception &e){std::cerr<<e.what()<<'\n';return 1;}}
