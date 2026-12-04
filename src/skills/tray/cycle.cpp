#include "../internal/execution.h"
#include "t170/skills/legacy/runtime.h"
#include "t170/motion/arm.h"
#include "t170/common/units.h"
#include "t170/motion/cartesian_tracking.h"
#include "t170/motion/feedback.h"
#include "t170/motion/retreat.h"
#include "t170/motion/servo_handoff.h"
#include "t170/motion/servo.h"
#include "t170/motion/waist_reach.h"
#include "t170/telemetry/dispatch_metrics.h"
#include "t170/hardware/head.h"
#include "t170/hardware/device_bus.h"

#include <algorithm>
#include <iomanip>
#include <iostream>
#include <string>
#include <sstream>
#include <mutex>
#include <thread>
#include <sys/select.h>
#include <unistd.h>

using std::string;
using std::thread;

namespace move_box
{

namespace
{

bool aborting(const std::function<bool()> &should_abort)
{
    return hardware_abort_requested() || (should_abort && should_abort());
}

/** 料盘二精度测试：到位后停住。回车继续；输入 quit 再回车则退出。 */


} // namespace

GraspToStandbyResult run_tray_cycle_impl(
    gripper::Gripper &g,
    Arm &arm_r,
    Arm &arm_l,
    WaistRobot &waist,
    Eigen::Matrix<double, 1, 6> &posup_down_3_layer,
    RealSenseMultiCam &cameras,
    SegPoseBridge &bridge,
    const std::array<double, 16> &cam2robot,
    std::string &err,
    const std::function<bool()> &should_abort,
    SegEngineId engine_id,
    bool adaptive_approach_rpy,
    bool holding_r,
    bool holding_l,
    const std::function<void(bool did_r, bool did_l)> &on_place_retract,
    bool allow_waist_rise,
    const std::function<void()> &on_waist_up)
{
    bool waist_adjusted=false;
    auto head_approach = [&](Arm &right,Arm &left,HeadAssignState &state,bool move_right,bool move_left) {
        const auto result = run_head_approach_selective(right,left,state,move_right,move_left);
        t170::skills::detail::report_native(result.ret_r,result.ret_l,move_right,move_left,t170::skills::Stage::Approach);
        return result;
    };
    auto contact = [&](gripper::Gripper &gripper, Arm &right, Arm &left,
                       HeadAssignState &state, HandMoveState &hands) {
        // Retry planning only, before any descent is executed. Once motion/servo
        // has started, the dispatcher owns recovery rather than moving the waist low.
        auto original=state;
        ArmLineMoveResult result;
        for(;;){
            result=run_hand_approach_and_grasp(gripper,right,left,state,hands);
            const bool rejected=result.ret_r==-41 || result.ret_l==-41;
            if(!rejected || aborting(should_abort))break;
            const auto &w=g_move_cfg.waist;
            if(!sync_waist_layer3_from_encoders(waist,posup_down_3_layer,"规划补偿腰前伸前"))break;
            const bool far=(hands.move_r && tray_row_is_far(state.row_r)) ||
                           (hands.move_l && tray_row_is_far(state.row_l));
            const double nominal=far?w.layer3_home(0)+(tray_hole_task()==TrayHoleTask::PlaceEmpty?
                g_move_cfg.tray2_place.far_row_forward_m:w.far_row_forward_m):waist_ready_x();
            const double allowance=far?w.reach_far_extra_m:w.reach_near_extra_m;
            const double before=posup_down_3_layer(0);
            const double delta=t170::motion::reach_forward_delta(before,nominal,allowance,w.reach_step_m,w.x_max);
            if(delta<.002){std::cerr<<"[waist_reach] allowance exhausted far="<<far<<" current_x="<<before<<'\n';break;}
            const double clearance=tray_z_ref_now()+.04;
            if((!right_arm_motors_locked() && arm_get_tcp_pos(right)(2)<clearance) || arm_get_tcp_pos(left)(2)<clearance){
                std::cerr<<"[waist_reach] 腕部尚未离开料盘，交调度恢复后重试，不低位平移腰\n";break;
            }
            std::ostringstream log;
            log<<std::fixed<<std::setprecision(4)<<"[waist_reach] plan rejected; far="<<far<<" x="<<before<<" -> "<<before+delta
                <<" absolute_cap="<<std::min(nominal+allowance,w.x_max)<<" previous_forward="<<std::max(0.,before-nominal);
            std::cout<<log.str()<<'\n';
            if(!waist_layer3_move_x_only(waist,posup_down_3_layer,before+delta,true,false))break;
            const double actual=posup_down_3_layer(0)-before;
            if(actual<.002)break;
            state=original; // Contact changed B into C; restore B before compensation.
            apply_grasp_stagger_waist_comp(state,actual);
            original=state;waist_adjusted=true;
            orch::timing_event("waist_reach","tray","retrying","same world hole; shoulder-relative X compensated",
                {{"delta_m",actual},{"current_x_m",posup_down_3_layer(0)},{"cap_x_m",std::min(nominal+allowance,w.x_max)}});
        }
        t170::skills::detail::report_native(result.ret_r,result.ret_l,hands.move_r,hands.move_l,
                                           t170::skills::Stage::AlignDescend);
        return result;
    };
    GraspToStandbyResult out;
    g_grasp_adaptive_rpy = adaptive_approach_rpy;
    struct AdaptiveRpyGuard
    {
        ~AdaptiveRpyGuard() { g_grasp_adaptive_rpy = false; }
    } adaptive_guard;

    if (aborting(should_abort))
    {
        out.status = GraspToStandbyStatus::Aborted;
        return out;
    }

    if (aborting(should_abort))
    {
        out.status = GraspToStandbyStatus::Aborted;
        return out;
    }

    // 远三排记忆或腰已前伸：开拍前就摆远排腰/头，避免先近排拍再切远排重拍。
    const bool grasp_parts = tray_hole_task() == TrayHoleTask::GraspParts;
    const bool far_memory = grasp_parts && tray1_far_band_active();
    const double nominal_far_x=g_move_cfg.waist.layer3_home(0)+(grasp_parts?
        g_move_cfg.waist.far_row_forward_m:g_move_cfg.tray2_place.far_row_forward_m);
    bool started_at_far_pose=posup_down_3_layer(0)>=nominal_far_x-.01;
    {
        if (far_memory && !started_at_far_pose)
        {
            std::cout << "[waist] 远三排记忆：开拍前先腰前伸，不再先近排拍照\n";
            const double actual = waist_layer3_ensure_far_row_forward(
                waist, posup_down_3_layer, g_move_cfg.waist.far_row_forward_m);
            if (actual > 1e-9)
                out.waist_adjusted = true;
            if (aborting(should_abort))
            {
                out.status = GraspToStandbyStatus::Aborted;
                return out;
            }
            started_at_far_pose=posup_down_3_layer(0)>=nominal_far_x-.01;
        }
        // 腰还停在远排前伸时，头必须是 far_pitch。补抓不能把头拉回标定 40°，
        // 否则近处两个码会切出画面。到位后再拍照，外参由 load_head_cam2robot 按编码器现算。
        if (started_at_far_pose)
            std::cout << std::fixed << std::setprecision(4)
                      << "[head] 腰在远排前伸 x=" << posup_down_3_layer(0)
                      << " m，本轮头俯仰 "
                      << std::setprecision(1) << g_move_cfg.head.far_pitch_deg
                      << "°，按该角度现算相机外参"
                      << (far_memory ? "（远三排记忆）\n" : "\n");
        const int head_rc = started_at_far_pose ? enable_head_far_pitch()
                                                : enable_head_calib_pose();
        if (head_rc == -4 || aborting(should_abort))
        {
            out.status = GraspToStandbyStatus::Aborted;
            return out;
        }
        if (head_rc != 0)
        {
            std::cerr << "[grasp] 本轮头部使能/到位失败 code=" << head_rc << "，不拍照\n";
            out.status = GraspToStandbyStatus::CamFail;
            return out;
        }
    }

    if (tray_hole_task() == TrayHoleTask::PlaceEmpty)
        log_phase_banner("料盘2空孔放置：头相机识别分配(class1)");
    else if (adaptive_approach_rpy)
        log_phase_banner("抓取流程(自适应姿态)：头相机识别分配(class0)");
    else
        log_phase_banner("抓取流程：头相机识别分配(class0)");
    const bool skip_r = holding_r;
    const bool skip_l = holding_l;
    if (skip_r || skip_l)
        std::cout << (tray_hole_task() == TrayHoleTask::PlaceEmpty
                          ? "[tray2] 已放置 右="
                          : "[grasp] 已持件 右=")
                  << (skip_r ? 1 : 0)
                  << " 左=" << (skip_l ? 1 : 0)
                  << (tray_hole_task() == TrayHoleTask::PlaceEmpty
                          ? "，本轮只给未放侧补放\n"
                          : "，本轮只给空爪补抓，合爪保持\n");
    HeadAssignState st = detect_and_assign_head(
        cameras, bridge, cam2robot, true, engine_id, skip_r, skip_l);
    out.st = st;
    out.zone_count_ok = st.zone_count_ok;
    out.zone_right = st.zone_right;
    out.zone_left = st.zone_left;
    if (aborting(should_abort))
    {
        out.status = GraspToStandbyStatus::Aborted;
        return out;
    }

    {
        std::cout << std::fixed << std::setprecision(4)
                  << "[waist] 抓取腰高 ready_z=" << waist_ready_z()
                  << " m（home z=" << g_move_cfg.waist.layer3_home(2)
                  << "）盘面参考 z=" << tray_z_ref_now()
                  << " 物体顶面参考=" << expected_object_top_z() << " m\n";
    }

    std::cout << "[head] goal_last_r: " << st.goal_last_r << std::endl;
    std::cout << "[head] goal_last_l: " << st.goal_last_l << std::endl;

    if (!st.have_r)
        std::cout << (skip_r ? "[head] 右手已持件，本轮不抓右手\n"
                             : "[head] 未识别到右手，跳过右手手相机/抓取\n");
    if (!st.have_l)
        std::cout << (skip_l ? "[head] 左手已持件，本轮不抓左手\n"
                             : "[head] 未识别到左手，跳过左手手相机/抓取\n");
    if (!st.move_r && st.have_r)
        log_arm_skip_right();
    if (!st.move_l && st.have_l)
        log_arm_skip_left();
    if (!st.move_r && !st.move_l)
    {
        out.status = GraspToStandbyStatus::NoTarget;
        return out;
    }

    waist_adjusted = out.waist_adjusted;
    {
        const bool far_r = st.move_r && tray_row_is_far(st.row_r);
        const bool far_l = st.move_l && tray_row_is_far(st.row_l);
        if (far_r || far_l)
        {
            if (grasp_parts)
                tray1_far_band_set(true);
            std::cout << "[waist] 目标在离机器人远的三排"
                      << (far_r ? " 右 from_robot=" + std::to_string(st.row_r) +
                                      " ArUco=" + std::to_string(st.row_aruco_r)
                                : "")
                      << (far_l ? " 左 from_robot=" + std::to_string(st.row_l) +
                                      " ArUco=" + std::to_string(st.row_aruco_l)
                                : "")
                      << "，腰前伸后抓取，本轮抓完不收回\n";
            const double forward_m = (tray_hole_task() == TrayHoleTask::PlaceEmpty)
                                         ? g_move_cfg.tray2_place.far_row_forward_m
                                         : g_move_cfg.waist.far_row_forward_m;
            const double actual =
                waist_layer3_ensure_far_row_forward(waist, posup_down_3_layer, forward_m);
            if (actual > 1e-9)
                waist_adjusted = true;
            if (aborting(should_abort))
            {
                out.status = GraspToStandbyStatus::Aborted;
                out.waist_adjusted = waist_adjusted;
                return out;
            }
            // 开拍时已是远排腰/头且腰几乎没再动：首张照片外参已对，跳过重拍。
            if (started_at_far_pose && actual <= 1e-9)
            {
                std::cout << "[head] 已在远排姿态，跳过远排重拍\n";
            }
            else
            {
                std::cout << "[head] 远三排：低头到 " << std::fixed << std::setprecision(1)
                          << g_move_cfg.head.far_pitch_deg
                          << "°，head_transform 重算外参后重拍\n";
                const int head_rc = enable_head_far_pitch();
                if (head_rc == -4 || aborting(should_abort))
                {
                    out.status = GraspToStandbyStatus::Aborted;
                    out.waist_adjusted = waist_adjusted;
                    return out;
                }
                if (head_rc != 0)
                    std::cerr << "[head] 远排低头失败 code=" << head_rc
                              << "，仍按当前头角重拍\n";
                HeadAssignState st_far = detect_and_assign_head(
                    cameras, bridge, cam2robot, true, engine_id, skip_r, skip_l);
                if (aborting(should_abort))
                {
                    out.status = GraspToStandbyStatus::Aborted;
                    out.waist_adjusted = waist_adjusted;
                    return out;
                }
                if (st_far.move_l || st_far.move_r)
                {
                    const bool far_ok_r = !st_far.move_r || tray_row_is_far(st_far.row_r);
                    const bool far_ok_l = !st_far.move_l || tray_row_is_far(st_far.row_l);
                    if (far_ok_r && far_ok_l)
                    {
                        st = st_far;
                        std::cout << "[head] 低头后已用当前外参重分配目标\n";
                    }
                    else
                    {
                        std::cout << "[head] 低头后重分配离开了远三排，不用这张。"
                                     "沿用腰进前的远排目标，并按腰进补偿 X\n";
                        if (actual > 1e-9)
                            apply_grasp_stagger_waist_comp(st, actual);
                        if (grasp_parts)
                            tray1_far_band_set(true);
                    }
                }
                else
                {
                    if (actual > 1e-9)
                    {
                        apply_grasp_stagger_waist_comp(st, actual);
                        std::cout << std::fixed << std::setprecision(4)
                                  << "[head] 低头后未分到目标，回退腰进前孔位并补偿 x "
                                  << actual << " m\n";
                    }
                    else
                        std::cerr << "[head] 低头后未分到目标，沿用低头前分配\n";
                }
            }
        }
    }

    

    const bool enable_r_hand = st.move_r;
    const bool enable_l_hand = st.move_l;

    bool stagger_r = st.move_r && head_x_needs_stagger(st.goal_last_r(0));
    bool stagger_l = st.move_l && head_x_needs_stagger(st.goal_last_l(0));

    GraspStaggerWaistState grasp_stagger;

    auto refresh_stagger_flags = [&]()
    {
        const int max_steps = std::max(1, g_move_cfg.waist.stagger_max_steps);
        if (grasp_stagger.steps_used >= max_steps)
        {
            stagger_r = false;
            stagger_l = false;
            return;
        }
        stagger_r = st.move_r && head_x_needs_stagger(st.goal_last_r(0));
        stagger_l = st.move_l && head_x_needs_stagger(st.goal_last_l(0));
    };

    bool grasped_r = false;
    bool grasped_l = false;
    bool lifted_r = false;
    bool lifted_l = false;
    bool retract_failed = false;

    // Two independent stages: a return-plan failure cannot prevent the safe lift.
    auto retract_staged = [&](bool want_r, bool want_l, bool final_pair = false) -> bool {
        t170::skills::detail::report(t170::skills::Stage::Lift,want_r,want_l);
        const bool place = tray_hole_task() == TrayHoleTask::PlaceEmpty;
        const auto &hg = g_move_cfg.head_grasp;
        const double height = place ? g_move_cfg.tray2_place.retract_lift_m : hg.lift_after_grasp_z;
        const double speed = place ? g_move_cfg.tray2_place.retract_lift_vel_m_s : hg.retract_lift_vel_m_s;
        const bool pair_holding = (right_arm_motors_locked() || holding_r || (grasped_r && !st.empty_grasp_r)) &&
                                  (holding_l || (grasped_l && !st.empty_grasp_l));
        const bool rise = !place && final_pair && allow_waist_rise &&
                          hg.rise_waist_with_lift && pair_holding;
        std::mutex clearance_mu;
        bool clear_r=!want_r, clear_l=!want_l, waist_started=false;
        int waist_rc=0, lift_r=0, lift_l=0, return_r=0, return_l=0;
        std::thread waist_worker;
        auto publish_clearance = [&](bool right, double measured_gain) {
            std::lock_guard<std::mutex> lock(clearance_mu);
            if(measured_gain>=hg.waist_lift_start_clearance_m) (right ? clear_r : clear_l)=true;
            if(!rise || !clear_r || !clear_l || waist_started || aborting(should_abort)) return;
            waist_started=true;
            waist_worker=std::thread([&] {
                try {
                    if(!sync_waist_layer3_from_encoders(waist,posup_down_3_layer,"抬手并行升腰")) {waist_rc=-5;return;}
                    // Only Z can overlap the lift. No waist X/yaw change while parts are near holes.
                    const double target=std::max(posup_down_3_layer(2),g_move_cfg.waist.layer3_home(2));
                    wrist_servo::task_event(0,"waist_rise_start","both_wrists_measured_clear");
                    waist_rc=waist_layer3_move_z_only(waist,posup_down_3_layer,target,false)?0:-5;
                    wrist_servo::task_event(0,"waist_rise_end",waist_rc==0?"complete":"failed");
                } catch(const std::exception &ex) {
                    std::cerr<<"[waist] 并行升腰异常: "<<ex.what()<<'\n';waist_rc=-5;
                }
            });
        };
        auto lift = [&](bool right,int &rc) {
            try {rc=arm_vertical_lift(right?arm_r:arm_l,height,speed,
                                     [&](double gain){publish_clearance(right,gain);});}
            catch(const std::exception &ex) {std::cerr<<"[retract] 抬升异常: "<<ex.what()<<'\n';rc=-32;}
        };
        std::thread right_lift;
        if(want_r) right_lift=std::thread([&]{lift(true,lift_r);});
        if(want_l) lift(false,lift_l);
        if(right_lift.joinable()) right_lift.join();
        if(!want_r && !want_l) publish_clearance(false,0);
        if(waist_worker.joinable()) waist_worker.join();
        t170::skills::detail::report_native(lift_r,lift_l,want_r,want_l,t170::skills::Stage::Lift);
        if(waist_rc!=0 && t170::skills::detail::active_execution) t170::skills::detail::active_execution->fail(t170::skills::Error::Motion,"waist rise failed",waist_rc);
        if(waist_started) waist_adjusted=true;
        if(lift_r==0 && want_r) lifted_r=true;
        if(lift_l==0 && want_l) lifted_l=true;
        if(lift_r!=0 || lift_l!=0 || waist_rc!=0 || aborting(should_abort)) {
            std::cerr<<"[retract] 竖直抬升失败 右="<<lift_r<<" 左="<<lift_l<<" 腰="<<waist_rc<<'\n';
            retract_failed=true;return false;
        }
        if(waist_started && on_waist_up) on_waist_up();
        if(!want_r && !want_l) return true;
        if(on_place_retract) on_place_retract(grasped_r,grasped_l);
        // Joint return can overlap chassis departure under the common limits.
        t170::skills::detail::report(t170::skills::Stage::Return,want_r,want_l);
        auto back = [&](bool right,int &rc) {
            try {
                const auto &motion=g_move_cfg.retract_motion;
                rc=arm_return_after_lift(right?arm_r:arm_l,right?motion.ready_right:motion.ready_left,
                                         {},-1,1.0,place?g_move_cfg.tray2_place.retract_return_vel_m_s:
                                             g_move_cfg.head_grasp.retract_lift_vel_m_s);
            } catch(const std::exception &ex) {std::cerr<<"[retract] 返回异常: "<<ex.what()<<'\n';rc=-32;}
        };
        std::thread right_return;
        if(want_r) right_return=std::thread([&]{back(true,return_r);});
        if(want_l) back(false,return_l);
        if(right_return.joinable()) right_return.join();
        t170::skills::detail::report_native(return_r,return_l,want_r,want_l,t170::skills::Stage::Return);
        if(auto *execution=t170::skills::detail::active_execution) {
            if(want_r && return_r==0) execution->result.hands[1].retreat_completed=true;
            if(want_l && return_l==0) execution->result.hands[0].retreat_completed=true;
        }
        if(return_r!=0 || return_l!=0) {
            std::cerr<<"[retract] 已抬离，返回失败 右="<<return_r<<" 左="<<return_l<<'\n';
            retract_failed=true;return false;
        }
        return true;
    };

    auto clear_after_place = [&](bool is_right) {
        if (!retract_staged(is_right, !is_right)) return;
        if (is_right) lifted_r = true;
        else lifted_l = true;
    };

    auto release_empty = [&]() {
        const bool er = grasped_r && st.empty_grasp_r;
        const bool el = grasped_l && st.empty_grasp_l;
        if (!er && !el)
            return;
        std::cout << "[gripper] 空抓的手已收回，张爪准备重抓"
                  << (er ? " 右" : "") << (el ? " 左" : "") << "\n";
        if (er)
            g.closeAndWait(gripper::Side::Right, 0.2, 0.2, std::chrono::milliseconds(800));
        if (el)
            g.closeAndWait(gripper::Side::Left, 0.2, 0.2, std::chrono::milliseconds(800));
    };

    auto finish_to_standby = [&](GraspToStandbyStatus if_empty) -> GraspToStandbyResult
    {
        GraspToStandbyResult r;
        r.st = st;
        r.grasped_r = grasped_r && !st.empty_grasp_r;
        r.grasped_l = grasped_l && !st.empty_grasp_l;
        r.empty_r = grasped_r && st.empty_grasp_r;
        r.empty_l = grasped_l && st.empty_grasp_l;
        r.waist_adjusted = waist_adjusted;
        r.zone_count_ok = out.zone_count_ok;
        r.zone_right = out.zone_right;
        r.zone_left = out.zone_left;
        if (retract_failed) {
            r.status=hardware_abort_requested() ? GraspToStandbyStatus::Aborted
                                               : GraspToStandbyStatus::MotionFail;
            return r;
        }
        if (!grasped_r && !grasped_l)
        {
            std::cout << (tray_hole_task() == TrayHoleTask::PlaceEmpty
                              ? "[arm] 本轮无放置，停在当前 TCP\n"
                              : "[arm] 本轮无抓取，停在当前 TCP\n");
            r.status = if_empty;
            return r;
        }

        
            log_phase_banner(tray_hole_task() == TrayHoleTask::PlaceEmpty
                                 ? "放置完成 → 先竖直抬离，再规划返回"
                                 : "抓取完成 → 竖直抬升与升腰协调，再规划到传送带准备 tcp");
            const bool need_r = grasped_r && !lifted_r;
            const bool need_l = grasped_l && !lifted_l;
            if (!retract_staged(need_r, need_l, true)) {
                r.st=st;
                r.status=hardware_abort_requested() ? GraspToStandbyStatus::Aborted
                                                   : GraspToStandbyStatus::MotionFail;
                return r;
            }
            if (tray_hole_task() != TrayHoleTask::PlaceEmpty && !hardware_abort_requested())
                release_empty();
        
        r.st = st;
        r.waist_adjusted = waist_adjusted;
        r.status = GraspToStandbyStatus::Ok;
        return r;
    };

    auto aborted_now = [&]() -> bool {
        if(st.release_failed) {
            out.status=GraspToStandbyStatus::ReleaseFail; out.st=st;
            out.grasped_r=st.released_r; out.grasped_l=st.released_l;
            out.waist_adjusted=waist_adjusted;
            std::cerr << "[tray_place] 张爪未全部确认，保留各侧状态，禁止自动重放或收手\n";
            return true;
        }
        if (!retract_failed && !aborting(should_abort))
            return false;
        out.status = retract_failed && !hardware_abort_requested()
                         ? GraspToStandbyStatus::MotionFail : GraspToStandbyStatus::Aborted;
        out.st = st;
        out.grasped_r = grasped_r && !st.empty_grasp_r;
        out.grasped_l = grasped_l && !st.empty_grasp_l;
        out.waist_adjusted = waist_adjusted;
        std::cerr << "[grasp] 退出整段抓取，保留当前夹爪状态\n";
        return true;
    };

    

    if (stagger_r && !stagger_l && st.move_l)
    {
        std::cout << "[stagger] 右手 x>" << g_move_cfg.stagger.head_x_threshold
                  << "，先执行左手\n";
        const ArmLineMoveResult head_tr_l =
            head_approach(arm_r, arm_l, st, false, true);
        if (aborted_now())
            return out;
        HandMoveState hs_l = prepare_tray_descent(st, false, enable_l_hand);
        if (aborted_now())
            return out;
        if (!hs_l.move_l || head_tr_l.ret_l != 0)
        {
            log_arm_skip_left();
            out.status = GraspToStandbyStatus::GraspNone;
            return out;
        }
        const ArmLineMoveResult grasp_tr_l =
            contact(g, arm_r, arm_l, st, hs_l);
        if (aborted_now())
            return out;
        if (grasp_tr_l.ret_l == 0)
        {
            grasped_l = true;
            clear_after_place(false);
            if (aborted_now())
                return out;
        }

        std::cout << "[stagger] 腰前进后抓右手(本轮腰进预算 "
                  << g_move_cfg.waist.stagger_max_steps << " 步)\n";
        waist_adjusted = true;
        if (!advance_waist_stagger_side(waist, posup_down_3_layer, true, st, grasp_stagger))
        {
            if (aborted_now())
                return out;
            std::cout << "[stagger] 腰前进后右手仍不可用，已抓左手，夹后抬升停在当前 TCP\n";
            return finish_to_standby(GraspToStandbyStatus::GraspNone);
        }
        if (aborted_now())
            return out;
        refresh_stagger_flags();

        if (!st.move_r)
        {
            log_arm_skip_right();
            return finish_to_standby(GraspToStandbyStatus::GraspNone);
        }

        std::cout << "[stagger] 执行右手（左手已抓，goal_last_l 已保留）\n";
        const ArmLineMoveResult head_tr_r =
            head_approach(arm_r, arm_l, st, true, false);
        if (aborted_now())
            return out;
        HandMoveState hs_r = prepare_tray_descent(st, true, false);
        if (aborted_now())
            return out;
        if (hs_r.move_r && head_tr_r.ret_r == 0)
        {
            const ArmLineMoveResult grasp_tr_r =
                contact(g, arm_r, arm_l, st, hs_r);
            if (aborted_now())
                return out;
            if (grasp_tr_r.ret_r == 0)
            {
                grasped_r = true;
            clear_after_place(true);
                if (aborted_now())
                    return out;
            }
        }
        else
        {
            if (head_tr_r.ret_r != 0 || !hs_r.move_r)
                log_arm_skip_right();
        }
        if (aborted_now())
            return out;
        return finish_to_standby(GraspToStandbyStatus::GraspNone);
    }

    if (stagger_l && !stagger_r && st.move_r)
    {
        std::cout << "[stagger] 左手 x>" << g_move_cfg.stagger.head_x_threshold
                  << "，先执行右手\n";
        const ArmLineMoveResult head_tr_r =
            head_approach(arm_r, arm_l, st, true, false);
        if (aborted_now())
            return out;
        HandMoveState hs_r = prepare_tray_descent(st, enable_r_hand, false);
        if (aborted_now())
            return out;
        if (!hs_r.move_r || head_tr_r.ret_r != 0)
        {
            log_arm_skip_right();
            out.status = GraspToStandbyStatus::GraspNone;
            return out;
        }
        const ArmLineMoveResult grasp_tr_r =
            contact(g, arm_r, arm_l, st, hs_r);
        if (aborted_now())
            return out;
        if (grasp_tr_r.ret_r != 0)
        {
            out.status = GraspToStandbyStatus::GraspNone;
            return out;
        }
        grasped_r = true;
            clear_after_place(true);
        if (aborted_now())
            return out;

        std::cout << "[stagger] 腰前进后抓左手(本轮腰进预算 "
                  << g_move_cfg.waist.stagger_max_steps << " 步)\n";
        waist_adjusted = true;
        if (!advance_waist_stagger_side(waist, posup_down_3_layer, false, st, grasp_stagger))
        {
            if (aborted_now())
                return out;
            std::cout << "[stagger] 腰前进后左手仍不可用，已抓右手，夹后抬升停在当前 TCP\n";
            return finish_to_standby(GraspToStandbyStatus::GraspNone);
        }
        if (aborted_now())
            return out;
        refresh_stagger_flags();

        if (!st.move_l)
        {
            log_arm_skip_left();
            return finish_to_standby(GraspToStandbyStatus::GraspNone);
        }

        std::cout << "[stagger] 执行左手（右手已抓，goal_last_r 已保留）\n";
        const ArmLineMoveResult head_tr_l =
            head_approach(arm_r, arm_l, st, false, true);
        if (aborted_now())
            return out;
        HandMoveState hs_l = prepare_tray_descent(st, false, true);
        if (aborted_now())
            return out;
        if (hs_l.move_l && head_tr_l.ret_l == 0)
        {
            const ArmLineMoveResult grasp_tr_l =
                contact(g, arm_r, arm_l, st, hs_l);
            if (aborted_now())
                return out;
            if (grasp_tr_l.ret_l == 0)
            {
                grasped_l = true;
                clear_after_place(false);
                if (aborted_now())
                    return out;
            }
        }
        else
        {
            if (head_tr_l.ret_l != 0 || !hs_l.move_l)
                log_arm_skip_left();
        }
        if (aborted_now())
            return out;
        return finish_to_standby(GraspToStandbyStatus::GraspNone);
    }

    if (stagger_r && stagger_l)
    {
        std::cout << "[stagger] 双手 x>" << g_move_cfg.stagger.head_x_threshold << "，腰前进\n";
        waist_adjusted = true;
        if (!advance_waist_stagger_dual_hands(waist, posup_down_3_layer, st, grasp_stagger))
        {
            if (aborted_now())
                return out;
            out.status = GraspToStandbyStatus::GraspNone;
            out.waist_adjusted = waist_adjusted;
            return out;
        }
        if (aborted_now())
            return out;
        refresh_stagger_flags();
    }

    if (stagger_r && !stagger_l && !st.move_l && st.move_r)
    {
        std::cout << "[stagger] 仅右手有效且 x>" << g_move_cfg.stagger.head_x_threshold
                  << "，腰前进后执行右手\n";
        waist_adjusted = true;
        if (!advance_waist_stagger_side(waist, posup_down_3_layer, true, st, grasp_stagger))
        {
            if (aborted_now())
                return out;
            out.status = GraspToStandbyStatus::GraspNone;
            out.waist_adjusted = waist_adjusted;
            return out;
        }
        if (aborted_now())
            return out;
        refresh_stagger_flags();
        st.move_l = false;
    }
    else if (stagger_l && !stagger_r && !st.move_r && st.move_l)
    {
        std::cout << "[stagger] 仅左手有效且 x>" << g_move_cfg.stagger.head_x_threshold
                  << "，腰前进后执行左手\n";
        waist_adjusted = true;
        if (!advance_waist_stagger_side(waist, posup_down_3_layer, false, st, grasp_stagger))
        {
            if (aborted_now())
                return out;
            out.status = GraspToStandbyStatus::GraspNone;
            out.waist_adjusted = waist_adjusted;
            return out;
        }
        if (aborted_now())
            return out;
        refresh_stagger_flags();
        st.move_r = false;
    }

    if (st.move_r && st.move_l)
    {
        const int cr = (st.col_r >= 1) ? st.col_r : tray_column_index_from_y(st.goal_last_r(1));
        const int cl = (st.col_l >= 1) ? st.col_l : tray_column_index_from_y(st.goal_last_l(1));
        std::cout << "[col] 本轮配对 右列=" << cr << " 左列=" << cl
                  << " 差=" << (cl - cr)
                  << " 同时门槛=" << g_move_cfg.grasp_zone.min_simultaneous_col_delta
                  << " (最小对 1-4/2-5/3-6)\n";
        (void)dual_grasp_targets_too_close(st);
    }

    if (head_grasp_simultaneous(st))
    {
        std::cout << "[head] 左右列分区均有目标且列间隔足够，双手同时抓取\n";
        const ArmLineMoveResult head_tr =
            head_approach(arm_r, arm_l, st, st.move_r, st.move_l);
        if (aborted_now())
            return out;

        HandMoveState hs = prepare_tray_descent(st, enable_r_hand, enable_l_hand);

        if (aborted_now())
            return out;

        hs.move_r = hs.move_r && enable_r_hand && (!st.move_r || head_tr.ret_r == 0);
        hs.move_l = hs.move_l && enable_l_hand && (!st.move_l || head_tr.ret_l == 0);
        if (!hs.move_r && enable_r_hand)
            log_arm_skip_right();
        if (!hs.move_l && enable_l_hand)
            log_arm_skip_left();
        if (!hs.move_r && !hs.move_l)
        {
            out.status = GraspToStandbyStatus::GraspNone;
            out.waist_adjusted = waist_adjusted;
            return out;
        }

        const ArmLineMoveResult grasp_tr =
            contact(g, arm_r, arm_l, st, hs);
        if (aborted_now())
            return out;
        grasped_r = hs.move_r && grasp_tr.ret_r == 0;
        grasped_l = hs.move_l && grasp_tr.ret_l == 0;
    }
    else
    {
        std::cout << "[head] 列间隔不足或单侧无目标，依次：右手 TCP 抓取→左手 TCP 抓取（不回 standby）\n";

        if (enable_r_hand && st.move_r)
        {
            const ArmLineMoveResult head_tr_r =
                head_approach(arm_r, arm_l, st, true, false);
            if (aborted_now())
                return out;
            HandMoveState hs_r = prepare_tray_descent(st, true, false);
            if (aborted_now())
                return out;
            if (hs_r.move_r && head_tr_r.ret_r == 0)
            {
                const ArmLineMoveResult grasp_tr_r =
                    contact(g, arm_r, arm_l, st, hs_r);
                if (aborted_now())
                    return out;
                if (grasp_tr_r.ret_r == 0)
                {
                    grasped_r = true;
            clear_after_place(true);
                    if (aborted_now())
                        return out;
                }
            }
            else
            {
                if (head_tr_r.ret_r != 0 || !hs_r.move_r)
                    log_arm_skip_right();
            }
        }

        if (enable_l_hand && st.move_l)
        {
            const ArmLineMoveResult head_tr_l =
                head_approach(arm_r, arm_l, st, false, true);
            if (aborted_now())
                return out;
            HandMoveState hs_l = prepare_tray_descent(st, false, true);
            if (aborted_now())
                return out;
            if (hs_l.move_l && head_tr_l.ret_l == 0)
            {
                const ArmLineMoveResult grasp_tr_l =
                    contact(g, arm_r, arm_l, st, hs_l);
                if (aborted_now())
                    return out;
                if (grasp_tr_l.ret_l == 0)
                {
                    grasped_l = true;
                    clear_after_place(false);
                    if (aborted_now())
                        return out;
                }
            }
            else
            {
                if (head_tr_l.ret_l != 0 || !hs_l.move_l)
                    log_arm_skip_left();
            }
        }

        if (!grasped_r && !grasped_l)
        {
            out.status = GraspToStandbyStatus::GraspNone;
            out.waist_adjusted = waist_adjusted;
            return out;
        }
    }

    if (aborted_now())
        return out;
    return finish_to_standby(GraspToStandbyStatus::GraspNone);
}

} // namespace move_box
