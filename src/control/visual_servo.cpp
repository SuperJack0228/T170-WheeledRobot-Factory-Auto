#include "t170/control/visual_servo.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>

namespace wrist_servo {


const ImageProfile &profile_for(const Config &c, int hand, int cls) {
    return c.profiles.at((cls == 1 ? 2 : 0) + (hand == 1 ? 1 : 0));
}

bool validate_config(const Config &c, std::string &error) {
    const auto &p=c.tray_place;
    if(!std::isfinite(p.observe_timeout_s) || p.observe_timeout_s<=0 || p.observe_timeout_s>=c.task_timeout_s ||
       !std::isfinite(p.affine_min_scale) || !std::isfinite(p.affine_max_scale) ||
       p.affine_min_scale<.4 || p.affine_max_scale>2 || p.affine_min_scale>=1 || p.affine_max_scale<=1 ||
       !std::isfinite(p.affine_max_rotation_rad) || p.affine_max_rotation_rad<=0 || p.affine_max_rotation_rad>.8 ||
       !std::isfinite(p.max_extrapolation_pitches) || p.max_extrapolation_pitches<=0 || p.max_extrapolation_pitches>4) {
        error="invalid tray observation/affine configuration";return false;
    }
    if(p.board_config.empty() || !std::isfinite(p.association_gate_m) || p.association_gate_m<=0 ||
       !std::isfinite(p.reprojection_gate_px) || p.reprojection_gate_px<=0 ||
       !std::isfinite(p.circle_residual_m) || p.circle_residual_m<=0 ||
       !std::isfinite(p.max_plane_update_m) || p.max_plane_update_m<=0 || p.max_plane_update_m>.05 ||
       p.min_neighbors<2 || p.min_neighbors>12 || !std::isfinite(p.rectified_pixels_per_m) ||
       p.rectified_pixels_per_m<500 || p.rectified_pixels_per_m>4000) {
        error="invalid tray placement vision configuration";return false;
    }
    if(!std::isfinite(p.rim_min_radius_ratio) || !std::isfinite(p.rim_max_radius_ratio) ||
       p.rim_min_radius_ratio<.3 || p.rim_max_radius_ratio>2 ||
       p.rim_min_radius_ratio>=p.rim_max_radius_ratio || p.min_coverage_bins<10 || p.min_coverage_bins>16) {
        error="invalid tray rim geometry";return false;
    }
    if(!std::isfinite(p.global_search_m) || p.global_search_m<=p.association_gate_m || p.global_search_m>.10 ||
       !std::isfinite(p.global_match_gate_m) || p.global_match_gate_m<=0 || p.global_match_gate_m>.015 ||
       !std::isfinite(p.global_ambiguity_margin) || p.global_ambiguity_margin<=0 ||
       p.global_max_hypotheses<100 || p.global_max_hypotheses>10000 || p.reacquire_after_frames<1 || p.reacquire_after_frames>10 ||
       p.partial_min_bins<6 || p.partial_min_bins>p.min_coverage_bins || p.single_neighbor_max_frames<0 || p.single_neighbor_max_frames>8 ||
       p.partial_acquire_min_neighbors<4 || p.partial_acquire_min_neighbors>12 ||
       p.partial_acquire_confirm_frames<2 || p.partial_acquire_confirm_frames>8 ||
       !std::isfinite(p.partial_acquire_stability_m) || p.partial_acquire_stability_m<=0 ||
       p.partial_acquire_stability_m>.010 ||
       !std::isfinite(p.single_neighbor_step_m) || p.single_neighbor_step_m<=0 || p.single_neighbor_step_m>.010 ||
       !std::isfinite(p.single_neighbor_budget_m) || p.single_neighbor_budget_m<p.single_neighbor_step_m || p.single_neighbor_budget_m>.020 ||
       !std::isfinite(p.single_neighbor_max_age_s) || p.single_neighbor_max_age_s<=0 || p.single_neighbor_max_age_s>1 ||
       !std::isfinite(p.observe_recovery_after_s) || p.observe_recovery_after_s<=0 || p.observe_recovery_after_s>=p.observe_timeout_s ||
       !std::isfinite(p.observe_recovery_lift_m) || p.observe_recovery_lift_m<0 || p.observe_recovery_lift_m>.030 ||
       !std::isfinite(p.observe_recovery_speed_m_s) || p.observe_recovery_speed_m_s<=0 || p.observe_recovery_speed_m_s>.04 ||
       !std::isfinite(p.observation_age_s) || p.observation_age_s<=c.max_clock_uncertainty_s || p.observation_age_s>=p.observe_timeout_s ||
       !std::isfinite(p.debug_image_period_s) || p.debug_image_period_s<.1) {
        error="invalid tray acquisition/recovery configuration";return false;
    }
    if(!std::isfinite(p.target_hold_s) || p.target_hold_s<p.observation_age_s || p.target_hold_s>2.0 ||
       !std::isfinite(p.alignment_extension_s) || p.alignment_extension_s<0 || p.alignment_extension_s>4 ||
       p.observe_timeout_s+p.alignment_extension_s>=c.task_timeout_s ||
       !std::isfinite(p.confirm_stable_s) || p.confirm_stable_s<.02 || p.confirm_stable_s>.5 ||
       p.tracking_max_neighbors<4 || p.tracking_max_neighbors>10 || p.tracking_max_neighbors<p.min_neighbors ||
       p.tracking_scan_limit<p.tracking_max_neighbors || p.tracking_scan_limit>24) {
        error="invalid tray tracking/static-goal time budgets";return false;
    }
    auto positive = [&](double x, const char *name) {
        if (!std::isfinite(x) || x <= 0) { error = std::string(name) + " must be finite and positive"; return false; }
        return true;
    };
    for (const auto &[x, name] : std::vector<std::pair<double, const char *>>{
        {c.period_s,"period_s"},{c.kp,"kp"},{c.max_xy_speed_m_s,"max_xy_speed_m_s"},
        {c.max_xy_accel_m_s2,"max_xy_accel_m_s2"},{c.max_z_accel_m_s2,"max_z_accel_m_s2"},
        {c.xy_tolerance_m,"xy_tolerance_m"},{c.settle_speed_m_s,"settle_speed_m_s"},
        {c.z_tolerance_m,"z_tolerance_m"},{c.commit_speed_m_s,"commit_speed_m_s"},
        {c.commit_timeout_s,"commit_timeout_s"},
        {c.freeze_height_m,"freeze_height_m"},{c.grasp_height_margin_m,"grasp_height_margin_m"},
        {c.grasp_z_accept_above_m,"grasp_z_accept_above_m"},{c.grasp_xy_accept_m,"grasp_xy_accept_m"},
        {c.grasp_relax_after_s,"grasp_relax_after_s"},{c.finish_speed_m_s,"finish_speed_m_s"},
        {c.finish_stable_s,"finish_stable_s"},{c.alignment_time_margin_s,"alignment_time_margin_s"},
        {c.grasp_z_feedback_tolerance_m,"grasp_z_feedback_tolerance_m"},
        {c.place_xy_accept_m,"place_xy_accept_m"},{c.place_lock_height_m,"place_lock_height_m"},
        {c.place_visibility_floor_m,"place_visibility_floor_m"},{c.place_goal_stability_m,"place_goal_stability_m"},
        {c.place_finish_speed_m_s,"place_finish_speed_m_s"},{c.place_height_margin_m,"place_height_margin_m"},
        {c.place_z_accept_above_m,"place_z_accept_above_m"},
        {c.acquire_descent_m,"acquire_descent_m"},{c.handoff_distance_m,"handoff_distance_m"},
        {c.handoff_speed_m_s,"handoff_speed_m_s"},{c.hard_reference_lead_m,"hard_reference_lead_m"},
        {c.following_timeout_s,"following_timeout_s"},
        {c.max_correction_m,"max_correction_m"},{c.innovation_gate_m,"innovation_gate_m"},
        {c.max_observation_age_s,"max_observation_age_s"},{c.max_clock_uncertainty_s,"max_clock_uncertainty_s"},
        {c.feedback_age_budget_s,"feedback_age_budget_s"},
        {c.loss_timeout_s,"loss_timeout_s"},{c.task_timeout_s,"task_timeout_s"},
        {c.max_tick_gap_s,"max_tick_gap_s"},{c.max_state_gap_s,"max_state_gap_s"},
        {c.max_reference_lead_m,"max_reference_lead_m"},{c.max_joint_lead_rad,"max_joint_lead_rad"},
        {c.max_joint_excursion_rad,"max_joint_excursion_rad"},{c.max_joint_speed_rad_s,"max_joint_speed_rad_s"},{c.max_joint_accel_rad_s2,"max_joint_accel_rad_s2"},
        {c.max_orientation_error_rad,"max_orientation_error_rad"},
        {c.solver_position_tolerance_m,"solver_position_tolerance_m"},
        {c.solver_rotation_tolerance_rad,"solver_rotation_tolerance_rad"},
        {c.acquire_radius_px,"acquire_radius_px"},{c.track_radius_px,"track_radius_px"},
        {c.pair_clearance_m,"pair_clearance_m"},{c.log_period_s,"log_period_s"}}) {
        if (!positive(x, name)) return false;
    }
    if (!std::isfinite(c.kd) || c.kd < 0 || !std::isfinite(c.brake_delay_s) || c.brake_delay_s < 0 ||
        !std::isfinite(c.model_uncertainty_m) || c.model_uncertainty_m < 0 ||
        !std::isfinite(c.commit_height_m) || c.commit_height_m < 0 ||
        !(c.goal_filter_alpha > 0 && c.goal_filter_alpha <= 1) ||
        !(c.min_confidence > 0 && c.min_confidence <= 1) ||
        !(c.belt_min_confidence > 0 && c.belt_min_confidence <= 1) ||
        c.period_s > c.max_tick_gap_s || c.max_observation_age_s >= c.loss_timeout_s ||
        c.task_timeout_s <= c.loss_timeout_s || c.stable_frames < 2 || c.max_solver_failures < 1 ||
        c.grasp_xy_accept_m < c.xy_tolerance_m || c.freeze_height_m <= c.commit_height_m ||
        c.commit_height_m <= c.grasp_height_margin_m + c.z_tolerance_m ||
        c.grasp_height_margin_m <= c.solver_position_tolerance_m ||
        c.grasp_z_accept_above_m < c.grasp_height_margin_m + c.z_tolerance_m ||
        c.hard_reference_lead_m <= c.max_reference_lead_m ||
        c.model_uncertainty_m >= 0.5*c.xy_tolerance_m) {
        error = "invalid controller limits, gains or time budgets"; return false;
    }
    if(c.place_lock_frames<2 || c.place_lock_frames>20 || c.place_xy_accept_m<c.xy_tolerance_m ||
       c.place_xy_accept_m>.008 || c.place_visibility_floor_m<=c.commit_height_m ||
       c.place_lock_height_m<=c.place_visibility_floor_m ||
       c.place_z_accept_above_m<c.place_height_margin_m || c.grasp_z_feedback_tolerance_m>c.grasp_height_margin_m) {
        error="invalid placement lock/terminal envelope";return false;
    }
    for (const auto &p : c.profiles) {
        if ((p.mode != "geometry" && p.mode != "table") || !p.reference_px.allFinite() ||
            !std::isfinite(p.reference_roll_rad) || !std::isfinite(p.reference_pitch_rad) ||
            !std::isfinite(p.reference_tcp_above_plane_m) ||
            !std::isfinite(p.reference_height_m) || !std::isfinite(p.feature_z_offset_m) ||
            !positive(p.min_depth_m,"min_depth_m") || !positive(p.max_depth_m,"max_depth_m") ||
            p.min_depth_m >= p.max_depth_m) { error = "invalid image profile"; return false; }
        if (p.mode == "table" && p.knots.empty()) { error = "table profile requires measured knots"; return false; }
        double previous = -std::numeric_limits<double>::infinity();
        for (const auto &k : p.knots) {
            if (!std::isfinite(k.height_m) || k.height_m <= previous ||
                !k.reference_px.allFinite() || !k.image_jacobian.allFinite()) {
                error = "profile knots must be finite and strictly increasing"; return false;
            }
            Eigen::JacobiSVD<Mat2> svd(k.image_jacobian);
            if (svd.singularValues()(1) < 1 || svd.singularValues()(0) / svd.singularValues()(1) > 30) {
                error = "singular or ill-conditioned profile knot"; return false;
            }
            previous = k.height_m;
        }
    }
    error.clear(); return true;
}

void StateHistory::push(const State &s) {
    if (!std::isfinite(s.time_s) || !s.position.allFinite() || !s.joints.allFinite()) return;
    if (!samples_.empty() && s.time_s <= samples_.back().time_s) return;
    samples_.push_back(s);
    while (samples_.size() > 600 || (!samples_.empty() && s.time_s - samples_.front().time_s > 3.0))
        samples_.pop_front();
}

bool StateHistory::interpolate(double t, double max_gap, State &s) const {
    if (samples_.empty() || !std::isfinite(t) || t < samples_.front().time_s || t > samples_.back().time_s)
        return false; // never silently extrapolate a commanded state
    auto hi = std::lower_bound(samples_.begin(), samples_.end(), t,
                              [](const State &a, double time) { return a.time_s < time; });
    if (hi == samples_.end()) return false;
    if (hi->time_s == t) { s = *hi; return true; }
    if (hi == samples_.begin()) return false;
    const auto lo = std::prev(hi);
    const double gap = hi->time_s - lo->time_s;
    if (!(gap > 0) || gap > max_gap) return false;
    const double u = (t - lo->time_s) / gap;
    s = *lo; s.time_s = t;
    s.sampling_uncertainty_s=std::max(lo->sampling_uncertainty_s,hi->sampling_uncertainty_s);
    s.position = lo->position + u * (hi->position - lo->position);
    s.velocity = lo->velocity + u * (hi->velocity - lo->velocity);
    s.joints = lo->joints + u * (hi->joints - lo->joints);
    s.rotation = Eigen::Quaterniond(lo->rotation).slerp(u, Eigen::Quaterniond(hi->rotation)).toRotationMatrix();
    return true;
}

Mapping map_observation(const ImageProfile &p, const PixelObservation &o, const State &s,
                        double final_z, const Vec3 &origin, const Eigen::Matrix3d &R) {
    Mapping m;
    const double h = s.position.z() - final_z;
    const double reference_height = p.plane_relative_reference ?
        p.reference_tcp_above_plane_m + p.feature_z_offset_m : p.reference_height_m;
    if (!o.pixel.allFinite() || !std::isfinite(h)) { m.reason = "nonfinite_pixel_or_height"; return m; }
    if (p.mode == "table") {
        if (p.knots.empty() || h < p.knots.front().height_m || h > p.knots.back().height_m) {
            m.reason = "height_outside_profile"; return m;
        }
        auto hi = std::lower_bound(p.knots.begin(), p.knots.end(), h,
                                  [](const MapKnot &k, double height) { return k.height_m < height; });
        if (hi == p.knots.begin() || hi->height_m == h) {
            m.reference_px = hi->reference_px; m.jacobian = hi->image_jacobian;
        } else {
            const auto lo = std::prev(hi);
            const double u = (h - lo->height_m) / (hi->height_m - lo->height_m);
            m.reference_px = lo->reference_px + u * (hi->reference_px - lo->reference_px);
            m.jacobian = lo->image_jacobian + u * (hi->image_jacobian - lo->image_jacobian);
        }
    } else {
        if (!(o.fx > 1 && o.fy > 1) || !origin.allFinite() || !R.allFinite()) {
            m.reason = "invalid_camera_geometry"; return m;
        }
        const double xn0 = (p.reference_px.x() - o.cx) / o.fx;
        const double yn0 = (p.reference_px.y() - o.cy) / o.fy;
        const Vec3 ray0(xn0, yn0, 1);
        const double origin_at_reference_z = origin.z() - (h - reference_height);
        const double denominator0 = (R * ray0).z();
        const double feature_z = final_z + p.feature_z_offset_m;
        if (std::abs(denominator0) < 0.15) { m.reason = "reference_ray_parallel_to_plane"; return m; }
        const double reference_depth = (feature_z - origin_at_reference_z) / denominator0;
        const Vec3 desired = reference_depth * ray0 - R.transpose() * Vec3(0, 0, h - reference_height);
        if (!(reference_depth >= p.min_depth_m && reference_depth <= p.max_depth_m) ||
            !(desired.z() >= p.min_depth_m && desired.z() <= p.max_depth_m)) {
            m.reason = "reference_depth_outside_range"; return m;
        }
        m.reference_px << o.cx + o.fx * desired.x() / desired.z(),
                          o.cy + o.fy * desired.y() / desired.z();
        const double xn = (o.pixel.x() - o.cx) / o.fx;
        const double yn = (o.pixel.y() - o.cy) / o.fy;
        const double denominator = (R * Vec3(xn, yn, 1)).z();
        if (std::abs(denominator) < 0.15) { m.reason = "observed_ray_parallel_to_plane"; return m; }
        m.depth_m = (feature_z - origin.z()) / denominator;
        if (!(m.depth_m >= p.min_depth_m && m.depth_m <= p.max_depth_m)) {
            m.reason = "feature_depth_outside_range"; return m; // no invented 4cm floor
        }
        for (int j = 0; j < 2; ++j) {
            m.jacobian(0,j) = -o.fx / m.depth_m * (R(j,0) - xn * R(j,2));
            m.jacobian(1,j) = -o.fy / m.depth_m * (R(j,1) - yn * R(j,2));
        }
    }
    if (!m.jacobian.allFinite() || !m.reference_px.allFinite()) { m.reason = "nonfinite_map"; return m; }
    if(o.width>0 && o.height>0 && (m.reference_px.x()<0 || m.reference_px.y()<0 ||
       m.reference_px.x()>=o.width || m.reference_px.y()>=o.height)) {
        m.reason="desired_feature_outside_image"; return m;
    }
    Eigen::JacobiSVD<Mat2> svd(m.jacobian, Eigen::ComputeFullU | Eigen::ComputeFullV);
    const auto singular = svd.singularValues();
    m.condition = singular(1) > 0 ? singular(0) / singular(1) : INFINITY;
    if (singular(1) < 1 || m.condition > 30) { m.reason = "ill_conditioned_map"; return m; }
    m.error_px = o.pixel - m.reference_px;
    m.remaining_m = -svd.solve(m.error_px);
    m.valid = m.remaining_m.allFinite();
    m.reason = m.valid ? "ok" : "nonfinite_correction";
    return m;
}



double braking_speed(double d, double a, double delay) {
    if (!(d > 0 && a > 0 && delay >= 0)) return 0;
    // Algebraically equivalent to sqrt((a*t)^2+2*a*d)-a*t; avoids cancellation.
    return 2 * a * d / (std::sqrt(a*a*delay*delay + 2*a*d) + a*delay);
}

void Controller::reset(const Config &c, const State &s, double z, double speed,
                       const Vec2 &nominal_xy, bool grasp, bool observe_at_B, bool latch_after_samples) {
    cfg_ = c; initial_xy_ = nominal_xy; goal_xy_ = nominal_xy;
    reference_=s.position; grasp_=grasp; relaxed_grasp_=false; continue_without_vision_=false;
    latch_goal_=latch_after_samples && grasp && !observe_at_B; goal_latched_=false; belt_samples_=0;
    belt_close_since_=-1;
    acquire_floor_z_=std::max(z+c.commit_height_m,s.position.z()-c.acquire_descent_m);
    precision_floor_since_=finish_since_=-1; close_confirmations_=0;
    velocity_ = s.velocity.head<2>(); vz_ = s.velocity.z();
    start_time_ = s.time_s; final_z_ = z; descent_speed_ = speed;
    have_goal_ = false; last_capture_ = -1; last_frame_ = 0; confirmations_ = 0;
    stable_goal_frames_=0;
    staged_place_=!grasp && observe_at_B;
    observation_recovery_=false;
    view_bad_since_=view_status_s_=place_stable_since_=-1;
    place_deadline_s_=s.time_s+c.tray_place.observe_timeout_s;
    progress_error_=1e9;last_progress_s_=-1;alignment_extended_=false;
    observe_z_=s.position.z();
    virtual_place_=staged_place_;
    commit_start_=-1;
    phase_ = Phase::Acquiring; failure_.clear();
}

bool Controller::observe(const PixelObservation &o, const State &s, const Mapping &m,
                         double now, std::string &reason) {
    if (phase_ == Phase::Commit || phase_ == Phase::Settling || phase_ == Phase::Done || phase_ == Phase::Failed) { reason = "session_not_accepting"; return false; }
    if (goal_latched_) { reason = "goal_latched"; return false; }
    if(staged_place_ && !o.virtual_target) {reason="place_requires_neighbor_target";return false;}
    if (!m.valid) { reason = m.reason; return false; }
    if (o.frame <= last_frame_ || o.capture_s <= last_capture_) { reason = "duplicate_or_out_of_order"; return false; }
    if (!std::isfinite(o.capture_s) || !std::isfinite(o.clock_uncertainty_s) ||
        o.clock_uncertainty_s < 0 || o.clock_uncertainty_s > cfg_.max_clock_uncertainty_s ||
        now < o.capture_s || now - o.capture_s + o.clock_uncertainty_s >
            (staged_place_ ? cfg_.tray_place.observation_age_s : cfg_.max_observation_age_s)) {
        reason = "stale_or_uncertain_timestamp"; return false;
    }
    if (!std::isfinite(o.confidence) || o.confidence < cfg_.min_confidence) { reason = "low_confidence"; return false; }
    const Vec2 candidate = s.position.head<2>() + m.remaining_m;
    if (!candidate.allFinite() || (candidate - initial_xy_).norm() > cfg_.max_correction_m) {
        reason = "outside_correction_envelope"; return false;
    }
    if (have_goal_ && (candidate - goal_xy_).norm() > cfg_.innovation_gate_m) {
        reason = "goal_innovation_rejected"; return false;
    }
    const double age_limit=staged_place_?cfg_.tray_place.target_hold_s:cfg_.max_observation_age_s;
    if(have_goal_ && o.capture_s-last_capture_>age_limit) {
        confirmations_=0; close_confirmations_=0; stable_goal_frames_=0;
    }
    if(!have_goal_ || m.remaining_m.norm()<progress_error_-.001) {
        last_progress_s_=now;
    }
    progress_error_=m.remaining_m.norm();
    if(staged_place_) tray_view_status(now,false);
    const bool stable=!have_goal_ || (candidate-goal_xy_).norm()<=cfg_.place_goal_stability_m;
    stable_goal_frames_=stable ? stable_goal_frames_+1 : 0;
    virtual_place_=!grasp_ && o.virtual_target;
    goal_xy_ = have_goal_ ? Vec2(goal_xy_ + cfg_.goal_filter_alpha * (candidate - goal_xy_)) : candidate;
    have_goal_ = true; last_capture_ = o.capture_s; last_frame_ = o.frame;
    if(latch_goal_ && ++belt_samples_>=10) goal_latched_=true;
    last_clock_uncertainty_ = o.clock_uncertainty_s;
    // Visual evidence is independent of noisy finite-difference motor speed.
    const double hysteresis=1.5*cfg_.xy_tolerance_m;
    if(m.remaining_m.norm()<=cfg_.xy_tolerance_m) ++confirmations_;
    else if(m.remaining_m.norm()>hysteresis) confirmations_=0;
    const double accept=grasp_?cfg_.grasp_xy_accept_m:(virtual_place_?cfg_.place_xy_accept_m:cfg_.xy_tolerance_m);
    close_confirmations_=m.remaining_m.norm()<=accept?close_confirmations_+1:0;
    reason = "accepted"; return true;
}

void Controller::tray_view_status(double completed_s,bool insufficient_view) {
    if(!staged_place_ || !std::isfinite(completed_s) || completed_s<view_status_s_) return;
    view_status_s_=completed_s;
    if(!insufficient_view) view_bad_since_=-1;
    else if(view_bad_since_<0) view_bad_since_=completed_s;
}

void Controller::fail(const std::string &reason) {
    if(phase_==Phase::Failed) return; // retain the initiating fault, not subsequent peer/timeout symptoms
    phase_ = Phase::Failed; failure_ = reason;
}

Output Controller::tick(const State &s, double dt) {
    Output out; out.age_s=goal_latched_?0.0:(have_goal_?s.time_s-last_capture_:-1);
    out.confirmations=confirmations_;
    if(!std::isfinite(dt) || dt<=0 || dt>cfg_.max_tick_gap_s ||
       !s.position.allFinite() || !s.velocity.allFinite()) fail("invalid_state_or_tick_gap");
    if(s.time_s-start_time_>cfg_.task_timeout_s) fail("task_timeout");
    const bool frozen=phase_==Phase::Commit || phase_==Phase::Settling;
    if(staged_place_ && !frozen && phase_!=Phase::Failed && phase_!=Phase::Done &&
       !observation_recovery_ && cfg_.tray_place.observe_recovery_lift_m>0 &&
       view_bad_since_>=0 && view_status_s_<=s.time_s &&
       s.time_s-view_status_s_<=cfg_.tray_place.target_hold_s &&
       s.time_s-view_bad_since_>=cfg_.tray_place.observe_recovery_after_s) {
        observation_recovery_=true;
        observe_z_+=cfg_.tray_place.observe_recovery_lift_m;
        // A lost, uncommitted target is not authorization to continue XY motion.
        goal_xy_=reference_.head<2>();have_goal_=false;
        confirmations_=close_confirmations_=stable_goal_frames_=0;
    }
    if(frozen && s.time_s-commit_start_>cfg_.commit_timeout_s) fail("commit_timeout");
    const double vision_budget=staged_place_?cfg_.tray_place.observe_timeout_s+cfg_.tray_place.alignment_extension_s:cfg_.loss_timeout_s;
    if(staged_place_ && !frozen && phase_!=Phase::Done && phase_!=Phase::Failed && s.time_s>place_deadline_s_) {
        const bool recent=have_goal_ && s.time_s-last_capture_+last_clock_uncertainty_<=cfg_.tray_place.target_hold_s;
        const bool near=have_goal_ && (goal_xy_-s.position.head<2>()).norm()<=2*cfg_.place_xy_accept_m;
        const bool progressing=last_progress_s_>=0 && s.time_s-last_progress_s_<=cfg_.tray_place.target_hold_s;
        if(!alignment_extended_ && recent && near && (progressing || close_confirmations_>0) &&
           cfg_.tray_place.alignment_extension_s>0) {
            place_deadline_s_+=cfg_.tray_place.alignment_extension_s;alignment_extended_=true;
        }
        if(s.time_s>place_deadline_s_) fail("place_B_alignment_timeout");
    }
    if(!goal_latched_ && !frozen && phase_!=Phase::Done && phase_!=Phase::Failed &&
       s.time_s-(have_goal_?last_capture_:start_time_)>vision_budget) {
        if(latch_goal_ && have_goal_) goal_latched_=true;
        else fail(have_goal_?"target_lost_timeout":"no_valid_observation_timeout");
    }
    if(goal_latched_) out.age_s=0;
    // The nominal visual feature plane remains C. This is only a motion clearance.
    const double stop_z=final_z_+(grasp_?cfg_.grasp_height_margin_m:(virtual_place_?cfg_.place_height_margin_m:0.0));
    const double finish_speed=grasp_?cfg_.finish_speed_m_s:(virtual_place_?cfg_.place_finish_speed_m_s:cfg_.settle_speed_m_s);
    const double accept=grasp_?cfg_.grasp_xy_accept_m:(virtual_place_?cfg_.place_xy_accept_m:cfg_.xy_tolerance_m);
    const double below_tolerance=grasp_?cfg_.grasp_z_feedback_tolerance_m:cfg_.z_tolerance_m;
    out.finish_xy_tolerance_m=accept;
    out.remaining_m=goal_xy_-s.position.head<2>();
    const double distance=out.remaining_m.norm();
    if(goal_latched_) {
        if(distance<=cfg_.xy_tolerance_m) confirmations_=std::max(confirmations_,cfg_.stable_frames);
        else if(distance>1.5*cfg_.xy_tolerance_m) confirmations_=0;
        if(distance<=(grasp_?cfg_.grasp_xy_accept_m:cfg_.xy_tolerance_m))
            close_confirmations_=std::max(close_confirmations_,cfg_.stable_frames);
        else close_confirmations_=0;
    }
    const double fresh_limit=staged_place_?cfg_.tray_place.observation_age_s:cfg_.max_observation_age_s;
    bool fresh=goal_latched_ || (have_goal_ && out.age_s>=0 &&
        out.age_s+last_clock_uncertainty_<=fresh_limit);
    // Tray grasp does not use the belt sample latch. Once XY is already inside
    // the grasp tolerance, a missing frame must not pause or abort the descent.
    if(grasp_ && have_goal_ && !fresh && !goal_latched_ && distance<=accept &&
       phase_!=Phase::Failed && phase_!=Phase::Done &&
       phase_!=Phase::Commit && phase_!=Phase::Settling) {
        goal_latched_=true;
        continue_without_vision_=true;
        fresh=true;
        std::cout << "[servo] 抓取画面中断，平面误差已在合爪门限内，按最后一帧继续下降\n";
    }
    const bool static_motion=staged_place_ && have_goal_ && out.age_s>=0 &&
        out.age_s+last_clock_uncertainty_<=cfg_.tray_place.target_hold_s;
    const double usable_dt=(std::isfinite(dt) && dt>0)?std::min(dt,cfg_.max_tick_gap_s):cfg_.period_s;
    Vec2 target_v=Vec2::Zero(); double target_z=0;
    const double alignment_floor=virtual_place_?cfg_.place_visibility_floor_m:cfg_.commit_height_m;
    // Never command an upward jump if acquisition starts below this guard.
    double floor_z=frozen?stop_z:(staged_place_?observe_z_:
        (have_goal_?std::min(reference_.z(),final_z_+alignment_floor):acquire_floor_z_));
    if(phase_!=Phase::Failed && phase_!=Phase::Done) {
        if(s.position.z()<final_z_-below_tolerance) fail("z_below_nominal_C");
        if(phase_!=Phase::Failed) {
            const bool near_guard=reference_.z()<=final_z_+cfg_.commit_height_m+cfg_.z_tolerance_m;
            if(near_guard && precision_floor_since_<0) precision_floor_since_=s.time_s;
            const bool precise=fresh && confirmations_>=cfg_.stable_frames &&
                distance<=(grasp_?1.5:1.0)*cfg_.xy_tolerance_m && s.velocity.head<2>().norm()<=finish_speed;
            const bool usable_grasp=grasp_ && fresh && close_confirmations_>=cfg_.stable_frames &&
                distance<=accept && near_guard && precision_floor_since_>=0 &&
                s.time_s-precision_floor_since_>=cfg_.grasp_relax_after_s &&
                s.velocity.head<2>().norm()<=cfg_.finish_speed_m_s;
            const bool usable_place=virtual_place_ && fresh && close_confirmations_>=cfg_.place_lock_frames &&
                stable_goal_frames_>=cfg_.place_lock_frames && distance<=accept &&
                s.velocity.head<2>().norm()<=finish_speed;
            const double lock_height=virtual_place_?cfg_.place_lock_height_m:cfg_.freeze_height_m;
            const bool height_ready=staged_place_ ? std::abs(s.position.z()-observe_z_)<=.010 :
                s.position.z()-final_z_<=lock_height;
            if(staged_place_) {
                if(usable_place && height_ready) {if(place_stable_since_<0) place_stable_since_=s.time_s;}
                else place_stable_since_=-1;
            }
            const bool place_dwell=!staged_place_ || (place_stable_since_>=0 &&
                s.time_s-place_stable_since_>=cfg_.tray_place.confirm_stable_s);
            if(!frozen && height_ready &&
               (virtual_place_?(usable_place && place_dwell):(precise || usable_grasp))) {
                phase_=Phase::Commit; commit_start_=s.time_s; relaxed_grasp_=grasp_ && !precise;
                floor_z=stop_z;
            }
            // 抓取已经进到冻结高度且水平误差在合爪门限内时，目标短暂消失仍按最后目标下降合爪。
            if(!frozen && grasp_ && have_goal_ && !fresh && distance<=accept &&
               s.position.z()>=final_z_-below_tolerance && s.position.z()-final_z_<=cfg_.freeze_height_m) {
                phase_=Phase::Commit;
                if(commit_start_<0) commit_start_=s.time_s;
                relaxed_grasp_=true;
                continue_without_vision_=true;
                floor_z=stop_z;
            }
            const bool committed=phase_==Phase::Commit || phase_==Phase::Settling;
            const bool can_advance=committed || fresh || static_motion || !have_goal_;
            if(can_advance) {
                const Vec2 reference_remaining=goal_xy_-reference_.head<2>();
                const Vec2 pd=cfg_.kp*out.remaining_m-cfg_.kd*s.velocity.head<2>();
                const double budget=std::max(0.0,distance-.25*cfg_.xy_tolerance_m-cfg_.model_uncertainty_m);
                out.brake_speed=braking_speed(budget,cfg_.max_xy_accel_m_s2,
                                              cfg_.brake_delay_s+last_clock_uncertainty_);
                const double cap=std::min({cfg_.max_xy_speed_m_s,out.brake_speed,
                    braking_speed(reference_remaining.norm(),cfg_.max_xy_accel_m_s2,cfg_.brake_delay_s)});
                if(reference_remaining.norm()>1e-9)
                    target_v=reference_remaining.normalized()*std::clamp(
                        pd.dot(reference_remaining.normalized()),0.0,cap);
                if(distance<=cfg_.xy_tolerance_m) target_v.setZero();
                const double travel=std::max(0.0,reference_.z()-floor_z);
                double speed=descent_speed_;
                // Freezing XY early must not force the whole remaining stroke to creep.
                // Start the final speed transition early enough for bounded deceleration.
                const double transition=cfg_.commit_height_m+descent_speed_*cfg_.brake_delay_s+
                    std::max(0.0,descent_speed_*descent_speed_-cfg_.commit_speed_m_s*cfg_.commit_speed_m_s)/
                    (2*cfg_.max_z_accel_m_s2);
                if(committed && reference_.z()-final_z_<=transition)
                    speed=std::min(speed,cfg_.commit_speed_m_s);
                if(!committed && have_goal_) {
                    // Time to remove the observed XY residual, including saturation and observation age.
                    const double ratio=std::max(1.0,distance/cfg_.xy_tolerance_m);
                    out.alignment_time_s=std::max(std::max(0.0,distance-cfg_.xy_tolerance_m)/cfg_.max_xy_speed_m_s,
                        std::log(ratio)*(1+cfg_.kd)/cfg_.kp)+s.velocity.head<2>().norm()/cfg_.max_xy_accel_m_s2+
                        std::max(0.0,out.age_s)+cfg_.alignment_time_margin_s;
                    out.available_time_s=travel/std::max(descent_speed_,1e-6);
                    if(!precise) speed=std::min(speed,travel/std::max(out.alignment_time_s,cfg_.period_s));
                }
                const double lead=(reference_-s.position).norm();
                const double governor=std::clamp((cfg_.hard_reference_lead_m-lead)/
                    (cfg_.hard_reference_lead_m-cfg_.max_reference_lead_m),0.0,1.0);
                target_v*=governor;
                target_z=-std::min(speed,braking_speed(travel,cfg_.max_z_accel_m_s2,cfg_.brake_delay_s))*governor;
                if(staged_place_ && !committed && observation_recovery_) {
                    const double up=std::max(0.0,observe_z_-reference_.z());
                    target_z=std::min(cfg_.tray_place.observe_recovery_speed_m_s,
                        braking_speed(up,cfg_.max_z_accel_m_s2,cfg_.brake_delay_s))*governor;
                }
                out.descent_scale=descent_speed_>0?-target_z/descent_speed_:0;
                if(!committed) phase_=have_goal_?(staged_place_?Phase::Aligning:Phase::Descending):Phase::Acquiring;
            } else { phase_=Phase::Hold; out.reason="waiting_fresh_vision"; }
        }
    }
    if(phase_==Phase::Failed || phase_==Phase::Done) { target_v.setZero(); target_z=0; }
    Vec2 change=target_v-velocity_;
    if(change.norm()>cfg_.max_xy_accel_m_s2*usable_dt) change*=cfg_.max_xy_accel_m_s2*usable_dt/change.norm();
    velocity_+=change;
    vz_+=std::clamp(target_z-vz_,-cfg_.max_z_accel_m_s2*usable_dt,cfg_.max_z_accel_m_s2*usable_dt);
    Vec3 increment(velocity_.x()*usable_dt,velocity_.y()*usable_dt,vz_*usable_dt);
    const Vec2 reference_remaining=goal_xy_-reference_.head<2>();
    if(reference_remaining.norm()<1e-9) increment.head<2>().setZero();
    else if(increment.head<2>().dot(reference_remaining)>reference_remaining.squaredNorm() &&
       increment.head<2>().norm()>0)
        increment.head<2>()*=reference_remaining.squaredNorm()/increment.head<2>().dot(reference_remaining);
    // Constrain reference progression, never snap the reference to the measured state.
    // This also prevents a nominally stopped motor from chasing a point below C.
    if(increment.z()<0 && reference_.z()+increment.z()<floor_z) increment.z()=std::min(0.0,floor_z-reference_.z());
    if(staged_place_ && observation_recovery_ && phase_!=Phase::Commit && phase_!=Phase::Settling &&
       increment.z()>0) increment.z()=std::min(increment.z(),std::max(0.0,observe_z_-reference_.z()));
    const Vec3 lead=reference_-s.position;
    if((lead+increment).norm()>cfg_.hard_reference_lead_m) {
        double scale=0;
        if(lead.norm()<=cfg_.hard_reference_lead_m && increment.squaredNorm()>1e-18) {
            const double b=lead.dot(increment);
            scale=std::clamp((-b+std::sqrt(std::max(0.0,b*b-increment.squaredNorm()*
                (lead.squaredNorm()-cfg_.hard_reference_lead_m*cfg_.hard_reference_lead_m))))/increment.squaredNorm(),0.0,1.0);
        } else if((lead+increment).norm()<lead.norm()) scale=1;
        increment*=scale;
    }
    reference_+=increment;
    velocity_=increment.head<2>()/usable_dt; vz_=increment.z()/usable_dt;
    if(phase_==Phase::Commit || phase_==Phase::Settling) {
        const bool reference_stopped=reference_.z()<=stop_z+1e-5 &&
            std::abs(vz_)<1e-4 && velocity_.norm()<1e-4;
        if(reference_stopped) phase_=Phase::Settling;
        const bool ready=reference_stopped && distance<=accept &&
            s.position.z()>=final_z_-below_tolerance &&
            s.position.z()<=final_z_+(grasp_?cfg_.grasp_z_accept_above_m:
                (virtual_place_?cfg_.place_z_accept_above_m:cfg_.z_tolerance_m)) &&
            std::abs(s.velocity.z())<=finish_speed && s.velocity.head<2>().norm()<=finish_speed;
        if(ready) { if(finish_since_<0) finish_since_=s.time_s; }
        else finish_since_=-1;
        if(finish_since_>=0 && s.time_s-finish_since_>=cfg_.finish_stable_s) {
            phase_=Phase::Done; velocity_.setZero(); vz_=0;
        }
    }
    out.reference=reference_; out.reference_floor_z=floor_z; out.relaxed_grasp=relaxed_grasp_;
    out.place_locked=virtual_place_ && (phase_==Phase::Commit || phase_==Phase::Settling || phase_==Phase::Done);
    out.stable_goal_frames=stable_goal_frames_;
    out.close_confirmations=close_confirmations_;
    out.static_goal_motion=static_motion && !fresh && !out.place_locked && phase_!=Phase::Failed;
    out.alignment_extended=alignment_extended_;
    out.place_elapsed_s=staged_place_?s.time_s-start_time_:0;
    out.place_deadline_s=staged_place_?place_deadline_s_-start_time_:0;
    if(staged_place_ && !out.place_locked) {
        if(phase_==Phase::Failed) out.lock_blocker=failure_;
        else if(!have_goal_) out.lock_blocker="waiting_initial_target";
        else if(!fresh) out.lock_blocker="waiting_fresh_confirmation";
        else if(distance>accept) out.lock_blocker="xy_not_within_tolerance";
        else if(close_confirmations_<cfg_.place_lock_frames) out.lock_blocker="waiting_independent_frames";
        else if(stable_goal_frames_<cfg_.place_lock_frames) out.lock_blocker="goal_not_stable";
        else if(s.velocity.head<2>().norm()>finish_speed) out.lock_blocker="arm_not_settled";
        else if(std::abs(s.position.z()-observe_z_)>.010) out.lock_blocker="observation_height_not_reached";
        else out.lock_blocker="waiting_confirmation_dwell";
    }

    out.velocity_xy=velocity_; out.velocity_z=vz_; out.phase=phase_;
    // Belt grasp already locked its samples. A hand that has stopped within the jaw
    // window must close; the 6 mm gate otherwise holds it until task_timeout.
    const bool belt_close=goal_latched_ && grasp_ && have_goal_ && phase_!=Phase::Failed &&
        s.position.z()<=final_z_+0.012 && s.position.z()>=final_z_-below_tolerance &&
        distance<=0.018 && s.velocity.head<2>().norm()<=cfg_.finish_speed_m_s &&
        std::abs(s.velocity.z())<=cfg_.finish_speed_m_s;
    if(belt_close) {
        if(belt_close_since_<0) belt_close_since_=s.time_s;
        if(s.time_s-belt_close_since_>=cfg_.grasp_relax_after_s) {
            phase_=Phase::Done; relaxed_grasp_=true; continue_without_vision_=false;
            velocity_.setZero(); vz_=0;
            out.velocity_xy.setZero(); out.velocity_z=0; out.phase=phase_; out.relaxed_grasp=true;
        }
    } else belt_close_since_=-1;
    if(phase_==Phase::Failed) out.reason=failure_;
    else if(staged_place_ && phase_!=Phase::Commit && phase_!=Phase::Settling && phase_!=Phase::Done)
        out.reason=observation_recovery_?"place_B_recovery_lift_align_XY":"place_B_observe_align_XY";
    else if(continue_without_vision_ && phase_==Phase::Commit) out.reason="close_enough_without_vision";
    else if(continue_without_vision_ && phase_==Phase::Settling) out.reason="holding_after_target_loss";
    else if(continue_without_vision_ && phase_==Phase::Done) out.reason="ready_after_target_loss";
    else if(phase_==Phase::Commit) out.reason=virtual_place_?"target_frozen_place_visible":
        (relaxed_grasp_?"target_frozen_grasp_tolerance":"target_frozen_precise");
    else if(phase_==Phase::Settling) out.reason="holding_legal_reference";
    else if(phase_==Phase::Done) out.reason=virtual_place_?"ready_place_locked":
        (relaxed_grasp_?"ready_grasp_tolerance":"ready_precise");
    return out;
}
const PlacementCalibrationProfile *calibrated_placement_for(const Config &c,int hand,double roll,double pitch) {
    if(hand<0 || hand>1) return nullptr;
    const PlacementCalibrationProfile *best=nullptr;double distance=.035;
    for(const auto &p:c.calibrated_placement[hand]) {
        if(p.universal) return &p;
        const double d=std::max(std::abs(roll-p.image.reference_roll_rad),std::abs(pitch-p.image.reference_pitch_rad));
        if(d<distance) {distance=d;best=&p;}
    }
    return best;
}
const PlacementCalibrationProfile *calibrated_tray_grasp_for(const Config &c,int hand) {
    if(hand<0 || hand>1 || c.calibrated_tray_grasp[hand].empty()) return nullptr;
    return &c.calibrated_tray_grasp[hand].front();
}
bool apply_tray_calibration(Config &c,int hand,int cls,double feature_z,double final_z,double roll,double pitch) {
    if(hand<0 || hand>1 || (cls!=0 && cls!=1)) return false;
    const auto *entry=cls==0?calibrated_tray_grasp_for(c,hand):calibrated_placement_for(c,hand,roll,pitch);
    if(!entry) return false;
    auto profile=entry->image;
    profile.feature_z_offset_m=feature_z-final_z;
    c.profiles[(cls==1?2:0)+hand]=std::move(profile);
    return true;
}
} // namespace wrist_servo
