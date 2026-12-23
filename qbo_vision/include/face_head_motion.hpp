#ifndef QBO_VISION_FACE_HEAD_MOTION_HPP
#define QBO_VISION_FACE_HEAD_MOTION_HPP

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <stdexcept>

namespace qbo_vision
{
struct AxisMotionConfig
{
    double kp=1.8, ki=0.0, kd=0.08;
    double enter=0.045, exit=0.025;
    double min_speed=0.04, max_speed=0.8;
    double acceleration=1.2, deceleration=1.8;
    double derivative_tau=0.12, integral_limit=0.2;
    double min_position=-1.22, max_position=1.22;
    bool fluidity=false;
    bool valid() const
    {
        const double values[]={kp,ki,kd,enter,exit,min_speed,max_speed,
            acceleration,deceleration,derivative_tau,integral_limit,min_position,max_position};
        for(double v:values) if(!std::isfinite(v)) return false;
        return kp>0 && ki>=0 && kd>=0 && exit>0 && enter>exit &&
            min_speed>0 && max_speed>=min_speed && acceleration>0 &&
            deceleration>0 && derivative_tau>0 && integral_limit>=0 &&
            min_position<max_position;
    }
};
// Only a small encoder/settling discrepancy is admitted for a new
// tracking goal; it never expands the command envelope.
inline constexpr double head_feedback_limit_tolerance_rad=0.01;
inline double boundedHeadPosition(double position,const AxisMotionConfig &cfg)
{
    return std::clamp(position,cfg.min_position,cfg.max_position);
}
inline bool headFeedbackOutsideTolerance(double position,const AxisMotionConfig &cfg)
{
    return !std::isfinite(position) ||
        std::abs(position-boundedHeadPosition(position,cfg))>head_feedback_limit_tolerance_rad;
}
enum class MotionAction { None, Move, Hold };
enum class MotionReason { Idle, Approach, Centered, Reversal, Limit, Brake, TimingGap };
inline const char* motionReason(MotionReason r)
{
    switch(r) {
        case MotionReason::Approach: return "approach";
        case MotionReason::Centered: return "centered";
        case MotionReason::Reversal: return "reversal";
        case MotionReason::Limit: return "joint_limit";
        case MotionReason::Brake: return "brake";
        case MotionReason::TimingGap: return "timing_gap";
        default: return "idle";
    }
}
struct AxisMotionStep
{
    MotionAction action=MotionAction::None;
    MotionReason reason=MotionReason::Idle;
    double position=0, speed=0, error=0;
    bool goal_stabilized=false, derivative_limited=false;
};
class AxisMotion
{
public:
    explicit AxisMotion(AxisMotionConfig cfg): cfg_(cfg)
    {
        if(!cfg_.valid()) throw std::invalid_argument("Invalid axis motion configuration");
    }
    void reset()
    {
        moving_=false; direction_=0; history_=false;
        previous_error_=derivative_=integral_=speed_=last_goal_=0;
    }
    AxisMotionStep release(MotionReason reason,double position,double error=0)
    {
        const bool was_moving=moving_;
        reset();
        return {was_moving?MotionAction::Hold:MotionAction::None,reason,boundedPosition(position),0,error};
    }
    double boundedPosition(double p) const { return boundedHeadPosition(p,cfg_); }
    bool outsideTolerance(double p) const { return headFeedbackOutsideTolerance(p,cfg_); }
    AxisMotionStep step(double error,double measured,double source_dt,double command_dt, bool rebase_derivative=false)
    {
        if(!std::isfinite(error) || !std::isfinite(measured) ||
           !std::isfinite(source_dt) || !std::isfinite(command_dt) ||
           source_dt<=0 || source_dt>0.25 || command_dt<=0 || command_dt>0.25)
            return release(MotionReason::TimingGap,measured,error);
        // A materially out-of-window measured pose requires supervised
        // recovery, not an automatically generated tracking movement.
        if(outsideTolerance(measured))
            return release(MotionReason::Limit,measured,error);
        const double magnitude=std::abs(error);
        const int direction=error>0?1:-1;
        if(magnitude<=cfg_.exit || (!moving_ && magnitude<cfg_.enter))
            return release(MotionReason::Centered,measured,error);
        // An old positional goal must first be superseded, even if the new
        // desired direction is opposite. Never flip a moving axis directly.
        if(moving_ && direction!=direction_)
            return release(MotionReason::Reversal,measured,error);
        double goal=std::clamp(measured+error,cfg_.min_position,cfg_.max_position);
        // Keep a still-forward previous goal only for an outward change
        // smaller than one AX encoder tick. Never defer a closer goal,
        // a reversal, or approaching the mechanical envelope.
        constexpr double encoder_tick=5.235987755982989/1024;
        const double outward=(goal-last_goal_)*direction;
        const bool stabilized=cfg_.fluidity && moving_ &&
            magnitude<=2*cfg_.enter && outward>0 && outward<encoder_tick &&
            (last_goal_-measured)*direction>2*encoder_tick;
        if(stabilized) goal=last_goal_;
        const double remaining=(goal-measured)*direction;
        if(remaining<=0.005) return release(MotionReason::Limit,measured,error);

        if(history_ && !rebase_derivative) {
            const double raw=(error-previous_error_)/source_dt;
            const double alpha=source_dt/(cfg_.derivative_tau+source_dt);
            derivative_+=alpha*(raw-derivative_);
        } else {
            derivative_=0;
        }
        // Integral disabled by default; only accumulate within the unsaturated
        // speed envelope, bounded in rad*s. Never accumulate while inhibited.
        const double cap=std::min(cfg_.max_speed,std::sqrt(2*cfg_.deceleration*remaining));
        // Do not let a noisy derivative alone cancel the positional drive.
        // True centering, reversal, limit and stopping-distance checks
        // remain authoritative. Positive derivative is unchanged.
        const double derivative_term=direction*cfg_.kd*derivative_;
        const double limited_term=cfg_.fluidity ?
            std::max(derivative_term,-0.5*cfg_.kp*magnitude):derivative_term;
        const double provisional=direction*(cfg_.kp*error+cfg_.ki*integral_)+limited_term;
        if(cfg_.ki>0 && !rebase_derivative && provisional>0 && provisional<cap)
            integral_=std::clamp(integral_+error*source_dt,-cfg_.integral_limit,cfg_.integral_limit);
        double desired=direction*(cfg_.kp*error+cfg_.ki*integral_)+limited_term;
        if(!std::isfinite(desired) || desired<=0 || cap<cfg_.min_speed)
            return release(MotionReason::Brake,measured,error);
        desired=std::clamp(desired,cfg_.min_speed,cap);
        const double lower=std::max(0.0,speed_-cfg_.deceleration*command_dt);
        const double upper=speed_+cfg_.acceleration*command_dt;
        // A newly shortened stopping distance may require bypassing the
        // normal ramp. Hold instead of issuing an unsafe old-speed goal.
        if(lower>cap) return release(MotionReason::Brake,measured,error);
        const double speed=std::clamp(desired,lower,upper);
        if(speed<cfg_.min_speed) return release(MotionReason::Brake,measured,error);
        moving_=true; direction_=direction; history_=true;
        previous_error_=error; speed_=speed; last_goal_=goal;
        return {MotionAction::Move,MotionReason::Approach,goal,speed,error,stabilized,limited_term!=derivative_term};
    }
private:
    AxisMotionConfig cfg_;
    bool moving_=false,history_=false;
    int direction_=0;
    double previous_error_=0,derivative_=0,integral_=0,speed_=0,last_goal_=0;
};

struct HeadMotionStep
{
    bool due=false, gap=false, timing_rebased=false;
    double source_dt=0, command_dt=0, ramp_dt=0;
    AxisMotionStep pan,tilt;
};
class HeadMotion
{
public:
    HeadMotion(AxisMotionConfig pan,AxisMotionConfig tilt,double hz,double max_gap,bool fluidity=false)
        : pan_(pan),tilt_(tilt),max_gap_(max_gap),fluidity_(fluidity)
    {
        if(!std::isfinite(hz) || hz<5 || hz>30 ||
           !std::isfinite(max_gap) || max_gap>0.25 || max_gap<1/hz ||
           pan.acceleration/hz<pan.min_speed || tilt.acceleration/hz<tilt.min_speed)
            throw std::invalid_argument("Invalid head motion timing or initial speed");
        period_=static_cast<int64_t>(std::ceil(1e9/hz));
    }
    void reset()
    {
        pan_.reset(); tilt_.reset(); seen_=observed_=false; source_=steady_=last_source_=last_steady_=0;
    }
    double panPosition(double p) const { return pan_.boundedPosition(p); }
    double tiltPosition(double p) const { return tilt_.boundedPosition(p); }
    bool panOutsideTolerance(double p) const { return pan_.outsideTolerance(p); }
    bool tiltOutsideTolerance(double p) const { return tilt_.outsideTolerance(p); }
    // Inputs already passed the follower's validity and freshness contract.
    // Only NEW observations drive the controller; never replay a cached pose.
    HeadMotionStep update(int64_t source,int64_t steady,double pan_error,double tilt_error,
                          double pan_position,double tilt_position)
    {
        // In the candidate, track *every* valid observation, including
        // those skipped by the command rate gate. A real inter-frame
        // discontinuity still releases immediately, even inside the gate.
        const bool input_gap=fluidity_ && (source<=0 || steady<0 ||
            (observed_ && (source<=last_source_ || steady<last_steady_ ||
            (source-last_source_)/1e9>max_gap_ || (steady-last_steady_)/1e9>max_gap_)));
        if(fluidity_) {
            observed_=source>0 && steady>=0;
            last_source_=source; last_steady_=steady;
        }
        if(!input_gap && seen_ && steady>=steady_ && steady-steady_<period_) return {};
        HeadMotionStep r; r.due=true;
        const double nominal=period_/1e9;
        r.source_dt=seen_ && source>0 && source>source_ ? (source-source_)/1e9 : nominal;
        r.command_dt=seen_ && steady>=steady_ ? (steady-steady_)/1e9 : nominal;
        if(input_gap || source<=0 || steady<0 || (seen_ && (source<=source_ || steady<steady_ ||
            r.source_dt<0.001 || (!fluidity_ &&
            (r.source_dt>max_gap_ || r.command_dt>max_gap_))))) {
            r.gap=true;
            r.pan=pan_.release(MotionReason::TimingGap,pan_position,pan_error);
            r.tilt=tilt_.release(MotionReason::TimingGap,tilt_position,tilt_error);
            // Preserve cadence and require a subsequent accepted observation.
            seen_=source>0 && steady>=0; source_=source; steady_=steady;
            return r;
        }
        seen_=true; source_=source; steady_=steady;
        // A long interval between *control ticks* is not necessarily a
        // missing image. On irregular but continuous samples, rebase
        // derivative history and limit ramp integration (no catch-up).
        r.timing_rebased=fluidity_ && (r.source_dt>std::min(2*nominal,max_gap_) || r.command_dt>std::min(2*nominal,max_gap_));
        r.ramp_dt=r.timing_rebased ? std::min(r.command_dt,nominal) : r.command_dt;
        const double derivative_dt=r.timing_rebased ? nominal : r.source_dt;
        r.pan=pan_.step(pan_error,pan_position,derivative_dt,r.ramp_dt,r.timing_rebased);
        r.tilt=tilt_.step(tilt_error,tilt_position,derivative_dt,r.ramp_dt,r.timing_rebased);
        return r;
    }
private:
    AxisMotion pan_,tilt_;
    double max_gap_;
    int64_t period_=0,source_=0,steady_=0;
    bool seen_=false;
    bool fluidity_=false,observed_=false;
    int64_t last_source_=0,last_steady_=0;
};

inline double opticalError(double pixel,double principal,double focal,bool invert)
{
    const double a=std::atan2(pixel-principal,focal);
    return invert?-a:a;
}
}  // namespace qbo_vision
#endif
