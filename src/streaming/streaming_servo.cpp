#include "streaming_servo.hpp"
#include "../model_interface.hpp"
#include "../position_command_validation.hpp"
#include "../feedback_validation.hpp"

namespace rocos::stream {
Limits ReadLimits(HardwareInterface& hw, ModelInterface& model, const Config& cfg) {
    Limits l;
    auto n = model.GetJointNum();
    auto dynamics = hw.GetJointDerivativeLimits();
    if (n <= 0 || n > int(axes) || dynamics.size() != size_t(n)) return l;
    l.dof = n;
    l.dt = hw.GetDt() * 1e-6;
    for (int i = 0; i < n; ++i) {
        auto& d = dynamics[i];
        l.lo[i] = model.GetPosLowerLimit()(i);
        l.hi[i] = model.GetPosUpperLimit()(i);
        l.v[i] = model.GetVelocityLimit()(i) * cfg.velocity_scale * (1 - 1e-9);
        l.a[i] = std::min(d.acceleration, d.deceleration) * cfg.acceleration_scale;
        l.j[i] = d.jerk * cfg.jerk_scale;
        l.decel[i] = d.deceleration;
        l.offset[i] = d.velocity_offset;
    }
    return l;
}
StreamingServo::StreamingServo(HardwareInterface& hw, ModelInterface& model, std::shared_ptr<Session> s)
    : MotionInterface(&model),
      hw_(hw),
      session_(std::move(s)),
      gen_(session_->limits),
      command_(session_->limits.dof),
      coupled_(session_->limits.dof) {}
Result StreamingServo::ValidateParameters() const {
    return session_->limits.valid() && session_->config.enabled && session_->id && !session_->closed
               ? Result::NoError
               : Result::IllegalParameter;
}
Result StreamingServo::Reset() {
    if (ValidateParameters() != Result::NoError) return Result::IllegalParameter;
    auto& cfg = session_->config;
    auto last = hw_.GetOutputSnapshot();
    auto held = hw_.GetCmdPosition();
    auto n = session_->limits.dof;
    if (last.mode != 8 || last.position.rows() != n || held.rows() != n || hw_.SafetyStopRequested() ||
        hw_.ReadFeedbackSnapshot(feedback_) != Result::NoError || feedback_.position.rows() != n ||
        feedback_.velocity.rows() != n || ValidateFeedback(*model_, hw_, feedback_) != Result::NoError)
        return Result::JointStateError;
    Joints initial{};
    for (unsigned i = 0; i < n; ++i) {
        initial[i] = last.position(i);
        if (!(cfg.following[i] > 0 && std::abs(held(i) - initial[i]) <= cfg.start_error &&
              std::abs(feedback_.position(i) - initial[i]) <= cfg.start_error &&
              std::abs(feedback_.velocity(i)) <= cfg.start_velocity))
            return Result::JointStateError;
    }
    if (!gen_.Reset(initial)) return Result::MotionLimit;
    state_.session = session_->id;
    state_.target.dof = n;
    state_.target.q = initial;
    state_.ref = gen_.current();
    return Result::NoError;
}
Result StreamingServo::fault(Reason r, Result rc) {
    state_.reason = r;
    session_->stop(r);
    return rc;
}
Result StreamingServo::GenerateRef(Reference& ref) {
    auto now = Now();
    auto& s = *session_;
    auto n = s.limits.dof;
    advanced_ = repeat_ = false;
    state_.stamp = now;
    state_.feedback_valid = false;
    if (hw_.GetDt() * 1e-6 != s.limits.dt || hw_.GetOutputSnapshot().mode != 8 ||
        hw_.ReadFeedbackSnapshot(feedback_) != Result::NoError ||
        ValidateFeedback(*model_, hw_, feedback_) != Result::NoError || feedback_.torque.rows() != n ||
        feedback_.source_time_us < last_source_)
        return fault(Reason::Feedback, Result::LostHeartbeat);
    for (unsigned i = 0; i < n; ++i) {
        state_.actual[i] = feedback_.position(i);
        state_.velocity[i] = feedback_.velocity(i);
        state_.torque[i] = feedback_.torque(i);
        if (!(std::isfinite(state_.torque[i]) &&
              std::abs(state_.actual[i] - gen_.current().q[i]) <= s.config.following[i]))
            return fault(Reason::Feedback, Result::MotionLimit);
    }
    state_.feedback_valid = true;
    state_.source_us = feedback_.source_time_us;
    repeat_ = last_source_ != 0 && last_source_ == state_.source_us;
    last_source_ = state_.source_us;
    auto reason = s.check(now);
    if (!repeat_) {
        Target t;
        bool changed = false;
        if (reason == Reason::None && s.take(t)) {
            if (!s.limits.accepts(t) || t.seq <= state_.planned ||
                now - t.sampled >= int64_t(s.config.command_timeout_ms) * 1000000)
                return fault(Reason::Infeasible, Result::MotionLimit);
            changed = !state_.planned || t.q != state_.target.q || t.dq != state_.target.dq;
            state_.target = t;
            state_.planned = t.seq;
        }
        if (reason != Reason::None) {
            state_.phase = Phase::StopBrake;
            state_.reason = reason;
        } else if (changed || state_.phase == Phase::Tracking) {
            if (changed) ++state_.replans;
            if (!gen_.Next(changed ? &t : nullptr)) {
                s.stop(Reason::Infeasible);
                state_.phase = Phase::StopBrake;
                state_.reason = Reason::Infeasible;
            } else {
                advanced_ = true;
                state_.phase = gen_.ended()
                                   ? (state_.target.dq == Joints{} ? Phase::Holding : Phase::EndBrake)
                                   : Phase::Tracking;
            }
        }
        if (!advanced_ && (state_.phase == Phase::StopBrake || state_.phase == Phase::EndBrake)) {
            if (!gen_.Brake()) return fault(Reason::Infeasible, Result::MotionLimit);
            advanced_ = true;
            if (gen_.ended())
                state_.phase = state_.phase == Phase::StopBrake ? Phase::Finished : Phase::Holding;
        }
    }
    const auto& q = advanced_ ? gen_.candidate().q : gen_.current().q;
    const auto& l = s.limits;
    for (unsigned i = 0; i < n; ++i) {
        command_(i) = q[i];
        // A repeated hardware sample reissues the previous position within
        // the same bus tick. It is not a new zero-velocity sample.
        if (repeat_) continue;
        pending_v_[i] = (q[i] - gen_.current().q[i]) / l.dt;
        pending_a_[i] = (pending_v_[i] - sampled_v_[i]) / l.dt;
        double jerk = (pending_a_[i] - sampled_a_[i]) / l.dt;
        // Position subtraction magnifies floating-point noise by 1 / dt^3.
        const auto tol =
            32 * std::numeric_limits<double>::epsilon() * std::max(1., std::abs(q[i])) / l.dt;
        if (!(std::abs(pending_v_[i]) <= l.v[i] + tol && std::abs(pending_a_[i]) <= l.a[i] + tol / l.dt &&
              std::abs(jerk) <= l.j[i] + tol / (l.dt * l.dt)))
            return fault(Reason::Output, Result::MotionLimit);
    }
    coupled_ = command_;
    if (hw_.ApplyPositionCoupling(coupled_) != Result::NoError ||
        !coupled_.data.isApprox(command_.data, 1e-12))
        return fault(Reason::Output, Result::MotionLimit);
    ref = command_;
    state_.plan_ns = Now() - now;
    return state_.phase == Phase::Finished ? Result::PlanFinished : Result::NoError;
}
void StreamingServo::CompleteCycle(Result rc) {
    auto& s = *session_;
    bool ok = static_cast<int>(rc) >= 0 && !hw_.SafetyStopRequested();
    if (repeat_ && ok) return;
    ++state_.cycle;
    state_.submitted = Now();
    state_.received = s.received;
    state_.covered = s.covered;
    state_.rejected = s.rejected;
    state_.output_valid = ok;
    if (!ok) {
        state_.error = static_cast<int>(rc);
        if (state_.reason == Reason::None) state_.reason = Reason::Output;
        state_.phase = Phase::Fault;
    } else {
        const auto& candidate = advanced_ ? gen_.candidate() : gen_.current();
        const auto output = hw_.GetOutputSnapshot();
        state_.output_valid = output.mode == 8 && output.position.rows() == s.limits.dof;
        if (state_.output_valid)
            for (unsigned i = 0; i < s.limits.dof; ++i) state_.cmd[i] = output.position(i);
        if (!state_.output_valid || state_.cmd != candidate.q) {
            state_.phase = Phase::Fault;
            state_.reason = Reason::Output;
            state_.error = int(Result::JointStateError);
            state_.output_valid = false;
            s.record(state_);
            s.stop(Reason::Output);
            s.closed = true;
            hw_.RequestSafetyStop();
            return;
        }
        if (advanced_) gen_.Commit();
        state_.ref = gen_.current();
        sampled_v_ = pending_v_;
        sampled_a_ = pending_a_;
        if (state_.reason == Reason::None && state_.planned != state_.applied) {
            state_.applied = state_.planned;
            if (s.gate) s.gate->applied(state_.applied, state_.submitted);
        }
    }
    s.record(state_);
    if (!ok || state_.phase == Phase::Finished) Abort();
}
}  // namespace rocos::stream
