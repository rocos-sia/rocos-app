// Copyright 2026, Yang Luo"
// This program is free software: you can redistribute it and/or modify
// it under the terms of the GNU General Public License as published by
// the Free Software Foundation, either version 3 of the License, or
// (at your option) any later version.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
// GNU General Public License for more details.
//
// You should have received a copy of the GNU General Public License
// along with this program.  If not, see <http://www.gnu.org/licenses/>.
//
// @Author
// Yang Luo, PHD
// Shenyang Institute of Automation, Chinese Academy of Sciences.
// email: luoyang@sia.cn

#include "joint_impedance_controller.hpp"
#include "examples/dynamics_id/identified_joint_impedance.hpp"
#include "logger.hpp"
#include <chrono>

#include <cmath>
#include <algorithm>
#include <variant>
#include <limits>

namespace rocos {

JointImpedanceController::JointImpedanceController(std::string configPath, std::string activeUrdf)
    : config_path_(std::move(configPath)), active_urdf_(std::move(activeUrdf)) {}

// 未成功接管的控制器不得在析构时重新尝试切换 CST 或写力矩。
JointImpedanceController::~JointImpedanceController() = default;

Result JointImpedanceController::CheckLoaded() const {
    if (!hardware_ || !model_) return Result::ParameterPointerEqualsNullptr;
    if (!identified_) return Result::ResourceUnavailable;
    if (preload_error_limit_.rows() != identified_->config().jointNames.size())
        return Result::IllegalParameter;
    return Result::NoError;
}

Result JointImpedanceController::LoadModelLocked(const std::string& path) {
    if (active_) return Result::IllegalParameter;
    if (!model_ || !hardware_) return Result::ParameterPointerEqualsNullptr;
    identified_.reset();
    if (path.empty() || active_urdf_.empty()) {
        Logger::getInstance("JointImpedanceController")->error("Both identified rigid and friction models must be configured.");
        return Result::ResourceUnavailable;
    }
    try {
        auto candidate = std::make_unique<IdentifiedJointImpedanceController>(path);
        const auto& cfg = candidate->config();
        if (!candidate->matchesUrdf(active_urdf_) || !cfg.frictionHashVerified ||
            cfg.jointNames != model_->GetJointNames() || cfg.hardwareIds != hardware_->GetJointBinding() ||
            cfg.needsTemperature) {
            throw std::runtime_error("Active URDF/joint binding mismatch, missing friction hash, or unavailable measured temperature");
        }
        auto limits = hardware_->GetTorqueControlLimits();
        const auto n = cfg.jointNames.size();
        const auto& lower = model_->GetPosLowerLimit();
        const auto& upper = model_->GetPosUpperLimit();
        const auto& velocity = model_->GetVelocityLimit();
        const auto& effort = model_->GetEffortLimit();
        if (limits.size()!=n || lower.rows()!=n || upper.rows()!=n || velocity.rows()!=n || effort.rows()!=n)
            throw std::runtime_error("Missing active model/hardware limits");
        for (size_t i=0;i<n;++i) {
            auto& l=limits[i];
            if (!std::isfinite(l.lower) || !std::isfinite(l.upper) || !std::isfinite(l.velocity) ||
                !std::isfinite(l.effort) || !std::isfinite(l.torque_rate) ||
                !std::isfinite(lower(i)) || !std::isfinite(upper(i)) ||
                !std::isfinite(velocity(i)) || !std::isfinite(effort(i)))
                throw std::runtime_error("Nonfinite active limit");
            l.lower=std::max({l.lower,lower(i),cfg.lower[i]});
            l.upper=std::min({l.upper,upper(i),cfg.upper[i]});
            l.velocity=std::min(l.velocity,velocity(i));
            l.effort=std::min(l.effort,effort(i));
            if (!(l.lower<l.upper) || l.velocity<=0 || l.effort<=0 || l.torque_rate<=0 || cfg.velocityLimit[i]>l.velocity ||
                cfg.torqueLimit[i]>l.effort || cfg.torqueRateLimit[i]>l.torque_rate)
                throw std::runtime_error("Impedance protection exceeds active model/hardware limit: "+cfg.jointNames[i]);
        }
        // 默认由配置提供逐轴弹簧/阻尼参数，不套用原来固定的 500 Nm/rad。
        if (cfg.gravityPreloadErrorLimit.size() &&
            (cfg.gravityPreloadErrorLimit.array()>cfg.torqueLimit.array()).any())
            throw std::runtime_error("Preload discrepancy limit exceeds torque limit");
        K_p_.data=cfg.kp; K_d_.data=cfg.kd;
        preload_error_limit_.data=cfg.gravityPreloadErrorLimit;
        live_limits_=std::move(limits);
        config_path_=path;
        identified_=std::move(candidate);
        return Result::NoError;
    } catch (const std::exception& e) {
        Logger::getInstance("JointImpedanceController")->error("Identified impedance configuration rejected: {}",e.what());
        return Result::IllegalParameter;
    }
}

Result JointImpedanceController::LoadIdentifiedModel(const std::string& path) {
    std::lock_guard<std::mutex> lock(mutex_);
    return LoadModelLocked(path);
}

bool JointImpedanceController::Reset() {
    std::lock_guard<std::mutex> lock(mutex_);
    active_=false; first_update_=false; last_sample_us_=0; cycle_us_=0;
    return true;
}
Result JointImpedanceController::SetHardware(HardwareInterface* hardware) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!hardware) return Result::ParameterPointerEqualsNullptr;
    if (active_) return Result::IllegalParameter;
    hardware_=hardware;
    identified_.reset();
    return Result::NoError;
}
Result JointImpedanceController::SetModel(ModelInterface* model) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!model) return Result::ParameterPointerEqualsNullptr;
    if (active_) return Result::IllegalParameter;
    model_=model;
    identified_.reset();
    // 在 Robot 解除原 CSP 控制器之前完成模型准入检查。
    const auto rc=LoadModelLocked(config_path_);
    if (rc!=Result::NoError) return rc;
    return CheckLoaded();
}

Result JointImpedanceController::ReadFreshFeedback(TorqueControlFeedback& fb, bool wait) {
    if (hardware_->SafetyStopRequested() || hardware_->GetDt()!=cycle_us_ || cycle_us_==0)
        return Result::LostHeartbeat;
    if (wait) hardware_->WaitForSignal();
    auto rc=hardware_->ReadTorqueControlFeedback(fb);
    if (rc!=Result::NoError) return rc;
    // SetReady 与 Executor 的第一周期可能共用同一反馈；不再次写力矩。
    if (!wait && first_update_ && fb.sample.source_time_us==last_sample_us_ && last_sample_us_)
        return Result::NoError;
    if (!fb.sample.source_time_us || fb.sample.source_time_us<=last_sample_us_ ||
        (last_sample_us_ && fb.sample.source_time_us-last_sample_us_>uint64_t(cycle_us_)*20))
        return Result::LostHeartbeat;
    last_sample_us_=fb.sample.source_time_us;
    return Result::NoError;
}

Result JointImpedanceController::CheckMode(const TorqueControlFeedback& fb, int8_t mode) const {
    const auto n=live_limits_.size();
    if (fb.modes.size()!=n || fb.status.size()!=n) return Result::JointStateError;
    for (size_t i=0;i<n;++i) {
        if ((fb.status[i]&0x006f)!=0x0027) return Result::NotEnabled;
        if (fb.modes[i]!=mode || (mode==CST_MODE && !(fb.status[i]&(1u<<12))))
            return Result::JointStateError;
    }
    return Result::NoError;
}

Result JointImpedanceController::ValidateState(const TorqueControlFeedback& fb, const JntArray& target) const {
    const auto& cfg=identified_->config();
    const auto n=cfg.jointNames.size();
    const auto& s=fb.sample;
    if (s.position.rows()!=n || s.velocity.rows()!=n || s.torque.rows()!=n || target.rows()!=n)
        return Result::UnmatchedJointsNumber;
    if (!s.position.data.allFinite() || !s.velocity.data.allFinite() || !s.torque.data.allFinite() ||
        !target.data.allFinite()) return Result::ParameterNanOrInf;
    for (size_t i=0;i<n;++i) {
        const auto& l=live_limits_[i];
        if (s.position(i)<l.lower || s.position(i)>l.upper || target(i)<l.lower || target(i)>l.upper)
            return Result::PosLimit;
        if (std::abs(s.velocity(i))>cfg.velocityLimit[i]) return Result::SpeedLimit;
        if (std::abs(s.torque(i))>std::min(l.effort,cfg.torqueLimit[i])) return Result::ForceLimit;
    }
    return Result::NoError;
}

Result JointImpedanceController::ValidateTorqueCommand(const JntArray& tau) const {
    const auto& cfg=identified_->config();
    if (tau.rows()!=cfg.jointNames.size()) return Result::UnmatchedJointsNumber;
    if (!tau.data.allFinite()) return Result::ParameterNanOrInf;
    for (unsigned int i=0;i<tau.rows();++i)
        if (std::abs(tau(i))>cfg.torqueLimit[i]) return Result::ForceLimit;
    return Result::NoError;
}
Result JointImpedanceController::CheckPreload(const TorqueControlFeedback& fb, const JntArray& g) const {
    for (unsigned int i=0;i<g.rows();++i) {
        const double diff=std::abs(fb.sample.torque(i)-g(i));
        if (diff>preload_error_limit_(i)) {
            Logger::getInstance("JointImpedanceController")->error(
                "CST preload rejected: joint={}, holding={} Nm, gravity={} Nm, difference={} Nm, limit={} Nm",
                identified_->config().jointNames[i],fb.sample.torque(i),g(i),diff,preload_error_limit_(i));
            return Result::ForceLimit;
        }
    }
    return Result::NoError;
}

Result JointImpedanceController::StopOnFailure(Result rc) {
    active_=false;
    hardware_->RequestSafetyStop();
    return rc;
}

Result JointImpedanceController::SetReady() {
    std::lock_guard<std::mutex> lock(mutex_);
    auto rc=CheckLoaded();
    if (rc!=Result::NoError) return rc;
    if (active_) return Result::IllegalParameter;
    if (hardware_->GetState()!=JntState::ENABLED || hardware_->GetOutputSnapshot().mode!=8)
        return Result::NotEnabled;
    bool switching=false;
    try {
        cycle_us_=hardware_->GetDt(); last_sample_us_=0;
        const auto hold=hardware_->GetCmdPosition();
        TorqueControlFeedback fb;
        // 已在 CSP 停车保持，不重复上下使能或固定等待 5s。
        auto readCsp=[&]() -> Result {
            auto r=ReadFreshFeedback(fb,true);
            if (r!=Result::NoError) return r;
            r=CheckMode(fb,8);
            if (r!=Result::NoError) return r;
            r=ValidateState(fb,hold);
            if (r!=Result::NoError) return r;
            if (fb.sample.velocity.data.cwiseAbs().maxCoeff()>0.02 ||
                (fb.sample.position.data-hold.data).cwiseAbs().maxCoeff()>0.02)
                return Result::JointStateError;
            return Result::NoError;
        };
        JntArray gravity;
        for (int i=0;i<3;++i) {
            rc=readCsp(); if (rc!=Result::NoError) return rc;
            K_d_.data=identified_->effectiveDamping(fb.sample.position.data);
            gravity.data=identified_->gravityTorque(fb.sample.position.data);
            rc=ValidateTorqueCommand(gravity); if (rc!=Result::NoError) return rc;
            rc=CheckPreload(fb,gravity); if (rc!=Result::NoError) return rc;
        }
        initial_position_=fb.sample.position;
        hardware_->SetTorque(gravity); // 先预写 6071，仍处于 CSP
        for (int i=0;i<2;++i) {
            rc=readCsp(); if (rc!=Result::NoError) return rc;
            if ((fb.sample.position.data-initial_position_.data).cwiseAbs().maxCoeff()>0.02)
                return Result::JointStateError;
            rc=CheckPreload(fb,gravity); if (rc!=Result::NoError) return rc;
        }
        // 已观察两次新的主站反馈，预置先于模式指令。
        switching=true;
        hardware_->SetMode(CST_MODE);
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::milliseconds(250);
        do {
            rc=ReadFreshFeedback(fb,true);
            if (rc!=Result::NoError) return StopOnFailure(rc);
            rc=ValidateState(fb,initial_position_);
            if (rc!=Result::NoError) return StopOnFailure(rc);
            if (fb.sample.velocity.data.cwiseAbs().maxCoeff()>0.02 ||
                (fb.sample.position.data-initial_position_.data).cwiseAbs().maxCoeff()>0.02)
                return StopOnFailure(Result::JointStateError);
            for (size_t i=0;i<fb.status.size();++i)
                if ((fb.status[i]&0x006f)!=0x0027) return StopOnFailure(Result::NotEnabled);
            rc=CheckMode(fb,CST_MODE);
            if (rc==Result::NoError && !hardware_->SafetyStopRequested()) {
                last_torque_=gravity;
                active_=true; first_update_=true;
                return Result::NoError;
            }
        } while (std::chrono::steady_clock::now()<deadline);
        return StopOnFailure(Result::JointStateError);
    } catch (const std::exception& e) {
        Logger::getInstance("JointImpedanceController")->error("Impedance handoff failed: {}",e.what());
        return switching ? StopOnFailure(Result::JointStateError) : Result::JointStateError;
    }
}

JntArray JointImpedanceController::GetInitialPosition() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return initial_position_;
}

// ==========================================================================
// GenerateCmd — 将 Reference 转为期望关节角 q_des（与 PositionController 一致）
// ==========================================================================

Result JointImpedanceController::GenerateCmd(const Reference& ref_in,
                                              JntArray& q_cmd) {
    // 分支1: 关节空间参考值 — 直接透传
    if (auto* q_ref = std::get_if<JntArray>(&ref_in)) {
        if (q_ref->rows() == 0) {
            return Result::MoveInput;
        }

        for (unsigned int i = 0; i < q_ref->rows(); ++i) {
            if (!std::isfinite((*q_ref)(i))) {
                return Result::ParameterNanOrInf;
            }
        }

        if (hardware_ != nullptr) {
            JntArray q_curr = hardware_->GetPosition();
            if (q_curr.rows() != q_ref->rows()) {
                return Result::UnmatchedJointsNumber;
            }
        }

        q_cmd = *q_ref;
        return Result::NoError;
    }

    // 分支2: 笛卡尔空间参考值 — 通过逆运动学转为关节角
    if (auto* frame_ref = std::get_if<Frame>(&ref_in)) {
        if (hardware_ == nullptr) {
            return Result::ParameterPointerEqualsNullptr;
        }
        if (model_ == nullptr) {
            return Result::ParameterPointerEqualsNullptr;
        }

        JntArray q_curr = hardware_->GetPosition();
        if (q_curr.rows() == 0) {
            return Result::JointStateError;
        }

        JntArray q_out;
        q_out.resize(q_curr.rows());
        Result ik_res = model_->InverseKinematics(q_curr, *frame_ref, q_out);
        if (ik_res != Result::NoError) {
            return ik_res;
        }

        for (unsigned int i = 0; i < q_out.rows(); ++i) {
            if (!std::isfinite(q_out(i))) {
                return Result::IkCalcFail;
            }
        }

        q_cmd = q_out;
        return Result::NoError;
    }

    return Result::MoveUnknown;
}

// 正常控制仅在真实 CST 接管确认之后运行。
Result JointImpedanceController::UpdateCmd(const JntArray& q_des) {
    std::lock_guard<std::mutex> lock(mutex_);
    auto rc=CheckLoaded();
    if (rc!=Result::NoError) return rc;
    if (!active_) return Result::JointStateError;
    try {
        TorqueControlFeedback fb;
        const auto previous_sample=last_sample_us_;
        rc=ReadFreshFeedback(fb,false);
        first_update_=false;
        if (rc!=Result::NoError) return StopOnFailure(rc);
        rc=CheckMode(fb,CST_MODE);
        if (rc!=Result::NoError) return StopOnFailure(rc);
        // 保留检查顺序和停机策略。超限先发安全停止，再将同一个反馈样本的
        // 诊断投递到固定 RT 事件队列，后台线程格式化；正常周期不输出日志。
        auto reportForceFailure=[&](LogEventType phase, const JntArray* checked,
                                    const Eigen::VectorXd* requested) -> Result {
            const auto result=StopOnFailure(Result::ForceLimit);
            const auto& cfg=identified_->config();
            const auto& s=fb.sample;
            const bool actual=phase==LogEventType::ImpedanceForceActual;
            auto send=[&](LogEventType type,size_t i,double v,double a,double b) {
                emitLogEvent(type,LogModule::JointImpedanceController,
                             static_cast<int>(Result::ForceLimit),static_cast<int>(i),v,a,b);
            };
            // 实测超限位于模型计算之前；安全停止之后才尝试为同一快照补算
            // 各分量。若状态或模型无法计算，使用 nan 标记，不使用旧周期缓存。
            if (actual && !requested) {
                try {
                    requested=&identified_->computeTorque(s.position.data,s.velocity.data,q_des.data);
                } catch (...) {}
            }
            const double unavailable=std::numeric_limits<double>::quiet_NaN();
            for (size_t i=0;i<cfg.jointNames.size();++i) {
                const double limit=actual ? std::min(live_limits_[i].effort,cfg.torqueLimit[i]) : cfg.torqueLimit[i];
                const double observed=actual ? s.torque(i) : (*checked)(i);
                if (std::abs(observed)<=limit) continue;
                const double last=last_torque_.rows()==cfg.jointNames.size() ? last_torque_(i) : unavailable;
                send(phase,i,observed,actual ? last : s.torque(i),limit);
                send(LogEventType::ImpedanceForceState,i,s.position(i),q_des(i),s.velocity(i));
                const double spring=cfg.kp[i]*(q_des(i)-s.position(i));
                send(LogEventType::ImpedanceForceComponents,i,
                     requested ? identified_->rigidTorque()[i] : unavailable,
                     requested ? identified_->frictionTorque()[i] : unavailable,spring);
                send(LogEventType::ImpedanceForceDamping,i,
                     requested ? -identified_->lastEffectiveDamping()[i]*s.velocity(i) : unavailable,
                     requested ? (*requested)[i] : unavailable,last);
            }
            return result;
        };
        rc=ValidateState(fb,q_des);
        if (rc==Result::ForceLimit) return reportForceFailure(LogEventType::ImpedanceForceActual,nullptr,nullptr);
        if (rc!=Result::NoError) return StopOnFailure(rc);
        if (fb.sample.source_time_us==previous_sample) return Result::NoError;
        JntArray tau;
        const auto& requested=identified_->computeTorque(fb.sample.position.data,fb.sample.velocity.data,q_des.data);
        tau.data=requested;
        // 诊断读取的是实际生效的有量纲阻尼，不把阻尼比当作 Nm*s/rad。
        K_d_.data=identified_->lastEffectiveDamping();
        // 保留原正式控制器的超限拒绝策略，不以限幅掩盖模型异常。
        rc=ValidateTorqueCommand(tau);
        if (rc==Result::ForceLimit) return reportForceFailure(LogEventType::ImpedanceForceRequested,&tau,&requested);
        if (rc!=Result::NoError) return StopOnFailure(rc);
        const auto& cfg=identified_->config();
        const double dt=cycle_us_*1e-6;
        for (unsigned int i=0;i<tau.rows();++i) {
            const double step=cfg.torqueRateLimit[i]*dt;
            tau(i)=std::clamp(tau(i),last_torque_(i)-step,last_torque_(i)+step);
        }
        rc=ValidateTorqueCommand(tau);
        if (rc==Result::ForceLimit) return reportForceFailure(LogEventType::ImpedanceForceLimited,&tau,&requested);
        if (rc!=Result::NoError) return StopOnFailure(rc);
        if (hardware_->SafetyStopRequested()) return StopOnFailure(Result::LostHeartbeat);
        hardware_->SetTorque(tau);
        last_torque_=tau;
        return Result::NoError;
    } catch (...) {
        return StopOnFailure(Result::JointStateError);
    }
}

Result JointImpedanceController::SetStiffness(const JntArray& K) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!identified_) return Result::ResourceUnavailable;
    try { identified_->setGains(K.data,identified_->config().kd); K_p_=K; return Result::NoError; }
    catch (...) { return Result::IllegalParameter; }
}
Result JointImpedanceController::SetDamping(const JntArray& D) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!identified_) return Result::ResourceUnavailable;
    try { identified_->setGains(K_p_.data,D.data); K_d_=D; return Result::NoError; }
    catch (...) { return Result::IllegalParameter; }
}
Result JointImpedanceController::SetDampingRatio(const JntArray& ratio) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!identified_) return Result::ResourceUnavailable;
    try { identified_->setDampingRatio(ratio.data); return Result::NoError; }
    catch (...) { return Result::IllegalParameter; }
}
JntArray JointImpedanceController::GetDampingRatio() const {
    std::lock_guard<std::mutex> lock(mutex_);
    JntArray result;
    if (identified_) result.data=identified_->config().dampingRatio;
    return result;
}
JntArray JointImpedanceController::GetStiffness() const {
    std::lock_guard<std::mutex> lock(mutex_); return K_p_;
}
JntArray JointImpedanceController::GetDamping() const {
    std::lock_guard<std::mutex> lock(mutex_); return K_d_;
}
Result JointImpedanceController::SetFrictionScale(double scale) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!identified_) return Result::ResourceUnavailable;
    try { identified_->setFrictionScale(scale); return Result::NoError; }
    catch (...) { return Result::IllegalParameter; }
}
Result JointImpedanceController::SetFrictionDeadband(const JntArray& lo,const JntArray& hi) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!identified_) return Result::ResourceUnavailable;
    try { identified_->setFrictionDeadband(lo.data,hi.data); return Result::NoError; }
    catch (...) { return Result::IllegalParameter; }
}
Result JointImpedanceController::SetFrictionDeadbandEnabled(bool enabled) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!identified_) return Result::ResourceUnavailable;
    try { identified_->setFrictionDeadbandEnabled(enabled); return Result::NoError; }
    catch (...) { return Result::IllegalParameter; }
}
Result JointImpedanceController::SetGravityPreloadErrorLimit(const JntArray& limit) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!identified_ || active_ || limit.rows()!=identified_->config().jointNames.size() ||
        !limit.data.allFinite() || (limit.data.array()<=0).any() ||
        (limit.data.array()>identified_->config().torqueLimit.array()).any()) return Result::IllegalParameter;
    preload_error_limit_=limit;
    return Result::NoError;
}

Result JointImpedanceController::SetInertia(const JntArray& M) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (M.rows() == 0) {
        return Result::MoveInput;
    }
    for (unsigned int i = 0; i < M.rows(); ++i) {
        if (!std::isfinite(M(i)) || M(i) <= 0.0) {
            return Result::ParameterNanOrInf;
        }
    }
    M_ = M;
    return Result::NoError;
}

Result JointImpedanceController::SetTorqueOffset(const JntArray& tau_offset) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (tau_offset.rows() == 0) {
        return Result::MoveInput;
    }
    for (unsigned int i = 0; i < tau_offset.rows(); ++i) {
        if (!std::isfinite(tau_offset(i))) {
            return Result::ParameterNanOrInf;
        }
    }
    tau_offset_ = tau_offset;
    return Result::NoError;
}

Result JointImpedanceController::SetDt(double dt) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (dt <= 0.0 || !std::isfinite(dt)) {
        return Result::IllegalParameter;
    }
    dt_ = dt;
    return Result::NoError;
}

} // namespace rocos
