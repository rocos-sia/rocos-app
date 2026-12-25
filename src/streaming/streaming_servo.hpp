#pragma once
#include "../motion_interface.hpp"
#include "../servo_motion_interface.hpp"
#include "../hardware_interface.hpp"
#include "streaming_session.hpp"
#include "online_target_generator.hpp"

namespace rocos::stream {
class StreamingServo final : public MotionInterface, public ServoMotionInterface {
    HardwareInterface& hw_;
    std::shared_ptr<Session> session_;
    Generator gen_;
    Snapshot state_;
    // Backward differences of committed CSP positions are distinct from
    // the analytic state used to seed Ruckig.
    Joints sampled_v_{}, sampled_a_{}, pending_v_{}, pending_a_{};
    FeedbackSnapshot feedback_;
    JntArray command_, coupled_;
    uint64_t last_source_ = 0;
    bool advanced_ = false, repeat_ = false;
    Result fault(Reason, Result);

  public:
    StreamingServo(HardwareInterface&, ModelInterface&, std::shared_ptr<Session>);
    Result Reset() override;
    Result ValidateParameters() const override;
    Result GenerateRef(Reference&) override;
    void CompleteCycle(Result) override;
    Result Stop() override {
        session_->stop(Reason::Stop);
        return Result::NoError;
    }
    void Abort() override {
        session_->stop(Reason::Stop);
        session_->closed = true;
    }
    bool CanStop() const override { return true; }
    bool CanPause() const override { return false; }
    bool CanResume() const override { return false; }
    Result Pause() override { return Result::FunctionNotSupported; }
    Result Resume() override { return Result::FunctionNotSupported; }
};
Limits ReadLimits(HardwareInterface&, ModelInterface&, const Config&);
}  // namespace rocos::stream
