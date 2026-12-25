// Copyright 2021, Yang Luo"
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

#include "feedback_validation.hpp"
#include "robot.hpp"
#include "tool_calibration.hpp"
#include "streaming/streaming_servo.hpp"
#ifdef ROCOS_ENABLE_TRACE
#include "trace/recorder.hpp"
#endif

#include <yaml-cpp/yaml.h>

#include <boost/sml.hpp>
#include <cctype>
#include <chrono>
#include <cmath>
#include <fstream>
#include <filesystem>
#include <type_traits>
#include <sstream>

#include "cartesian_impedance_controller.hpp"
#include "hardware.hpp"
#include "joint_admittance_controller.hpp"
#include "joint_impedance_controller.hpp"
#include "model.hpp"
#include "move_circle.hpp"
#include "move_circle_offline.hpp"  // v3.0 离线圆弧规划 + 全轨迹 IK 验证版本
#include "move_hold.hpp"
#include "move_jog.hpp"
#include "move_joint.hpp"
#include "move_line.hpp"          // v3.0 保留，原有在线规划版本
#include "move_line_offline.hpp"  // v3.0 离线规划 + 全轨迹 IK 验证版本
#include "move_null_jog.hpp"
#include "move_svd_jog.hpp"
#include "move_servo.hpp"
#include "position_command_validation.hpp"
#include "position_controller.hpp"
#include "realtime_thread.hpp"
#include "zero_force_drag_controller.hpp"

namespace {
    // 状态定义
    class ERROR_STATE {
    }; // 0 错误状态，任何状态发生错误都转到这个状态[初始状态]
    class IDLE {
    }; // 1 空闲状态，机器人传感器与执行器就绪，等待使能命令
    class STOPPED {
    }; // 2 停止状态，机器人上使能，不会动
    class RCI {}; // 已使能的外部控制待命态
    class RUNNING {
    }; // 3 运行状态，机器人正在执行运动
    class PAUSED {
    }; // 4 暂停状态，机器人暂停在当前位置，等待继续或停止命令
    class SERVOING {
    }; // 5 伺服状态，用于高速udp伺服指令发送

    // class IDENTIFYING {};  // 动力学参数辨识状态，从STOPPED进入，辨识完成回到STOPPED

    // 中间状态定义
    class ENABLING {
    }; // 6  正在上使能状态
    class DISABLING {
    }; // 7  正在下使能状态
    class STARTING {
    }; // 8  正在启动状态，机器人正在启动
    class STOPPING {
    }; // 9  正在停止状态，机器人正在停止
    class PAUSING {
    }; // 10 正在暂停状态
    class RESUMING {
    }; // 11 正在恢复状态
    class RESETTING {
    }; // 12 正在复位状态，机器人正在复位

    // 机器人事件定义
    struct EventRunning {
    }; // 机器人开始运行事件
    struct EventAtTarget {
    }; // 机器人到达目标事件
    struct EventStopped {
    }; // 机器人已停止事件
    struct EventEnabled {
    }; // 机器人已上使能事件
    struct EventDisabled {
    }; // 机器人已下使能事件
    struct EventErrorOccurred {
        rocos::Result reason{rocos::Result::Fatal};
    }; // 发生错误
    struct EventStartFailedReq {
        rocos::Result reason{rocos::Result::Fatal};
    }; // 启动失败请求
    struct EventPauseFailed {
        rocos::Result reason{rocos::Result::Fatal}; //TODO: 暂停失败很危险，应该删除 by think
    };

    struct EventSuccessed {
    };

    // 指令事件定义
    struct EventEnableReq {
    }; // 上使能请求
    struct EventDisableReq {
    }; // 下使能请求
    struct EventStartReq {
    }; // 启动请求
    struct EventStopReq {
    }; // 停止请求
    struct EventPauseReq {
    }; // 暂停请求
    struct EventResumeReq {
    }; // 继续请求
    struct EventServoReq {
    }; // 伺服请求
    struct EventRciEnable {};
    struct EventRciClose {};
    struct EventResetReq {
    }; // 恢复请求

    std::string joinNames(const std::vector<std::string> &names) {
        std::ostringstream oss;
        for (size_t i = 0; i < names.size(); ++i) {
            if (i > 0) oss << ", ";
            oss << names[i];
        }
        return oss.str();
    }

    std::string joinDriveIds(const std::vector<int32_t> &ids) {
        std::ostringstream oss;
        for (size_t i = 0; i < ids.size(); ++i) {
            if (i > 0) oss << ", ";
            oss << ids[i];
        }
        return oss.str();
    }

    rocos::Twist rotateTwist(const rocos::Twist &twist, const rocos::Rotation &rotation) {
        return rocos::Twist(rotation * twist.vel, rotation * twist.rot);
    }

    namespace sml = boost::sml;

    const auto action_stopped = [](rocos::Robot &robot) { robot.on_fsm_stopped(); };
    const auto action_rci = [](rocos::Robot &robot) { robot.on_fsm_rci(); };
    const auto return_rci = [](rocos::Robot &robot) { return robot.ResumeRciAfterStop(); };
    const auto disable_after_stop = [](rocos::Robot &robot) { return robot.DisableAfterStop(); };
    const auto return_stopped = [](rocos::Robot &robot) {
        return !robot.ResumeRciAfterStop() && !robot.DisableAfterStop();
    };
    const auto action_starting = [](rocos::Robot &robot) { robot.on_fsm_starting(); };
    const auto action_running = [](rocos::Robot &robot) { robot.on_fsm_running(); }; //TODO：目前没有任何处理
    const auto action_pausing = [](rocos::Robot &robot) { robot.on_fsm_pausing(); };
    const auto action_resuming = [](rocos::Robot &robot) { robot.on_fsm_resuming(); };
    const auto action_stopping = [](rocos::Robot &robot) { robot.on_fsm_stopping(); };
    const auto action_resetting = [](rocos::Robot &robot) { robot.on_fsm_resetting(); };
    const auto action_enabling = [](rocos::Robot &robot) { robot.on_fsm_enabling(); };
    const auto action_disabling = [](rocos::Robot &robot) { robot.on_fsm_disabling(); };
    const auto action_servoing = [](rocos::Robot &robot) { robot.on_fsm_servoing(); };
    const auto action_error = [](rocos::Robot &robot) { robot.on_fsm_error(); }; //TODO: 进入错误状态时的必要处理

    struct StateMachine {
        auto operator()() const noexcept {
            using namespace sml;
            return make_transition_table(
                // 初始化
                *state<class ERROR_STATE> + event<EventResetReq> = state<class RESETTING>, // 0 ERROR_STATE->RESETTING
                // state<class ERROR_STATE> + event<EventStopReq> = state<class STOPPING>, //   ERROR_STATE->STOPPING
                state<class ERROR_STATE> + sml::on_entry<_> / action_error, //   ERROR_STATE->RESETTING

                state<class IDLE> + event<EventEnableReq> = state<class ENABLING>, // 1 IDLE->ENABLING

                state<class STOPPED> + sml::on_entry<_> / action_stopped, // 2 STOPPED->DISABLING
                state<class STOPPED> + event<EventDisableReq> = state<class DISABLING>, // 2 STOPPED->DISABLING
                state<class STOPPED> + event<EventStartReq> = state<class STARTING>, //   STOPPED->STARING
                state<class STOPPED> + event<EventServoReq> = state<class SERVOING>, //   STOPPED->SERVOING

                state<class STOPPED> + event<EventRciEnable> = state<class RCI>,
                state<class RCI> + sml::on_entry<_> / action_rci,
                state<class RCI> + event<EventServoReq> = state<class SERVOING>,
                state<class RCI> + event<EventRciClose> = state<class STOPPED>,
                state<class RCI> + event<EventDisableReq> = state<class DISABLING>,
                state<class RCI> + event<EventErrorOccurred> = state<class ERROR_STATE>,

                state<class RUNNING> + sml::on_entry<_> / action_running, // 3 RUNNING
                state<class RUNNING> + event<EventStopped> = state<class STOPPED>,
                //todo     EventAtTarget不是必要的应该直接success
                state<class RUNNING> + event<EventAtTarget> = state<class STOPPED>,
                state<class RUNNING> + event<EventSuccessed> = state<class STOPPED>, //   RUNNING->STOPPED

                state<class RUNNING> + event<EventPauseReq> = state<class PAUSING>, //   RUNNING->PAUSING
                state<class RUNNING> + event<EventStopReq> = state<class STOPPING>, //   RUNNING->STOPPING

                state<class PAUSED> + event<EventResumeReq> = state<class RESUMING>, // 4 PAUSED->RESUMING
                state<class PAUSED> + event<EventStopReq> = state<class STOPPING>, //   PAUSED->STOPPING

                state<class SERVOING> + sml::on_entry<_> / action_servoing, // 5 SERVOING
                state<class SERVOING> + event<EventStopReq> = state<class STOPPING>, //   SERVOING->STOPPING
                state<class SERVOING> + event<EventSuccessed> [return_rci] = state<class RCI>,
                state<class SERVOING> + event<EventSuccessed> [disable_after_stop] = state<class DISABLING>,
                state<class SERVOING> + event<EventSuccessed> [return_stopped] = state<class STOPPED>, //   SERVOING->STOPPED（安全兜底）

                state<class ENABLING> + sml::on_entry<_> / action_enabling, // 6 ENABLING
                state<class ENABLING> + event<EventEnabled> = state<class STOPPED>, // 6 ENABLING->STOPPED

                state<class DISABLING> + sml::on_entry<_> / action_disabling, // 7 DISABLING
                state<class DISABLING> + event<EventDisabled> = state<class IDLE>, //   DISABLING->IDLE


                state<class STARTING> + sml::on_entry<_> / action_starting, // 8 STARTING
                state<class STARTING> + event<EventAtTarget> = state<class STOPPED>,
                state<class STARTING> + event<EventStartFailedReq> = state<class STOPPED>,
                state<class STARTING> + event<EventRunning> = state<class RUNNING>, //   STARTING->RUNNING

                state<class STOPPING> + sml::on_entry<_> / action_stopping, // 9 STOPPING
                state<class STOPPING> + event<EventStopped> [return_rci] = state<class RCI>,
                state<class STOPPING> + event<EventStopped> [disable_after_stop] = state<class DISABLING>,
                state<class STOPPING> + event<EventStopped> [return_stopped] = state<class STOPPED>,
                state<class STOPPING> + event<EventSuccessed> [return_rci] = state<class RCI>,
                state<class STOPPING> + event<EventSuccessed> [disable_after_stop] = state<class DISABLING>,
                state<class STOPPING> + event<EventSuccessed> [return_stopped] = state<class STOPPED>, //   STOPPING->STOPPED

                state<class PAUSING> + sml::on_entry<_> / action_pausing, // 10 PAUSING->RESUMING
                // TODO                这个地方应该是success
                state<class PAUSING> + event<EventStopped> = state<class PAUSED>,
                state<class PAUSING> + event<EventStopReq> = state<class STOPPING>,
                state<class PAUSING> + event<EventPauseFailed> = state<class RUNNING>, //TODO：暂停失败退回RUNNING是否合适？
                state<class PAUSING> + event<EventSuccessed> = state<class PAUSED>, //TODO: 为什么需要Successed
                //   PAUSING->PAUSED

                state<class RESUMING> + sml::on_entry<_> / action_resuming, // 11 RESUMING
                state<class RESUMING> + event<EventRunning> = state<class RUNNING>,
                state<class RESUMING> + event<EventStopReq> = state<class STOPPING>,
                state<class RESUMING> + event<EventSuccessed> = state<class RUNNING>, //    RESUMING->RUNNING

                state<class RESETTING> + sml::on_entry<_> / action_resetting, // 12 RESETTING
                state<class RESETTING> + event<EventDisabled> = state<class IDLE>, // 启动初始化完成后保持下使能空闲态


                // ANY STATE JUMP TO ERROR_STATE
                state<class ERROR_STATE> + event<EventErrorOccurred> = state<class ERROR_STATE>, // 0
                state<class IDLE> + event<EventErrorOccurred> = state<class ERROR_STATE>, // 1
                state<class STOPPED> + event<EventErrorOccurred> = state<class ERROR_STATE>, // 2
                state<class RUNNING> + event<EventErrorOccurred> = state<class ERROR_STATE>, // 3
                state<class PAUSED> + event<EventErrorOccurred> = state<class ERROR_STATE>, // 4
                state<class SERVOING> + event<EventErrorOccurred> = state<class ERROR_STATE>, // 5
                state<class ENABLING> + event<EventErrorOccurred> = state<class ERROR_STATE>, // 6
                state<class DISABLING> + event<EventErrorOccurred> = state<class ERROR_STATE>, // 7
                state<class STARTING> + event<EventErrorOccurred> = state<class ERROR_STATE>, // 8
                state<class STOPPING> + event<EventErrorOccurred> = state<class ERROR_STATE>, // 9
                state<class PAUSING> + event<EventErrorOccurred> = state<class ERROR_STATE>, // 10
                state<class RESUMING> + event<EventErrorOccurred> = state<class ERROR_STATE>, // 11
                state<class RESETTING> + event<EventErrorOccurred> = state<class ERROR_STATE> // 12
            );
        }
    };
} // namespace

namespace rocos {
    class Robot::Impl {
    public:
        explicit Impl(Robot &owner)
#ifdef ROCOS_ENABLE_TRACE
            : sm_{owner, changes_} {
#else
            : sm_{owner} {
#endif
        }

        // 运动线程与 HTTP 线程都会触发事件，必须串行化处理。
        // 用递归锁：action 回调（on_entry）内会再次调用 process_event（如 ENABLING
        // 进入时 on_fsm_enable 再触发 EventSuccess），属同线程重入，普通锁会死锁。
        template<typename Event>
        bool process_event(const Event &event) {
            // 外部启动/使能等命令与工具事务互斥；实时状态读取和故障事件不等待磁盘。
            std::unique_lock<std::recursive_mutex> command_lock(command_mtx_, std::defer_lock);
            if constexpr (std::is_same_v<Event, EventStartReq> || std::is_same_v<Event, EventServoReq> ||
                          std::is_same_v<Event, EventResumeReq> || std::is_same_v<Event, EventEnableReq> ||
                          std::is_same_v<Event, EventDisableReq> || std::is_same_v<Event, EventResetReq> ||
                          std::is_same_v<Event, EventRciEnable> || std::is_same_v<Event, EventRciClose>) {
                command_lock.lock();
            }
            std::lock_guard<std::recursive_mutex> lock(mtx_);
#ifdef ROCOS_ENABLE_TRACE
            changes_.event = sml::aux::get_type_name<Event>();
            changes_.code = 0;
            if constexpr (std::is_same_v<Event, EventErrorOccurred> ||
                          std::is_same_v<Event, EventStartFailedReq> ||
                          std::is_same_v<Event, EventPauseFailed>) {
                changes_.code = static_cast<int>(event.reason);
            }
            const bool accepted = sm_.process_event(event);
            if (!accepted) changes_.record(changes_.state, changes_.state, false);
            return accepted;
#else
            return sm_.process_event(event);
#endif
        }

        template<typename TState>
        bool is(const TState &s) const {
            std::lock_guard<std::recursive_mutex> lock(mtx_);
            return sm_.is(s);
        }

        std::unique_lock<std::recursive_mutex> lock() const { return std::unique_lock<std::recursive_mutex>(command_mtx_); }
        std::unique_lock<std::recursive_mutex> lockState() const { return std::unique_lock<std::recursive_mutex>(mtx_); }

    private:
#ifdef ROCOS_ENABLE_TRACE
        trace::StateLogger changes_;
        sml::sm<StateMachine, sml::logger<trace::StateLogger>> sm_;
#else
        sml::sm<StateMachine> sm_;
#endif
        mutable std::recursive_mutex command_mtx_; // 工具事务与外部状态切换命令的门闩
        mutable std::recursive_mutex mtx_; // 保护状态机的并发访问（允许同线程重入）
    };

#pragma region 状态机action处理函数

    void Robot::on_fsm_enabling() {
        log_ptr_->info("Robot enable requested.");

        if (!IsDisabled()) {
            log_ptr_->error("Enable requires all drives disabled.");
            hardware->RequestSafetyStop();
            impl_->process_event(EventErrorOccurred{Result::JointStateError});
            return;
        }
        const auto prepared=prepareDisabledCsp();
        if (prepared!=Result::NoError) {
            Logger::logCode(LogLevel::Error,"Robot",static_cast<int>(prepared),"Enable rejected: disabled CSP preparation failed: {}.",static_cast<int>(prepared));
            hardware->RequestSafetyStop();
            impl_->process_event(EventErrorOccurred{prepared});
            return;
        }
        try { setEnabled(); }
        catch (...) {
            hardware->RequestSafetyStop();
            impl_->process_event(EventErrorOccurred{});
            return;
        }

        if (IsEnabled() && hardware->VerifyCspState(true,simulated_master_)==Result::NoError) {
            log_ptr_->info("Robot enable confirmed in CSP; transitioning to STOPPED.");
            impl_->process_event(EventEnabled{});
            // MoveHold 已由 STOPPED 入口建立后才启动实时控制。
            startControlThread();
        } else {
            hardware->RequestSafetyStop();
            log_ptr_->error("Robot enable/CSP was not confirmed; transitioning to ERROR_STATE.");
            if (const auto* drives = dynamic_cast<const Hardware*>(hardware.get())) {
                drives->LogDriveStatus();
            }
            impl_->process_event(EventErrorOccurred{Result::JointStateError});
        }
    }

    void Robot::on_fsm_disabling() {
        servo_watchdog_armed_.store(false);
        FinishRciControl();
        log_ptr_->info("Robot disable requested.");

        setDisabled();
        if (IsDisabled()) {
            log_ptr_->info("Robot disable confirmed; transitioning to IDLE.");
            impl_->process_event(EventDisabled{});
        } else {
            log_ptr_->error("Robot disable was not confirmed; transitioning to ERROR_STATE.");
            impl_->process_event(EventErrorOccurred{Result::JointStateError});
        }
    }

    void Robot::on_fsm_starting() {
        // 此处确认启动成功并转入 RUNNING。
        auto rc = data_ready_callback_();
        if (rc != Result::NoError) {
            if (rc == Result::PlanFinished) {
                log_ptr_->info("Robot is already at the requested target; no motion is required.");
                impl_->process_event(EventAtTarget{});
                return;
            }

            Logger::logCode(LogLevel::Error, "Robot", static_cast<int>(rc), "Motion start failed: result={}, state={}, enabled={}; returning to STOPPED.",
                            static_cast<int>(rc), GetStateString(), IsEnabled());
            impl_->process_event(EventStartFailedReq{rc});


            return;
        }


        // 控制线程已在 on_fsm_enable 中创建，此处直接复用
        impl_->process_event(EventRunning{});
    }

    void Robot::on_fsm_running() {
        emitLogEvent(LogEventType::EnteredRunning, LogModule::Robot, 0, -1, 0, 0, 0, LogLevel::Info);

    }

    void Robot::on_fsm_stopping() {

        Result rc = Result::Fatal;
        {
            std::lock_guard<std::mutex> lock(mtx_);
            rc = executor->Stop();
        }
        if (rc == Result::NoError) {
            log_ptr_->info("Motion stop request accepted.");
        } else {
            Logger::logCode(LogLevel::Error, "Robot", static_cast<int>(rc), "Motion stop request failed: result={}, state={}; transitioning to ERROR_STATE.",
                            static_cast<int>(rc), GetStateString());
            impl_->process_event(EventErrorOccurred{rc});
        }

    }

    void Robot::on_fsm_pausing() {
        // PAUSING 进入：确认暂停并转入 PAUSED。
        Result rc = Result::Fatal;
        {
            std::lock_guard<std::mutex> lock(mtx_);
            rc = executor->Pause();
        }
        if (rc == Result::NoError) {
            log_ptr_->info("Motion pause request accepted.");
        } else {
            //TODO: 暂停失败  这块我感觉不允许失败 by think
            Logger::logCode(LogLevel::Error, "Robot", static_cast<int>(rc), "Motion pause request failed: result={}, state={}; returning to RUNNING.",
                            static_cast<int>(rc), GetStateString());
            impl_->process_event(EventPauseFailed{rc});
        }

    }

    void Robot::on_fsm_resuming() {
        // CONTINUING 进入：确认继续并转回 RUNNING。
        Result rc = Result::Fatal;
        {
            std::lock_guard<std::mutex> lock(mtx_);
            rc = executor->Resume();
        }
        if (rc == Result::NoError) {
            log_ptr_->info("Motion resume request accepted; transitioning to RUNNING.");
            impl_->process_event(EventRunning{});
        } else {
            Logger::logCode(LogLevel::Error, "Robot", static_cast<int>(rc), "Motion resume request failed: result={}, state={}.",
                            static_cast<int>(rc), GetStateString());
        }

    }
    void Robot::on_fsm_identify() {

    }

    void Robot::on_fsm_error() {
      if (!fsm_error_entered_once_) {
        // FSM 的初始状态就是 ERROR_STATE，构造时 on_entry 会进入一次；
        // 这不是真正的错误，只做标记，避免打印误导性的“机器人进入ERROR”。
        fsm_error_entered_once_ = true;
        return;
      }
      servo_watchdog_armed_.store(false);
      FinishRciControl();
      emitLogEvent(LogEventType::EnteredError, LogModule::Robot, 0);
      {
        std::lock_guard<std::mutex> lock(mtx_);
        if (hardware) {
          hardware->RequestSafetyStop();
        }
        if (motion) {
          if (auto* servo = dynamic_cast<MoveServo*>(motion.get())) {
              last_servo_status_ = servo->GetStatus();
              servo->Abort();
          } else if (auto* stream = dynamic_cast<ServoMotionInterface*>(motion.get())) stream->Abort();
          else motion->Stop();
        }
      }
    }
    void Robot::on_fsm_rci() {
        on_fsm_stopped(); // 保留最终下发参考并回收已结束的伺服会话。
        log_ptr_->info("Robot entered RCI; holding reference and waiting for external control.");
    }

    bool Robot::ResumeRciAfterStop() const {
        return rci_session_ && !rci_closing_ && !disable_after_stop_;
    }

    void Robot::on_fsm_stopped() {
      const bool was_rci_enabled = rci_enabled_.load();
      servo_watchdog_armed_.store(false);
      FinishRciControl();
      if (!impl_->is(sml::state<class RCI>))
          emitLogEvent(LogEventType::EnteredStopped, LogModule::Robot, 0, -1, 0, 0, 0, LogLevel::Info);

      {
        std::lock_guard<std::mutex> lock(mtx_);
        // CSP 已使能时保持 Target Position；下使能或力矩模式使用反馈位置。
        const bool hold_command = (was_rci_enabled || IsEnabled()) && hardware->GetOutputSnapshot().mode == 8;
        auto hold = hold_command ? hardware->GetCmdPosition() : hardware->GetPosition();
        if (hold.rows() != static_cast<unsigned int>(model->GetJointNum()) ||
            !hold.data.allFinite()) {
            throw std::runtime_error("Invalid position target when entering STOPPED");
        }
        if (auto* servo = dynamic_cast<MoveServo*>(motion.get())) {
            last_servo_status_ = servo->GetStatus();
        }
        motion = std::make_unique<MoveHold>(hold);
        executor->SwitchMotion(motion.get());

      }

    }

    // 在控制线程已退出且外部命令串行化时调用；不执行任何上使能动作。
    Result Robot::prepareDisabledCsp() {
        if (!hardware || !model || !executor) return Result::ParameterPointerEqualsNullptr;
        try {
            // 锁存安全停止，阻止旧控制器析构时重新下发旧力矩/模式。
            hardware->RequestSafetyStop();
            {
                std::lock_guard<std::mutex> lock(mtx_);
                if (motion) {
                    motion->Reset();
                    executor->SwitchMotion(nullptr);
                    motion.reset();
                }
                if (controller && !controller->Reset()) return Result::JointStateError;
                executor->SwitchController(nullptr);
                controller.reset();
            }
            const auto cleared=hardware->ClearFault();
            if (cleared!=Result::NoError || !IsDisabled())
                return cleared==Result::NoError ? Result::JointStateError : cleared;
            FeedbackSnapshot sample;
            auto rc=hardware->ReadFeedbackSnapshot(sample);
            if (rc==Result::NoError) rc=ValidateFeedback(*model,*hardware,sample);
            if (rc!=Result::NoError) return rc;
            JntArray hold;
            rc=hardware->PrepareCspHold(hold,simulated_master_);
            if (rc!=Result::NoError) return rc;
            auto position=std::make_unique<PositionController>();
            rc=position->SetModel(model.get()); if (rc!=Result::NoError) return rc;
            rc=position->SetHardware(hardware.get()); if (rc!=Result::NoError) return rc;
            // 失败时先锁存安全停止，禁止临时控制器析构重新写输出。
            rc=position->PrimePreparedHold(hold);
            if (rc!=Result::NoError) { hardware->RequestSafetyStop(); return rc; }
            auto new_motion=std::make_unique<MoveHold>(hold);
            {
                std::lock_guard<std::mutex> lock(mtx_);
                controller=std::move(position);
                motion=std::move(new_motion);
                executor->SwitchController(controller.get());
                executor->SwitchMotion(motion.get());
                work_mode_="position";
            }
            if (hardware->VerifyCspState(false,simulated_master_)!=Result::NoError)
                return Result::JointStateError;
            return Result::NoError;
        } catch (const std::exception& e) {
            hardware->RequestSafetyStop();
            log_ptr_->error("Disabled CSP recovery failed: {}",e.what());
            return Result::JointStateError;
        }
    }

    void Robot::on_fsm_resetting() {
        servo_watchdog_armed_.store(false);
        log_ptr_->info("Robot entered RESETTING; recover disabled CSP hold.");
        const auto rc=prepareDisabledCsp();
        if (rc!=Result::NoError) {
            hardware->RequestSafetyStop();
            Logger::logCode(LogLevel::Error,"Robot",static_cast<int>(rc),"ResetFault safe CSP recovery failed: {}; remaining in ERROR_STATE.",static_cast<int>(rc));
            impl_->process_event(EventErrorOccurred{rc});
            return;
        }
        log_ptr_->info("ResetFault completed; position mode, current pose preloaded, outputs cleared; remaining disabled in IDLE.");
        impl_->process_event(EventDisabled{});
    }

    void Robot::on_fsm_servoing() {
        log_ptr_->info("Robot entered SERVOING.");
        if (data_ready_callback_) {
            Result rc = data_ready_callback_();
            if (rc != Result::NoError && rc != Result::PlanFinished) {
                Logger::logCode(LogLevel::Error, "Robot", static_cast<int>(rc), "Servo motion initialization failed: result={}.", static_cast<int>(rc));
                impl_->process_event(EventErrorOccurred{rc});
            }
        }
    }

#pragma endregion

    void Robot::startControlThread() {

      stopControlThread();

        watchdog_running_.store(true);
        control_thread_alive_.store(true);
        last_control_progress_ns_.store(ServoSession::Now());
        watchdog_thread_=std::thread([this] {
            ScopedLogContext log_scope(log_context_);
            pthread_setname_np(pthread_self(), "rocos_watchdog");
            const auto scheduling = ConfigureRealtimeThread(21);
            if (scheduling.ready()) log_ptr_->info("Watchdog scheduling: {}", scheduling.description());
            else log_ptr_->warn("Watchdog realtime scheduling unavailable: {}", scheduling.description());
            const int64_t timeout=int64_t(hardware->GetDt())*servo_settings_.max_missing_cycles*1000;
            while (watchdog_running_.load()) {
                if (servo_watchdog_armed_.load() && timeout>0 &&
                    (!control_thread_alive_.load() ||
                     ServoSession::Now()-last_control_progress_ns_.load()>timeout)) {
                    hardware->RequestSafetyStop();
                    if (!control_thread_alive_.load())
                        impl_->process_event(EventErrorOccurred{Result::LostHeartbeat});
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
        });
        control_thread_ = std::thread([this]() {
        ScopedLogContext log_scope(log_context_);
            pthread_setname_np(pthread_self(), "rocos_control");
            const auto scheduling = ConfigureRealtimeThread(20);
            if (scheduling.ready()) log_ptr_->info("Control scheduling: {}", scheduling.description());
            else log_ptr_->warn("Control realtime scheduling unavailable: {}", scheduling.description());
            bindRtLogProducer(rt_log_producer_.get());
            const auto monotonic_us = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            setRtLogClock(static_cast<uint64_t>(logNowMicros()), monotonic_us);
            uint64_t cycle = 0;
            while (IsControlActive()) {
                setRtLogCycle(cycle, 0); // Executor 的现有性能采样更新实际周期时间。
                ++cycle;
                try {
                    if (hardware->SafetyStopRequested()) {
                        RunCycle(); // Executor 发布本周期失败状态后进入 ERROR。
                        break;
                    }
                    RunCycle();
                    last_control_progress_ns_.store(ServoSession::Now());
                    if (!IsControlActive()) break;
                    waitControlCycle();
                } catch (const std::exception& error) {
                    hardware->RequestSafetyStop();
                    emitLogEvent(LogEventType::CycleFailed, LogModule::Robot, static_cast<int>(Result::LostHeartbeat));
                    impl_->process_event(EventErrorOccurred{Result::LostHeartbeat});
                    break;
                }
            }
            // 监督线程由 joinControlThreadIfJoinable 回收，不能随被监督线程退出。
            control_thread_alive_.store(false);
            bindRtLogProducer(nullptr);
        });
    }

    void Robot::stopControlThread() {
        joinControlThreadIfJoinable();
    }

    void Robot::joinControlThreadIfJoinable() {
        if (!control_thread_.joinable()) {
            return;
        }
        if (control_thread_.get_id() == std::this_thread::get_id()) {
            emitLogEvent(LogEventType::ThreadJoinSkipped, LogModule::Robot, 0, -1, 0, 0, 0, LogLevel::Warn);
            return;
        }
        control_thread_.join();
        watchdog_running_.store(false);
        if (watchdog_thread_.joinable()) watchdog_thread_.join();
    }

    void Robot::jointBinding() {
      // --- JointBinding 初始化：在 controller 创建之前完成轴绑定 ---
        const auto model_joint_names = model->GetJointNames();
        const auto hardware_drive_ids = hardware->GetDriveIds();

        log_ptr_->info(
            "Joint binding initialization started: model joints={} [{}], hardware drives={} [{}], "
            "yaml={}",
            model_joint_names.size(), joinNames(model_joint_names),
            hardware_drive_ids.size(), joinDriveIds(hardware_drive_ids),
            joint_binding_path_);

        joint_binding_ = std::make_unique<JointBinding>();
        Result rc =
            joint_binding_->Configure(model_joint_names, hardware_drive_ids);
        if (rc != Result::NoError) {
          log_ptr_->error(
              "Joint binding configuration failed: model joints={}, hardware drives={}.",
              model_joint_names.size(), hardware_drive_ids.size());
          throw std::runtime_error(
              "JointBinding Configure failed: model joints=" +
              std::to_string(model_joint_names.size()) +
              " hw drives=" + std::to_string(hardware_drive_ids.size()));
        }

        // 检查 joint_binding.yaml 是否存在
        std::ifstream binding_file(joint_binding_path_);
        if (joint_binding_path_.empty()) {
          // 新结构只认 hardware 中的 joint_name，不按列表顺序推断。
          for (size_t i = 0; i < hardware_drive_ids.size(); ++i) {
            const auto id = hardware_drive_ids[i];
            // 尚未绑定时 getJointName 使用配置列表索引，不是 EtherCAT drive id。
            const auto name = hardware->getJointName(static_cast<int32_t>(i));
            if (name.empty() || joint_binding_->HasBindingForJoint(name) ||
                joint_binding_->Bind(name, id) != Result::NoError) {
              throw std::runtime_error("Invalid hardware joint_name binding: " + name);
            }
          }
        } else if (binding_file.good()) {
          log_ptr_->info("Loading explicit joint binding from YAML: {}",
                         joint_binding_path_);
          rc = joint_binding_->LoadFromYaml(joint_binding_path_);
          if (rc != Result::NoError) {
            log_ptr_->error("Joint binding YAML load failed: {}",
                            joint_binding_path_);
            throw std::runtime_error("JointBinding LoadFromYaml failed: " +
                                     joint_binding_path_);
          }
        } else {
          // 无 YAML 时要求 model joint 数量 == hardware drive 数量
          if (model_joint_names.size() != hardware_drive_ids.size()) {
            log_ptr_->error(
                "Joint binding YAML is missing and joint counts differ: yaml={}, model "
                "joints={}, hw drives={}",
                joint_binding_path_, model_joint_names.size(),
                hardware_drive_ids.size());
            throw std::runtime_error(
                "joint_binding.yaml missing and joint/drive count mismatch: "
                "model=" +
                std::to_string(model_joint_names.size()) +
                " hw=" + std::to_string(hardware_drive_ids.size()));
          }
          log_ptr_->warn(
              "Joint binding YAML is missing; using sequential binding: model joints={}, hardware "
              "drives={}",
              model_joint_names.size(), hardware_drive_ids.size());
          // 自动生成默认顺序绑定
          for (size_t i = 0; i < model_joint_names.size(); ++i) {
            joint_binding_->Bind(model_joint_names[i], hardware_drive_ids[i]);
          }
        }

        rc = joint_binding_->Validate();
        if (rc != Result::NoError) {
          log_ptr_->error("Joint binding validation failed: yaml={}",
                          joint_binding_path_);
          throw std::runtime_error("JointBinding Validate failed");
        }

        const auto model_index_to_drive_id =
            joint_binding_->GetModelIndexToDriveIds();
        log_ptr_->info(
            "Applying hardware joint binding: model_index_to_drive_id=[{}]",
            joinDriveIds(model_index_to_drive_id));
        rc = hardware->SetJointBinding(model_index_to_drive_id);
        if (rc != Result::NoError) {
          log_ptr_->error(
              "Hardware joint binding failed: model_index_to_drive_id=[{}]",
              joinDriveIds(model_index_to_drive_id));
          throw std::runtime_error("Hardware SetJointBinding failed");
        }

        log_ptr_->info(
            "Joint binding initialization completed: model joints={}, hardware drives={}, "
            "binding={}",
            model_joint_names.size(), hardware_drive_ids.size(),
            joint_binding_path_);
    }

    Robot::Robot() : Robot(Config{}) {}

    Robot::Robot(const Config &config) : frames_(config.frames, config.tool_library, config.id), log_ptr_(Logger::getInstance("Robot")), impl_(std::make_unique<Impl>(*this)) {
        servo_settings_ = config.servo;
        streaming_config_ = config.streaming;
        executor = std::make_unique<Executor>();

        joint_binding_path_ = config.joint_binding;
        load_params_path_ = config.payload;
        urdf_path_ = config.urdf;
        impedance_config_path_ = config.impedance_config;
        simulated_master_ = config.simulated_master;
        const auto hardware_config = config.hardware
                                         ? *config.hardware
                                         : Hardware::LoadConfigFromYAML(config.hardware_config);
        std::vector<std::string> driven_joint_names;
        for (const auto& drive : hardware_config.drives)
            driven_joint_names.push_back(drive.joint_name);
        auto robot_model = std::make_unique<Model>(config.urdf, config.base_link, config.tip_link,
                                                   driven_joint_names);
        const auto mimics = robot_model->GetMimicJoints();
        model = std::move(robot_model);
        if (config.composed_configuration && config.master_state != "op") {
            throw std::runtime_error("Robot control requires master.state=op; other states are master maintenance modes");
        }
        auto robot_hardware = std::make_unique<Hardware>(hardware_config, config.ecat_id);
        robot_hardware->ConfigureMimicJoints(mimics);
        robot_hardware->ConfigureCycleTimeout(servo_settings_.max_missing_cycles);
        hardware = std::move(robot_hardware);
        if (config.master_cycle_us > 0 && hardware->GetDt() != static_cast<uint32_t>(config.master_cycle_us)) {
            throw std::runtime_error("Running master cycle differs from robot.master.cycle; apply the exported master configuration first");
        }

        jointBinding();
        if (!config.composed_configuration && std::filesystem::exists(config.frames) && frames_.load() != Result::NoError) {
            throw std::runtime_error("Cannot load configured coordinate frames: " + config.frames);
        }
        if (config.composed_configuration) {
            if (config.tool) frames_.initializePackage(*config.tool);
        } else frames_.reloadPackages(false);

        // 尝试从配置文件加载已知负载参数（存在则跳过辨识）
        load_params_metadata_ = YAML::Clone(config.payload_metadata);
        load_params_overridden_ = config.payload_overridden;
        const Result load_rc = config.initial_payload
            ? SetLoadParameters(config.initial_payload->first, config.initial_payload->second)
            : (config.composed_configuration ? Result::ResourceUnavailable : LoadLoadParameters());
        if (load_rc == Result::NoError) {
            log_ptr_->info("Persisted payload parameters loaded; zero-force drag will skip payload identification.");
        }

        dt_=hardware->GetDt()/1000000.0; // 将微秒转换为秒

        executor->SwitchHardware(hardware.get());

        log_ptr_->info("Robot initialization started.");
        impl_->process_event(EventResetReq{}); // 进入初始化状态
    }

    Robot::~Robot() {
        ScopedLogContext log_scope(log_context_);
        if (control_thread_.joinable() &&
            !impl_->is(sml::state<class IDLE>) &&
            !impl_->is(sml::state<class ERROR_STATE>)) {
            impl_->process_event(EventErrorOccurred{});
        }
        joinControlThreadIfJoinable();

        // Delete logger pointer
        if (log_ptr_) {
            log_ptr_->flush();
            log_ptr_.reset();
        }

        // Delete FSM pack
        impl_.reset();
    }

    std::string Robot::GetStateString() const {
        auto state_lock = impl_->lockState();
        if (impl_->is(sml::state<class RCI>)) return "RCI";
        if (impl_->is(sml::state<class IDLE>)) {
            return "IDLE";
        } else if (impl_->is(sml::state<class ENABLING>)) {
            return "ENABLING";
        } else if (impl_->is(sml::state<class DISABLING>)) {
            return "DISABLING";
        } else if (impl_->is(sml::state<class STARTING>)) {
            return "STARTING";
        } else if (impl_->is(sml::state<class STOPPING>)) {
            return "STOPPING";
        } else if (impl_->is(sml::state<class PAUSING>)) {
            return "PAUSING";
        } else if (impl_->is(sml::state<class RESUMING>)) {
            return "RESUMING";
        } else if (impl_->is(sml::state<class RESETTING>)) {
            return "RESETTING";
        } else if (impl_->is(sml::state<class RUNNING>)) {
            return "RUNNING";
        } else if (impl_->is(sml::state<class PAUSED>)) {
            return "PAUSED";
        } else if (impl_->is(sml::state<class STOPPED>)) {
            return "STOPPED";
        } else if (impl_->is(sml::state<class SERVOING>)) {
            return "SERVOING";
        } else if (impl_->is(sml::state<class ERROR_STATE>)) {
            return "ERROR_STATE";
        } else {
            return "UNKNOWN_STATE";
        }
    }

    Robot::RobotStateSnapshot Robot::GetRobotStateSnapshot() const {
        RobotStateSnapshot snap;

        // 时间戳
        snap.timestamp = std::chrono::duration<double>(
            std::chrono::system_clock::now().time_since_epoch()).count();

        // 状态机与 RCI 字段来自同一个受锁快照。
        {
            auto state_lock = impl_->lockState();
            snap.state_string = GetStateString();
            snap.is_enabled = IsEnabled();
            snap.is_running = IsRunning();
            snap.control_active = IsControlActive();
            snap.motion_busy = IsMotionBusy();
            snap.rci = GetRciStatus();
        }
        {
            std::lock_guard<std::mutex> lock(mtx_);
            snap.work_mode = work_mode_;
        }

        // 关节状态
        const int n = getJointNum();
        snap.joints.reserve(static_cast<size_t>(n));
        const auto positions = hardware ? hardware->GetPosition() : JntArray();
        for (int i = 0; i < n; ++i) {
            RobotStateSnapshot::JointState js;
            js.id = i;
            js.name = getJointName(i);
            js.position = static_cast<unsigned int>(i) < positions.rows() ? positions(i) : 0.0;
            js.velocity = getJointVelocity(i);
            js.torque = getJointTorque(i);
            js.load_torque = getJointLoadTorque(i);
            js.status = getJointStatus(i);
            snap.joints.push_back(std::move(js));
        }

        // 法兰末端位姿
        const auto flange_result = ComputeFlangePose(positions, snap.flange);

        // 激活的坐标系
        const auto frames = frames_.snapshot();
        snap.active_tool_frame_name = frames->active_tool;
        snap.active_object_frame_name = frames->active_object;
        if (frames->tools.count(frames->active_tool)) snap.active_tool_frame = frames->tools.at(frames->active_tool);
        if (frames->packages.count(frames->active_tool)) snap.active_tool_package = frames->packages.at(frames->active_tool);
        if (frames->objects.count(frames->active_object)) snap.active_object_frame = frames->objects.at(frames->active_object);
        snap.tcp_valid = flange_result == Result::NoError &&
                         FrameRegistry::resolveTcp(*frames, snap.flange, snap.tcp) == Result::NoError;

        // 硬件摘要
        snap.joint_num = n;
        if (hardware) {
            snap.hardware_state = static_cast<int>(hardware->GetState());
        }

        return snap;
    }

    Result Robot::SetEnabled() {
        log_ptr_->info("Enable command received.");

        auto command_lock=LockToolState();
        if (!impl_->is(sml::state<class IDLE>)) return Result::JointStateError;
        // 必须在 FSM 状态锁之外回收之前的控制线程。
        stopControlThread();
        if (!impl_->process_event(EventEnableReq{})) {
            log_ptr_->error("Enable command rejected in the current robot state.");
            return Result::JointStateError;
        }

        return impl_->is(sml::state<class STOPPED>) && IsEnabled() ? Result::NoError : Result::JointStateError;
    }

    Result Robot::SetDisabled() {
        log_ptr_->info("Disable command received.");
        auto command_lock = LockToolState();
        auto state_lock = impl_->lockState();
        if (stream_session_) {
            disable_after_stop_ = true;
            return StopMotion();
        }
        if (rci_session_) {
            disable_after_stop_ = true;
            return DisableRci();
        }
        if (!impl_->process_event(EventDisableReq{})) {
            log_ptr_->error("Disable command rejected in the current robot state.");
            return Result::JointStateError;
        }

        //TODO: 代码清理 by think
        // if (impl_->is(sml::state<class IDLE>) ||
        //     impl_->is(sml::state<class ERROR_STATE>)) {
        //     stopControlThread();
        // }

        return Result::NoError;
    }

    Result Robot::ResetFault() {
        auto command_lock=LockToolState();
        log_ptr_->info("ResetFault command received: state={}.", GetStateString());
        if (!impl_->is(sml::state<class ERROR_STATE>)) {
            log_ptr_->error("ResetFault rejected: state={} is not ERROR_STATE.", GetStateString());
            return Result::JointStateError;
        }

        stopControlThread(); // ERROR 状态下回收，不能持有 FSM 状态锁等待线程

        if (!impl_->process_event(EventResetReq{})) {
            log_ptr_->error("ResetFault state transition rejected: state={}.", GetStateString());
            return Result::JointStateError;
        }

        if (impl_->is(sml::state<class IDLE>) && IsDisabled() && work_mode_=="position") {
            return Result::NoError;
        }

        log_ptr_->error("ResetFault did not reach disabled CSP IDLE: state={}.", GetStateString());
        return Result::Fatal;
    }

    Result Robot::SetWorkMode(const std::string& mode) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        // 仅允许在 IDLE 或 STOPPED 状态下切换控制器
        const bool is_switchable_state =
            impl_->is(sml::state<class IDLE>) ||
            impl_->is(sml::state<class STOPPED>) ||
            impl_->is(sml::state<class ERROR_STATE>); // 允许在 ERROR_STATE 下切换控制器，以便恢复
        if (!is_switchable_state) {
            log_ptr_->error("SetWorkMode requires IDLE or STOPPED: current state={}.",
                            GetStateString());
            return Result::IllegalParameter;
        }


        // 重选当前位置模式不重置旧轨迹基线。
        if (mode=="position" && work_mode_=="position" &&
            hardware->GetOutputSnapshot().mode==8) return Result::NoError;

        if (mode=="position" && hardware->GetOutputSnapshot().mode==10) {
            // 当前正式关节阻抗控制器析构无硬件写入；其他 CST 控制器暂不隐式交接。
            auto state_lock=impl_->lockState();
            if (!impl_->is(sml::state<class STOPPED>) || !IsEnabled()) return Result::JointStateError;
            Result rc=Result::NoError;
            bool failed_after_mode=false;
            {
                std::lock_guard<std::mutex> lock(mtx_);
                if (!dynamic_cast<JointImpedanceController*>(controller.get())) {
                    log_ptr_->error("Enabled CST to CSP handoff requires joint impedance; disable first for other controllers.");
                    return Result::IllegalParameter;
                }
                auto position=std::make_unique<PositionController>();
                rc=position->SetModel(model.get());
                if (rc!=Result::NoError) return rc;
                FeedbackSnapshot sample;
                rc=hardware->ReadFeedbackSnapshot(sample);
                if (rc==Result::NoError) rc=ValidateFeedback(*model,*hardware,sample);
                if (rc!=Result::NoError) return rc;
                JntArray hold;
                rc=hardware->PrepareEnabledCspHold(hold);
                if (rc!=Result::NoError) {
                    failed_after_mode=hardware->SafetyStopRequested();
                    Logger::logCode(LogLevel::Error,"Robot",static_cast<int>(rc),
                                    "CST to CSP handoff rejected: result={}.",static_cast<int>(rc));
                } else {
                    // 一旦确认 CSP，无论后续初始化是否失败都不能再让旧 CST 控制器运行。
                    try {
                        rc=position->SetHardware(hardware.get());
                        if (rc==Result::NoError) rc=position->PrimePreparedHold(hold,true);
                        if (rc==Result::NoError) {
                            auto new_hold=std::make_unique<MoveHold>(hold);
                            executor->SwitchController(nullptr);
                            controller.reset();
                            controller=std::move(position);
                            motion=std::move(new_hold);
                            executor->SwitchMotion(motion.get());
                            executor->SwitchController(controller.get());
                            work_mode_="position";
                        }
                    } catch (const std::exception& e) {
                        log_ptr_->error("CSP takeover initialization failed: {}.",e.what());
                        rc=Result::JointStateError;
                    }
                    if (rc!=Result::NoError) {
                        hardware->RequestSafetyStop();
                        failed_after_mode=true;
                    }
                }
            }
            if (failed_after_mode) impl_->process_event(EventErrorOccurred{rc});
            if (rc!=Result::NoError) return rc;
            log_ptr_->info("Work mode changed to 'position'; CST to CSP confirmed, hold target synchronized.");
            return Result::NoError;
        }

        std::unique_ptr<ControllerInterface> new_controller;

        if (mode == "position") {
            new_controller = std::make_unique<PositionController>();
        } else if (mode == "jnt_imp") {
            if (!impl_->is(sml::state<class STOPPED>) || !IsEnabled()) return Result::NotEnabled;
            if (hardware->GetOutputSnapshot().mode != 8) return Result::IllegalParameter;
            new_controller = std::make_unique<JointImpedanceController>(impedance_config_path_, urdf_path_);
        } else if (mode == "jnt_admit_teach") {
            new_controller = std::make_unique<JointAdmittanceController>();
        } else if (mode == "cart_imp") {
            new_controller = std::make_unique<CartesianImpedanceController>();
        } else if (mode == "zero_force_drag") {
            auto zfd = std::make_unique<ZeroForceDragController>();
            // 若已预置负载参数，则跳过辨识直接进入拖动
            if (load_params_valid_) {
                zfd->SetLoadParameters(load_mass_, load_com_);
            }

            // 辨识完成后回写 Robot 层并落盘，供下次启动跳过辨识
            zfd->SetLoadParamsCallback([this](double mass, const rocos::Vector& com) {
                load_mass_ = mass;
                load_com_ = com;
                load_params_valid_ = true;
                SaveLoadParameters();
            });

            new_controller = std::move(zfd);
        } else if (mode == "ee_admit_teach") {
            log_ptr_->error("SetWorkMode is not implemented for mode='{}'.", mode);
            return Result::IllegalParameter;
        } else {
            log_ptr_->error("SetWorkMode received unknown mode='{}'.", mode);
            return Result::IllegalParameter;
        }

        Result rc = new_controller->SetHardware(hardware.get());
        if (rc != Result::NoError) {
            log_ptr_->error("SetWorkMode hardware binding failed: mode={}.", mode);
            return rc;
        }

        rc = new_controller->SetModel(model.get());
        if (rc != Result::NoError) {
            log_ptr_->error("SetWorkMode model binding failed: mode={}.", mode);
            return rc;
        }

        {
            std::lock_guard<std::mutex> lock(mtx_);

            if (!executor->SwitchController(nullptr)) {
                log_ptr_->error("SetWorkMode could not clear the executor controller: mode={}.", mode);
                return Result::Fatal;
            }
            controller.reset();

            rc = new_controller->SetReady();
            if (rc != Result::NoError) {
                log_ptr_->error("SetWorkMode controller preparation failed: mode={}.", mode);

                auto fallback_controller = std::make_unique<PositionController>();
                Result fallback_rc = fallback_controller->SetHardware(hardware.get());
                if (fallback_rc != Result::NoError) {
                    log_ptr_->error("SetWorkMode fallback hardware binding failed.");
                    return rc;
                }

                fallback_rc = fallback_controller->SetModel(model.get());
                if (fallback_rc != Result::NoError) {
                    log_ptr_->error("SetWorkMode fallback model binding failed.");
                    return rc;
                }

                fallback_rc = fallback_controller->SetReady();
                if (fallback_rc != Result::NoError) {
                    log_ptr_->error("SetWorkMode fallback controller preparation failed.");
                    return rc;
                }

                motion=std::make_unique<MoveHold>(hardware->GetCmdPosition());
                executor->SwitchMotion(motion.get());
                controller = std::move(fallback_controller);
                if (!executor->SwitchController(controller.get())) {
                    log_ptr_->error("SetWorkMode fallback controller switch failed.");
                    return Result::Fatal;
                }
                work_mode_ = "position";
                return rc;
            }
            if (auto* impedance = dynamic_cast<JointImpedanceController*>(new_controller.get())) {
                motion = std::make_unique<MoveHold>(impedance->GetInitialPosition());
                executor->SwitchMotion(motion.get());
            } else if (mode=="position") {
                motion=std::make_unique<MoveHold>(hardware->GetCmdPosition());
                executor->SwitchMotion(motion.get());
            }
            controller = std::move(new_controller);
            if (!executor->SwitchController(controller.get())) {
                log_ptr_->error("SetWorkMode executor controller switch failed: mode={}.", mode);
                return Result::Fatal;
            }
            work_mode_ = mode;
        }

        log_ptr_->info("Work mode changed to '{}'.", mode);
        return Result::NoError;
    }

    nlohmann::json Robot::GetImpedanceParams() const {
        nlohmann::json result;
        result["work_mode"] = work_mode_;

        // 关节空间参数
        nlohmann::json joint;
        joint["valid"] = false;
        if (work_mode_ == "jnt_imp") {
            auto* jnt_ctrl = dynamic_cast<JointImpedanceController*>(controller.get());
            if (jnt_ctrl != nullptr) {
                const auto& K = jnt_ctrl->GetStiffness();
                const auto& D = jnt_ctrl->GetDamping();
                nlohmann::json stiffness = nlohmann::json::array();
                nlohmann::json damping   = nlohmann::json::array();
                for (unsigned int i = 0; i < K.rows(); ++i) {
                    stiffness.push_back(K(i));
                    damping.push_back(D(i));
                }
                joint["stiffness"] = stiffness;
                joint["damping"]   = damping;
                joint["valid"]     = true;
            }
        }
        result["joint_space"] = joint;

        // 笛卡尔空间参数
        nlohmann::json cart;
        cart["valid"] = false;
        if (work_mode_ == "cart_imp") {
            auto* cart_ctrl = dynamic_cast<CartesianImpedanceController*>(controller.get());
            if (cart_ctrl != nullptr) {
                cart["translational_stiffness"] = cart_ctrl->GetTranslationalStiffness();
                cart["rotational_stiffness"]    = cart_ctrl->GetRotationalStiffness();
                cart["translational_damping"]   = cart_ctrl->GetTranslationalDamping();
                cart["rotational_damping"]      = cart_ctrl->GetRotationalDamping();
                cart["valid"] = true;
            }
        }
        result["cartesian_space"] = cart;

        return result;
    }


    Result Robot::SetLoadParameters(double mass, const Vector& com) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        // 非法参数拒绝，避免把错误负载补偿下发到硬件；mass=0 表示无负载（合法）
        if (mass < 0.0 || !std::isfinite(mass) ||
            !std::isfinite(com.x()) || !std::isfinite(com.y()) ||
            !std::isfinite(com.z())) {
            log_ptr_->error("SetLoadParameters rejected invalid payload parameters: mass={} kg.", mass);
            return Result::ParameterNanOrInf;
        }

        load_mass_ = mass;
        load_com_ = com;
        load_params_valid_ = true;

        log_ptr_->info("SetLoadParameters: mass={:.3f} kg, com=({:.3f}, {:.3f}, {:.3f}) m",
                       mass, com.x(), com.y(), com.z());
        return Result::NoError;
    }

    Result Robot::LoadLoadParameters(const std::string& path) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        const std::string file = path.empty() ? load_params_path_ : path;

        // 文件不存在时静默返回，视为"尚未辨识过负载"，走辨识流程
        std::ifstream in(file);
        if (!in.is_open()) {
            log_ptr_->info("Payload parameter file '{}' was not found; payload identification is required.", file);
            return Result::ResourceUnavailable;
        }
        in.close();

        try {
            YAML::Node root = YAML::LoadFile(file);
            if (!root["mass"]) {
                log_ptr_->error("Payload parameter file '{}' is missing the mass field.", file);
                return Result::IllegalParameter;
            }
            const double mass = root["mass"].as<double>();

            Vector com = Vector::Zero();
            if (root["com"]) {
                const YAML::Node com_node = root["com"];
                if (com_node.IsSequence() && com_node.size() >= 3) {
                    com = Vector(com_node[0].as<double>(),
                                 com_node[1].as<double>(),
                                 com_node[2].as<double>());
                } else {
                    log_ptr_->error("Payload parameter file '{}' contains an invalid center-of-mass field.", file);
                    return Result::IllegalParameter;
                }
            }

            const Result rc = SetLoadParameters(mass, com);
            if (rc != Result::NoError) {
                return rc;
            }
            log_ptr_->info("Payload parameters loaded from '{}': mass={:.3f} kg.", file, mass);
            return Result::NoError;
        } catch (const YAML::Exception& e) {
            log_ptr_->error("Payload YAML parse failed for '{}': {}", file, e.what());
            return Result::ResourceUnavailable;
        }
    }

    Result Robot::SaveLoadParameters(const std::string& path) const {
        const std::string file = path.empty() ? load_params_path_ : path;

        if (file == load_params_path_ && load_params_overridden_) {
            log_ptr_->error("Payload save conflicts with user.yaml overrides; edit the user configuration first.");
            return Result::ResourceUnavailable;
        }

        if (!load_params_valid_) {
            log_ptr_->error("Cannot save payload parameters: no valid payload parameters are available.");
            return Result::ResourceUnavailable;
        }

        if (file == load_params_path_ && load_params_metadata_.IsMap()) {
            const auto context = load_params_metadata_["context"];
            const auto state = frames_.snapshot();
            const auto tool = state->packages.find(state->active_tool);
            if (tool == state->packages.end() ||
                tool->second.name != context["tool"]["name"].as<std::string>() ||
                tool->second.version != context["tool"]["package_version"].as<std::string>() ||
                (context["tool"]["digest"] && tool->second.digest != context["tool"]["digest"].as<std::string>()) ||
                !rocos::Equal(tool->second.mount, ToolPackageFiles::pose(context["tool_install"]), 1e-9)) {
                log_ptr_->error("Payload save conflicts with the recorded tool installation context.");
                return Result::ResourceUnavailable;
            }
        }

        YAML::Node root = file == load_params_path_ && load_params_metadata_.IsMap()
            ? YAML::Clone(load_params_metadata_) : YAML::Node(YAML::NodeType::Map);
        root["mass"] = load_mass_;
        YAML::Node com;
        com.push_back(load_com_.x());
        com.push_back(load_com_.y());
        com.push_back(load_com_.z());
        root["com"] = com;

        std::ofstream out(file);
        if (!out.is_open()) {
            log_ptr_->error("Cannot open payload parameter file '{}' for writing.", file);
            return Result::ResourceUnavailable;
        }
        out << root;
        if (!out.good()) {
            log_ptr_->error("Writing payload parameter file '{}' failed.", file);
            return Result::ResourceUnavailable;
        }

        log_ptr_->info("Payload parameters saved to '{}': mass={:.3f} kg.",
                       file, load_mass_);
        return Result::NoError;
    }


    bool Robot::IsEnabled() const {
        if (hardware == nullptr) {
            return false;
        }
        auto state = hardware->GetState();
        return state == JntState::ENABLED;
    }

    bool Robot::IsDisabled() const {
        if (hardware == nullptr) {
            return false;
        }
        auto state = hardware->GetState();
        return state == JntState::DISABLED;
    }

    bool Robot::IsRunning() const {
        return impl_->is(sml::state<class RUNNING>);
    }

    bool Robot::IsControlActive() const {
        auto state_lock = impl_->lockState();
        return impl_->is(sml::state<class ENABLING>)
               || impl_->is(sml::state<class RUNNING>)
               || impl_->is(sml::state<class PAUSING>)
               || impl_->is(sml::state<class PAUSED>)
               || impl_->is(sml::state<class RESUMING>)
               || impl_->is(sml::state<class STOPPING>)
               || impl_->is(sml::state<class DISABLING>)
               || impl_->is(sml::state<class RCI>)
               || impl_->is(sml::state<class STOPPED>)
               || impl_->is(sml::state<class STARTING>)
               || impl_->is(sml::state<class SERVOING>);
    }

    bool Robot::IsMotionBusy() const {
        auto state_lock = impl_->lockState();
        return IsControlActive() && !impl_->is(sml::state<class STOPPED>) &&
               !impl_->is(sml::state<class RCI>);
    }

    Result Robot::WaitMove() {
        using namespace std::chrono_literals;

        std::this_thread::sleep_for(20ms);
        while (true) {
            if (impl_->is(sml::state<class ERROR_STATE>)) {
                return Result::Fatal;
            }
            if (impl_->is(sml::state<class IDLE>)) {
                return Result::NotEnabled;
            }
            if (!IsMotionBusy()) {
                return Result::NoError;
            }
            std::this_thread::sleep_for(10ms);
        }
    }

    std::vector<Robot::JointInfo> Robot::GetJointInfo() const {
        std::vector<JointInfo> joint_infos;
        const auto *hw = dynamic_cast<const Hardware *>(hardware.get());
        if (hw == nullptr) return joint_infos;

        const auto &drives = hw->getConfig().drives;
        joint_infos.reserve(drives.size());
        for (const auto &drive : drives) {
            JointInfo info;
            info.id = drive.id;
            info.name = drive.joint_name;
            info.pos_per_unit = drive.transform.pos_per_unit;
            info.vel_per_unit = drive.transform.vel_per_unit;
            info.torque_per_unit = drive.transform.torque_per_unit;
            info.load_torque_per_unit = drive.transform.load_torque_per_unit;
            info.ratio = drive.transform.ratio;
            info.unit_name = drive.transform.user_unit_name;
            info.zero_offset = drive.transform.offset_pos_cnt;
            joint_infos.push_back(std::move(info));
        }
        return joint_infos;
    }

    void Robot::waitControlCycle() {
        hardware->WaitForSignal();
    }

    void Robot::setEnabled() {
        hardware->SetEnabled();
    }

    void Robot::setDisabled() {
        hardware->SetDisabled();
    }

    /////// Motion Command /////////////

    Result Robot::Start() {
        return Result::NoError;
    }

    // ============================================================================
    // RunCycle：控制循环主函数
    //
    // ============================================================================

    void Robot::RunCycle() {
      Result res = Result::NoError;
      {
        std::lock_guard<std::mutex> lock(mtx_);
        res = executor->Update();
      }

      if (static_cast<int>(res) < 0) {
        emitLogEvent(LogEventType::CycleFailed, LogModule::Robot, static_cast<int>(res));
        impl_->process_event(EventErrorOccurred{res});
      }
      else if (static_cast<int>(res) > 0) {
        emitLogEvent(LogEventType::CycleFinished, LogModule::Robot, static_cast<int>(res), -1, 0, 0, 0, LogLevel::Info);
        impl_->process_event(EventSuccessed{});
      }

    }

    // ============================================================================
    // PreviewMotion：独立计算预览轨迹，不执行运动
    // ============================================================================

    Result Robot::PreviewMotion(const MotionPreviewRequest& request, MotionPreviewResult& result) {
        result = {};
        // 限制为一个预览任务；不持有实时循环锁，不触发 FSM/Executor/Controller。
        std::unique_lock<std::mutex> preview_lock(preview_mutex_, std::try_to_lock);
        if (!preview_lock.owns_lock()) return Result::CallingConflictError;
        const auto* source = dynamic_cast<const Model*>(model.get());
        if (!source) return Result::ResourceUnavailable;
        auto preview_model = source->CloneForPreview();
        return GenerateMotionPreview(*preview_model, request, dt_, result);
    }

    // MoveJ：关节空间点到点，一次性下发跑完即停
    Result Robot::MoveJ(const JntArray &q_goal,
                        double v_limit, double a_limit, double j_limit) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        JntArray coupled_goal = q_goal;
        const auto coupling = model->ApplyPositionCoupling(coupled_goal);
        if (coupling != Result::NoError) return coupling;

        data_ready_callback_ = [this, q_goal = coupled_goal, v_limit, a_limit,
                                j_limit]() -> Result {
            const int n = getJointNum();
            JntArray q_start(static_cast<unsigned int>(n));
            for (int i = 0; i < n; ++i) q_start(i) = getJointPosition(i);
            const auto coupling = model->ApplyPositionCoupling(q_start);
            if (coupling != Result::NoError) return coupling;

            auto new_motion = std::make_unique<MoveJoint>(
                q_start, q_goal, v_limit, a_limit, j_limit, dt_);


            Result rc = new_motion->Reset();
            if (rc != Result::NoError) {
                Logger::logCode(LogLevel::Error, "Robot", static_cast<int>(rc),
                    "MoveJ planning failed: result={}, joint_count={}, velocity={} rad/s, acceleration={} rad/s^2, jerk={} rad/s^3, dt={} s.",
                    static_cast<int>(rc), q_goal.rows(), v_limit, a_limit, j_limit, dt_);
                return rc;
            }

            {
                std::lock_guard<std::mutex> lock(mtx_);
                motion = std::move(new_motion); // unique_ptr会自动清理旧对象，只需要在析构中处理资源清理即可
                executor->SwitchMotion(motion.get());
            }
            return Result::NoError;
        };
        if (impl_->process_event(EventStartReq{})) {
            // STOPPED → RUNNING
        } else {
            data_ready_callback_ = nullptr;  // 切换失败，清除无效回调
            log_ptr_->error("MoveJ request rejected by the state machine: state={}, enabled={}, running={}.",
                            GetStateString(), IsEnabled(), IsRunning());
            if (impl_->is(sml::state<class IDLE>)) {
                log_ptr_->error("MoveJ requires an enabled robot; current state is IDLE.");
                return Result::NotEnabled;
            } else if (impl_->is(sml::state<class ERROR_STATE>)) {
                log_ptr_->error("MoveJ rejected in ERROR_STATE; reset the fault before requesting motion.");
                return Result::Fatal;
            } else {
                log_ptr_->error("MoveJ rejected in the current state: {}.", GetStateString());
                return Result::ConflictTaskRunning;
            }
        }


        return Result::NoError;
    }

    // ============================================================================
    // MoveL：笛卡尔直线，支持多工具坐标系
    // ============================================================================

    Result Robot::MoveL(const Frame &pose_goal,
                        const std::string &tool_name,
                        double v_limit, double a_limit, double j_limit) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        if (!tool_name.empty() && !HasToolFrame(tool_name)) {
            log_ptr_->error("Requested tool frame does not exist: {}", tool_name);
            return Result::ResourceUnavailable;
        }

        data_ready_callback_ = [this, pose_goal, tool_name, v_limit, a_limit, j_limit]() -> Result {
            const int n = getJointNum();
            JntArray q_current(static_cast<unsigned int>(n));
            for (int i = 0; i < n; ++i) q_current(i) = getJointPosition(i);

            Frame pose_flange;
            if (model) {
                const Result fk_result = model->ForwardKinematics(q_current, pose_flange);
                if (fk_result != Result::NoError) {
                    Logger::logCode(LogLevel::Error, "Robot", static_cast<int>(fk_result), "MoveL start forward kinematics failed: result={}, joint_count={}, state={}.",
                                    static_cast<int>(fk_result), n, GetStateString());
                }
            } else {
                log_ptr_->error("MoveL start forward kinematics failed: robot model pointer is null.");
            }

            Frame T_tool;
            if (!tool_name.empty()) {
                Result rc = GetToolFrame(tool_name, T_tool);
                if (rc != Result::NoError) {
                    Logger::logCode(LogLevel::Error, "Robot", static_cast<int>(rc), "MoveL tool frame lookup failed: tool='{}', result={}.",
                                    tool_name, static_cast<int>(rc));
                    return rc;
                }
            }

            // v3.0 替换为离线规划版本：Reset 中全轨迹 IK 验证，
            // 任一点逆解失败直接退回 Stopped，避免在线执行到一半才发现不可达。
            // 暂停/继续走 Jacobian 积分通道，保证在笛卡尔直线上减速和恢复。
            auto new_motion = std::make_unique<MoveLineOffline>(
                pose_flange, pose_goal * T_tool.Inverse(),
                model.get(),
                v_limit, a_limit, j_limit, dt_);

            new_motion->SetInitialJointPosition(q_current);  // IK 暖启动
            Result rc = new_motion->Reset();

            // ---- 原在线版本（保留以备回退） ----
            // auto new_motion = std::make_unique<MoveLine>(
            //     pose_flange, pose_goal * T_tool.Inverse(),
            //     v_limit, a_limit, j_limit, dt_, model.get());
            // Result rc = new_motion->Reset();
            if (rc != Result::NoError) {
                Logger::logCode(LogLevel::Error, "Robot", static_cast<int>(rc),
                    "MoveL planning failed: result={}, tool='{}', velocity={} m/s, acceleration={} m/s^2, jerk={} m/s^3, dt={} s.",
                    static_cast<int>(rc), tool_name, v_limit, a_limit, j_limit, dt_);
                return rc;
            }

            {
                std::lock_guard<std::mutex> lock(mtx_);
                motion = std::move(new_motion);
                executor->SwitchMotion(motion.get());
            }
            return Result::NoError;

            log_ptr_->error("executor is nullptr");
            return Result::Fatal;
        };

        if (!impl_->process_event(EventStartReq{})) {
            data_ready_callback_ = nullptr;  // 切换失败，清除无效回调
            log_ptr_->error("MoveL request rejected by the state machine: state={}, enabled={}, running={}, tool='{}'.",
                            GetStateString(), IsEnabled(), IsRunning(), tool_name);
            if (impl_->is(sml::state<class IDLE>)) return Result::NotEnabled;
            if (impl_->is(sml::state<class ERROR_STATE>)) return Result::Fatal;
            return Result::ConflictTaskRunning;
        }
        return Result::NoError;
    }

    Result Robot::MoveJ_IK(const Frame &pose_goal,
                           double v_limit, double a_limit, double j_limit) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        if (!model) {
            log_ptr_->error("MoveJ_IK requires an initialized robot model.");
            return Result::ResourceUnavailable;
        }

        const int n = getJointNum();
        JntArray q_current(static_cast<unsigned int>(n));
        for (int i = 0; i < n; ++i) q_current(i) = getJointPosition(i);

        JntArray q_goal(static_cast<unsigned int>(n));
        Result rc = model->InverseKinematics(q_current, pose_goal, q_goal);
        if (rc != Result::NoError) {
            Logger::logCode(LogLevel::Error, "Robot", static_cast<int>(rc), "MoveJ_IK inverse kinematics failed: result={}, joint_count={}, state={}.",
                            static_cast<int>(rc), n, GetStateString());
            return rc;
        }

        return MoveJ(q_goal, v_limit, a_limit, j_limit);
    }

    Result Robot::MoveL_FK(const JntArray &q_goal,
                           const std::string &tool_name,
                           double v_limit, double a_limit, double j_limit) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        if (!model) {
            log_ptr_->error("MoveL_FK requires an initialized robot model.");
            return Result::ResourceUnavailable;
        }

        Frame pose_goal;
        Result rc = model->ForwardKinematics(q_goal, pose_goal);
        if (rc != Result::NoError) return rc;

        return MoveL(pose_goal, tool_name, v_limit, a_limit, j_limit);
    }

    std::vector<std::string> Robot::GetToolFrameNames() const { return frames_.names(true); }
    std::vector<std::string> Robot::GetObjectFrameNames() const { return frames_.names(false); }
    bool Robot::HasToolFrame(const std::string& name) const { Frame frame; return frames_.get(name, true, frame) == Result::NoError; }
    bool Robot::HasObjectFrame(const std::string& name) const { Frame frame; return frames_.get(name, false, frame) == Result::NoError; }
    bool Robot::IsValidFrameName(const std::string& name) const { return FrameRegistry::validName(name); }
    Result Robot::ComputeFlangePose(const JntArray& joints, Frame& flange) const {
        if (!model) return Result::ResourceUnavailable;
        if (joints.rows() == 0 || joints.rows() != static_cast<unsigned int>(model->GetJointNum()))
            return Result::FkCalcFail;
        for (unsigned int i = 0; i < joints.rows(); ++i)
            if (!std::isfinite(joints(i))) return Result::FkCalcFail;
        Frame value;
        const auto result = model->ForwardKinematics(joints, value);
        if (result != Result::NoError) return result;
        if (!FrameRegistry::validFrame(value)) return Result::FkCalcFail;
        flange = value;
        return Result::NoError;
    }
    Result Robot::ReadFlangePose(Frame& flange) const {
        if (!hardware) return Result::ResourceUnavailable;
        return ComputeFlangePose(hardware->GetPosition(), flange);
    }
    Result Robot::GetTcpPose(Frame& tcp, const std::string& tool_name) const {
        const auto frames = frames_.snapshot();
        Frame flange;
        const auto result = ReadFlangePose(flange);
        if (result != Result::NoError) return result;
        return FrameRegistry::resolveTcp(*frames, flange, tcp, tool_name);
    }
    Result Robot::GetToolFrame(const std::string& name, Frame& frame) const { return frames_.get(name, true, frame); }
    Result Robot::GetObjectFrame(const std::string& name, Frame& frame) const { return frames_.get(name, false, frame); }
    Frame Robot::GetToolFrame(const std::string& name) const { Frame frame; frames_.get(name, true, frame); return frame; }
    Frame Robot::GetObjectFrame(const std::string& name) const { Frame frame; frames_.get(name, false, frame); return frame; }
    Result Robot::SetToolFrame(const std::string& name, const Frame& frame) { return ModifyFrames([&] { return frames_.set(name, frame, true); }); }
    Result Robot::SetToolFrame(const std::string& name, const Frame& frame, bool persist) { return ModifyFrames([&] { return frames_.set(name, frame, true, false, persist); }); }
    Result Robot::SetObjectFrame(const std::string& name, const Frame& frame) { return ModifyFrames([&] { return frames_.set(name, frame, false); }); }
    Result Robot::AddToolFrame(const std::string& name, const Frame& frame) { return ModifyFrames([&] { return frames_.set(name, frame, true, true); }); }
    Result Robot::AddObjectFrame(const std::string& name, const Frame& frame) { return ModifyFrames([&] { return frames_.set(name, frame, false, true); }); }
    Result Robot::RemoveToolFrame(const std::string& name) { return ModifyFrames([&] { return frames_.remove(name, true); }); }
    Result Robot::RemoveToolFrame(const std::string& name, bool persist) { return ModifyFrames([&] { return frames_.remove(name, true, persist); }); }
    Result Robot::RemoveObjectFrame(const std::string& name) { return ModifyFrames([&] { return frames_.remove(name, false); }); }
    Result Robot::SetActiveToolFrame(const std::string& name) { return ModifyFrames([&] { return frames_.activate(name, true); }); }
    Result Robot::SetActiveToolFrame(const std::string& name, bool persist) { return ModifyFrames([&] { return frames_.activate(name, true, persist); }); }
    Result Robot::SetActiveObjectFrame(const std::string& name) { return ModifyFrames([&] { return frames_.activate(name, false); }); }
    std::string Robot::GetActiveToolFrameName() const { return frames_.snapshot()->active_tool; }
    std::string Robot::GetActiveObjectFrameName() const { return frames_.snapshot()->active_object; }
    Result Robot::GetActiveToolFrame(Frame& frame) const {
        auto state = frames_.snapshot();
        auto found = state->tools.find(state->active_tool);
        if (found == state->tools.end()) return Result::ResourceUnavailable;
        frame = found->second;
        return Result::NoError;
    }
    Result Robot::GetActiveObjectFrame(Frame& frame) const {
        auto state = frames_.snapshot();
        auto found = state->objects.find(state->active_object);
        if (found == state->objects.end()) return Result::ResourceUnavailable;
        frame = found->second;
        return Result::NoError;
    }
    Frame Robot::GetActiveToolFrame() const { Frame frame; GetActiveToolFrame(frame); return frame; }
    Frame Robot::GetActiveObjectFrame() const { Frame frame; GetActiveObjectFrame(frame); return frame; }
    Result Robot::LoadFrames(const std::string& path) { return ModifyFrames([&] { return frames_.load(path); }); }
    Result Robot::SaveFrames(const std::string& path) const { return ModifyFrames([&] { return frames_.save(path); }); }

    std::unique_lock<std::recursive_mutex> Robot::LockToolState() const { return impl_->lock(); }
    bool Robot::CanChangeToolState() const {
        return !IsRciEnabled() && (impl_->is(sml::state<class IDLE>) || impl_->is(sml::state<class STOPPED>));
    }
    Result Robot::ModifyFrames(const std::function<Result()>& change) const {
        auto state_lock = LockToolState();
        if (!CanChangeToolState()) return Result::CallingConflictError;
        return change();
    }
    std::optional<ToolPackage> Robot::GetToolPackage(const std::string& name) const {
        const auto state = frames_.snapshot();
        const auto found = state->packages.find(name);
        if (found == state->packages.end()) return std::nullopt;
        return found->second;
    }

    Result Robot::SaveToolCalibration(const std::string& name,
                                     const ToolCalibrationSolution& solution,
                                     const std::string& digest, uint64_t revision,
                                     uint64_t& saved_revision) {
        auto command_lock = LockToolState();
        if (!CanChangeToolState()) return Result::ConflictTaskRunning;
        return frames_.saveCalibration(name, solution, digest, revision, saved_revision);
    }

    Result Robot::CaptureCalibrationPose(Frame& flange, std::vector<double>& joints, double& timestamp) const {
        // 采集耗时短，持命令门闩及 FSM → Robot 锁；状态检查和采集为同一操作。
        auto command_lock = LockToolState();
        auto state_lock = impl_->lockState();
        if (!CanChangeToolState()) return Result::CallingConflictError;
        std::lock_guard<std::mutex> lock(mtx_);
        if (!hardware || !model) return Result::CallingConflictError;
        const auto q = hardware->GetPosition();
        const auto velocity = hardware->GetVelocity();
        if (q.rows() == 0 || velocity.rows() != q.rows()) return Result::ResourceUnavailable;
        for (unsigned int i = 0; i < q.rows(); ++i) {
            if (!std::isfinite(q(i)) || !std::isfinite(velocity(i)) || std::abs(velocity(i)) > 0.001)
                return Result::CallingConflictError;
        }
        const auto result = model->ForwardKinematics(q, flange);
        if (result != Result::NoError || !FrameRegistry::validFrame(flange)) return Result::FkCalcFail;
        joints.resize(q.rows());
        for (unsigned int i = 0; i < q.rows(); ++i) joints[i] = q(i);
        timestamp = std::chrono::duration<double>(std::chrono::system_clock::now().time_since_epoch()).count();
        return Result::NoError;
    }

    // ============================================================================
    // MoveC 圆心+角度
    // ============================================================================

    Result Robot::MoveC(const Frame &pose_start, const Frame &center_frame,
                        double theta, double v_limit, double a_limit, double j_limit) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        data_ready_callback_ = [this, pose_start, center_frame, theta, v_limit, a_limit, j_limit]() -> Result {
            auto new_motion = std::make_unique<MoveCircleOffline>(
                pose_start, center_frame, theta, model.get(),
                v_limit, a_limit, j_limit, dt_);

            const int n = getJointNum();
            JntArray q_current(static_cast<unsigned int>(n));
            for (int i = 0; i < n; ++i) q_current(i) = getJointPosition(i);
            new_motion->SetInitialJointPosition(q_current);

            Result rc = new_motion->Reset();
            if (rc != Result::NoError) {
                Logger::logCode(LogLevel::Error, "Robot", static_cast<int>(rc),
                    "MoveC center-angle planning failed: result={}, angle={} rad, velocity={} m/s, acceleration={} m/s^2, jerk={} m/s^3, dt={} s.",
                    static_cast<int>(rc), theta, v_limit, a_limit, j_limit, dt_);
                return rc;
            }

            {
                std::lock_guard<std::mutex> lock(mtx_);
                motion = std::move(new_motion);
                executor->SwitchMotion(motion.get());
            }
            return Result::NoError;
        };

        if (!impl_->process_event(EventStartReq{})) {
            data_ready_callback_ = nullptr;  // 切换失败，清除无效回调
            log_ptr_->error("MoveC center-angle request rejected: state={}, enabled={}, running={}.",
                            GetStateString(), IsEnabled(), IsRunning());
            if (impl_->is(sml::state<class IDLE>)) return Result::NotEnabled;
            if (impl_->is(sml::state<class ERROR_STATE>)) return Result::Fatal;
            return Result::ConflictTaskRunning;
        }
        return Result::NoError;
    }

    // ============================================================================
    // MoveC 三点圆弧
    // ============================================================================

    Result Robot::MoveC(const Frame &pose_start, const Frame &pose_via,
                        const Frame &pose_goal,
                        double v_limit, double a_limit, double j_limit) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        data_ready_callback_ = [this, pose_start, pose_via, pose_goal, v_limit, a_limit, j_limit]() -> Result {
            auto new_motion = std::make_unique<MoveCircleOffline>(
                pose_start, pose_via, pose_goal, model.get(),
                v_limit, a_limit, j_limit, dt_);

            const int n = getJointNum();
            JntArray q_current(static_cast<unsigned int>(n));
            for (int i = 0; i < n; ++i) q_current(i) = getJointPosition(i);
            new_motion->SetInitialJointPosition(q_current);

            Result rc = new_motion->Reset();
            if (rc != Result::NoError) {
                Logger::logCode(LogLevel::Error, "Robot", static_cast<int>(rc),
                    "MoveC three-point planning failed: result={}, velocity={} m/s, acceleration={} m/s^2, jerk={} m/s^3, dt={} s.",
                    static_cast<int>(rc), v_limit, a_limit, j_limit, dt_);
                return rc;
            }

            {
                std::lock_guard<std::mutex> lock(mtx_);
                motion = std::move(new_motion);
                executor->SwitchMotion(motion.get());
            }
            return Result::NoError;
        };

        if (!impl_->process_event(EventStartReq{})) {
            data_ready_callback_ = nullptr;  // 切换失败，清除无效回调
            log_ptr_->error("MoveC three-point request rejected: state={}, enabled={}, running={}.",
                            GetStateString(), IsEnabled(), IsRunning());
            if (impl_->is(sml::state<class IDLE>)) return Result::NotEnabled;
            if (impl_->is(sml::state<class ERROR_STATE>)) return Result::Fatal;
            return Result::ConflictTaskRunning;
        }
        return Result::NoError;
    }

    Result Robot::PauseMotion() {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        //TODO: 直接判断是否支持暂停，不支持直接忽略请求
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (!executor->CanPause()) {
                log_ptr_->error("Pause rejected: current motion does not support pausing; state={}, motion_ptr={}.",
                                GetStateString(), static_cast<const void*>(motion.get()));
                return Result::FunctionNotSupported;
            }
        }

        if (!impl_->process_event(EventPauseReq{})) {
            log_ptr_->error("Pause rejected in the current state: {}.", GetStateString());
            return Result::Fatal;
        }

        return Result::NoError;
    }

    Result Robot::StopMotion() {
        auto command_lock = LockToolState();
        auto state_lock = impl_->lockState();
        if (impl_->is(sml::state<class RCI>) || impl_->is(sml::state<class STOPPING>))
            return Result::NoError;
        //TODO: 直接判断是否支持停止，不支持直接忽略，但应该都需要支持，所以后续要删掉
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (!executor->CanStop()) {
                log_ptr_->error("Stop rejected: current motion does not support stopping; state={}, motion_ptr={}.",
                                GetStateString(), static_cast<const void*>(motion.get()));
                return Result::FunctionNotSupported;
            }
        }

        if (!impl_->process_event(EventStopReq{})) {
            log_ptr_->error("Stop rejected in the current state: {}.", GetStateString());
            return Result::Fatal;
        }
        return Result::NoError;
    }

    Result Robot::ResumeMotion() {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        //TODO: 直接判断是否支持恢复，不支持直接忽略请求
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (!executor->CanResume()) {
                log_ptr_->error("Resume rejected: current motion does not support resuming; state={}, motion_ptr={}.",
                                GetStateString(), static_cast<const void*>(motion.get()));
                return Result::FunctionNotSupported;
            }
        }

        if (!impl_->process_event(EventResumeReq{})) {
            log_ptr_->error("Resume rejected in the current state: {}.", GetStateString());
            return Result::Fatal;
        }
        return Result::NoError;
    }

    // ============================================================================
    // MoveJog：连续点动 + 活性保持
    //
    // 语义分派（与 motion_fsm_executor_design.md 场景 8/9/10/11 对齐）：
    //   1) 当前 motion 已经是活跃 MoveJog  → 视为“喂饭”，转发 FeedJog()
    //   2) 当前存在其他 motion 且正在跑    → 冲突拒绝
    //   3) 其它情况                        → 新建 MoveJog，装入 executor，触发 FSM
    // ============================================================================
    Result Robot::MoveJogging(const Twist &direction,
                              JogFrame frame,
                              double speed,
                              double timeout,
                              double dir_threshold) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        rocos::Rotation R_base_frame = rocos::Rotation::Identity();
        Vector flange_to_point;

        switch (frame) {
            case JogFrame::BASE:
                break;
            case JogFrame::FLANGE:
                R_base_frame = getFlange().M;
                break;
            case JogFrame::TOOL: {
                Frame T_flange_tool;
                const Result rc = GetActiveToolFrame(T_flange_tool);
                if (rc != Result::NoError) return rc;
                Frame flange;
                const Result fk_result = ReadFlangePose(flange);
                if (fk_result != Result::NoError) return fk_result;
                R_base_frame = flange.M * T_flange_tool.M;
                flange_to_point = T_flange_tool.p;
                break;
            }
            case JogFrame::OBJECT: {
                Frame T_base_object;
                const Result rc = GetActiveObjectFrame(T_base_object);
                if (rc != Result::NoError) return rc;
                R_base_frame = T_base_object.M;
                break;
            }
        }

        Twist base_direction;
        base_direction.vel = R_base_frame * direction.vel;
        base_direction.rot = R_base_frame * direction.rot;
        return moveJogging(JogVec{base_direction}, speed, timeout, dir_threshold,
                           flange_to_point);
    }

    Result Robot::MoveJogging(const JogVec &direction, double speed,
                              double timeout, double dir_threshold) {
        return moveJogging(direction, speed, timeout, dir_threshold, Vector::Zero());
    }

    Result Robot::moveJogging(const JogVec &direction, double speed,
                             double timeout, double dir_threshold,
                             const Vector& flange_to_point) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        // ── 分支 1：已有活跃 MoveJog → 旁路喂饭 ──
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (auto *jog = dynamic_cast<MoveJog *>(motion.get())) {
                const Result rc = jog->FeedJog(direction, speed, flange_to_point);
                if (rc == Result::NoError) return rc;
            }
        }

        // ── 分支 2：其他 motion 正在运行 → 拒绝 ──
        const bool running = IsRunning();
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (motion && running) return Result::ConflictTaskRunning;
        }

        // ── 分支 3：全新启动 ──
        data_ready_callback_ = [this, direction, speed, timeout,
                                dir_threshold, flange_to_point]() -> Result {
            std::lock_guard<std::mutex> lock(mtx_);
            // STOPPED 下的 CSP 保持目标是新点动的指令起点。
            JntArray q_start;
            try {
                const bool holding_target = IsEnabled() && hardware->GetOutputSnapshot().mode == 8;
                q_start = holding_target ? hardware->GetCmdPosition() : hardware->GetPosition();
            } catch (const std::exception& error) {
                log_ptr_->error("Jog start position could not be read: {}", error.what());
                return Result::JointStateError;
            }
            Result rc = ValidateJointCommand(*model, q_start, nullptr, dt_);
            if (rc != Result::NoError) return rc;

            auto new_jog = std::make_unique<MoveJog>(dt_, timeout, model.get(), dir_threshold);
            new_jog->setInitialPosition(q_start);
            rc = new_jog->Reset();
            if (rc != Result::NoError) return rc;

            rc = new_jog->FeedJog(direction, speed, flange_to_point);
            if (rc != Result::NoError) return rc;

            motion = std::move(new_jog);
            executor->SwitchMotion(motion.get());
            return Result::NoError;
        };

        if (!impl_->process_event(EventStartReq{})) {
            data_ready_callback_ = nullptr;  // 切换失败，清除无效回调
            if (impl_->is(sml::state<class IDLE>)) return Result::NotEnabled;
            if (impl_->is(sml::state<class ERROR_STATE>)) return Result::Fatal;
            return Result::ConflictTaskRunning;
        }
        return Result::NoError;
    }

    // ============================================================================
    // MoveNullJogging — 零空间点动（伪逆投影法）
    // ============================================================================

    Result Robot::MoveNullJogging(const JntArray &intent_direction, double speed,
                                  double timeout, double dir_threshold) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        // ── 分支 1：已有活跃 MoveNullJog → 旁路喂饭 ──
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (auto *jog = dynamic_cast<MoveNullJog *>(motion.get())) {
                const Result rc = jog->FeedNullJog(intent_direction, speed);
                if (rc == Result::NoError) return rc;
            }
        }

        // ── 分支 2：其他 motion 正在运行 → 拒绝 ──
        const bool running = IsRunning();
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (motion && running) return Result::ConflictTaskRunning;
        }

        // ── 分支 3：全新启动 ──
        data_ready_callback_ = [this, intent_direction, speed, timeout, dir_threshold]() -> Result {
            auto new_jog = std::make_unique<MoveNullJog>(
                dt_, timeout, model.get(), dir_threshold);

            const int n = getJointNum();
            JntArray q_current(static_cast<unsigned int>(n));
            for (int i = 0; i < n; ++i) q_current(i) = getJointPosition(i);
            new_jog->setInitialPosition(q_current);

            Result rc = new_jog->Reset();
            if (rc != Result::NoError) return rc;

            rc = new_jog->FeedNullJog(intent_direction, speed);
            if (rc != Result::NoError) return rc;

            {
                std::lock_guard<std::mutex> lock(mtx_);
                motion = std::move(new_jog);
                executor->SwitchMotion(motion.get());
            }
            return Result::NoError;

            log_ptr_->error("executor is nullptr");
            return Result::Fatal;
        };

        if (!impl_->process_event(EventStartReq{})) {
            data_ready_callback_ = nullptr;  // 切换失败，清除无效回调
            if (impl_->is(sml::state<class IDLE>)) return Result::NotEnabled;
            if (impl_->is(sml::state<class ERROR_STATE>)) return Result::Fatal;
            return Result::ConflictTaskRunning;
        }
        return Result::NoError;
    }

    // ============================================================================
    // MoveSvdJogging — 零空间点动（SVD 基向量法）
    // ============================================================================
    // ============================================================================

    Result Robot::MoveSvdJogging(const std::vector<double> &dim_speeds,
                                 double timeout, double dir_threshold) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        // ── 分支 1：已有活跃 MoveSvdJog → 旁路喂饭 ──
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (auto *jog = dynamic_cast<MoveSvdJog *>(motion.get())) {
                const Result rc = jog->FeedSvdJog(dim_speeds);
                if (rc == Result::NoError) return rc;
            }
        }

        // ── 分支 2：其他 motion 正在运行 → 拒绝 ──
        const bool running = IsRunning();
        {
            std::lock_guard<std::mutex> lock(mtx_);
            if (motion && running) return Result::ConflictTaskRunning;
        }

        // ── 分支 3：全新启动 ──
        data_ready_callback_ = [this, dim_speeds, timeout, dir_threshold]() -> Result {
            auto new_jog = std::make_unique<MoveSvdJog>(
                dt_, timeout, model.get(), dir_threshold);

            const int n = getJointNum();
            JntArray q_current(static_cast<unsigned int>(n));
            for (int i = 0; i < n; ++i) q_current(i) = getJointPosition(i);
            new_jog->setInitialPosition(q_current);

            Result rc = new_jog->Reset();
            if (rc != Result::NoError) return rc;

            rc = new_jog->FeedSvdJog(dim_speeds);
            if (rc != Result::NoError) return rc;

            {
                std::lock_guard<std::mutex> lock(mtx_);
                motion = std::move(new_jog);
                executor->SwitchMotion(motion.get());
            }
            return Result::NoError;

            log_ptr_->error("executor is nullptr");
            return Result::Fatal;
        };

        if (!impl_->process_event(EventStartReq{})) {
            data_ready_callback_ = nullptr;  // 切换失败，清除无效回调
            if (impl_->is(sml::state<class IDLE>)) return Result::NotEnabled;
            if (impl_->is(sml::state<class ERROR_STATE>)) return Result::Fatal;
            return Result::ConflictTaskRunning;
        }
        return Result::NoError;
    }
    // ============================================================================
    // SetServoMode —— 设置伺服运动模式
    // ============================================================================

    Result Robot::SetServoMode(const std::string& mode_str) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        auto state_lock = impl_->lockState();
        if (stream_session_) return Result::ConflictTaskRunning;
        MotionMode new_mode;
        if (mode_str == "joint") {
            new_mode = MotionMode::kJointPosition;
        } else if (mode_str == "cartesian") {
            new_mode = MotionMode::kCartesianPosition;
        } else {
            log_ptr_->error("SetServoMode received unknown mode='{}'; supported modes are joint and cartesian.", mode_str);
            return Result::IllegalParameter;
        }


        // 如果当前正在伺服模式，动态更新运行中的 MoveServo
        if (impl_->is(sml::state<class SERVOING>)) {
            std::lock_guard<std::mutex> lock(mtx_);
            auto* servo = dynamic_cast<MoveServo*>(motion.get());
            if (servo) {
                const auto rc = servo->SetMode(new_mode);
                if (rc != Result::NoError) return rc;
            } else {
                log_ptr_->warn("SetServoMode cannot update the active motion: it is not a MoveServo instance.");
            }
        }

        servo_mode_ = new_mode;
        log_ptr_->info("Servo mode set to {}.", mode_str);
        return Result::NoError;
    }

    // ============================================================================
    // MoveServoing —— UDP 伺服模式
    // ============================================================================

    Result Robot::EnableRci() {
        auto command_lock = LockToolState();
        auto state_lock = impl_->lockState();
        if (rci_closing_) return Result::ConflictTaskRunning;
        if (rci_enabled_) return Result::NoError;
        if (!IsEnabled()) return Result::NotEnabled;
        if (!impl_->is(sml::state<class STOPPED>) || script_active_)
            return Result::ConflictTaskRunning;
        if (!impl_->process_event(EventRciEnable{})) return Result::ConflictTaskRunning;
        log_ptr_->info("RCI enabled; waiting for an external control session.");
        return Result::NoError;
    }

    Result Robot::StartRciControl(std::shared_ptr<ServoSession>& session,
                                  uint16_t port, const std::string& mode,
                                  uint32_t client_ipv4) {
        auto command_lock = LockToolState();
        auto state_lock = impl_->lockState();
        if (!rci_enabled_) return Result::ServoNotInitialized;
        if (rci_closing_ || rci_session_ ||
            !impl_->is(sml::state<class RCI>))
            return Result::ConflictTaskRunning;
        if (port == 0 || (mode != "joint" && mode != "cartesian"))
            return Result::IllegalParameter;
        auto next = std::make_shared<ServoSession>();
        next->client_ipv4 = client_ipv4;
        servo_mode_ = mode == "joint" ? MotionMode::kJointPosition
                                      : MotionMode::kCartesianPosition;
        rci_session_ = next;
        const auto result = StartServo(port, next);
        if (result != Result::NoError) {
            next->valid = false;
            rci_session_.reset();
            return result;
        }
        session = std::move(next);
        return Result::NoError;
    }

    Result Robot::StopRciControl() {
        auto command_lock = LockToolState();
        auto state_lock = impl_->lockState();
        if (!rci_enabled_) return Result::ServoNotInitialized;
        if (!rci_session_ || impl_->is(sml::state<class STOPPING>))
            return Result::NoError;
        return StopMotion();
    }

    Result Robot::DisableRci() {
        auto command_lock = LockToolState();
        auto state_lock = impl_->lockState();
        if (!rci_enabled_) return Result::NoError;
        rci_closing_ = true;  // 完成停止前保持入口互斥。
        if (rci_session_) {
            const auto result = StopRciControl();
            if (result != Result::NoError) impl_->process_event(EventErrorOccurred{result});
            return result;
        }
        if (!impl_->process_event(EventRciClose{})) return Result::ConflictTaskRunning;
        return Result::NoError;
    }

    void Robot::FinishRciControl() {
        if (stream_session_) {
            stream_session_->stop(stream::Reason::Stop);
            stream_session_->closed = true;
            stream_session_.reset();
        }
        if (rci_session_) rci_session_->valid = false;
        rci_session_.reset();
        rci_closing_ = false;
        disable_after_stop_ = false;
        // 发布缓存供持有运动锁的写入口读取，避免反向获取 FSM 锁。
        rci_enabled_ = impl_->is(sml::state<class RCI>);
    }

    nlohmann::json Robot::GetRciStatus() const {
        auto state_lock = impl_->lockState();
        nlohmann::json status = {{"enabled", rci_enabled_.load()},
                {"closing", rci_closing_},
                {"control_active", static_cast<bool>(rci_session_)},
                {"robot_state", GetStateString()},
                {"last_control", last_servo_status_}};
        std::lock_guard<std::mutex> lock(mtx_);
        if (auto* servo = dynamic_cast<MoveServo*>(motion.get()))
            status["current_control"] = servo->GetStatus();
        return status;
    }

    Result Robot::MoveServoing(uint16_t port,
                               std::shared_ptr<ServoSession> session) {
        auto command_lock = LockToolState();
        if (IsRciEnabled()) return Result::ConflictTaskRunning;
        return StartServo(port, std::move(session));
    }

    Result Robot::StartStreamingServo(uint64_t id, int64_t lease, std::shared_ptr<stream::Session>& out,
                                      std::shared_ptr<stream::CommitGate> gate) {
        auto command_lock = LockToolState();
        auto state_lock = impl_->lockState();
        if (!streaming_config_.enabled || !simulated_master_ || work_mode_ != "position")
            return Result::FunctionNotSupported;
        if (!IsEnabled()) return Result::NotEnabled;
        if (!id || lease <= stream::Now()) return Result::IllegalParameter;
        if (!impl_->is(sml::state<class STOPPED>) || script_active_ || rci_enabled_ || stream_session_)
            return Result::ConflictTaskRunning;

        auto limits = stream::ReadLimits(*hardware, *model, streaming_config_);
        if (!limits.valid()) return Result::IllegalParameter;
        const auto* hw = dynamic_cast<const Hardware*>(hardware.get());
        const auto ids = joint_binding_->GetModelIndexToDriveIds();
        const auto output = hardware->GetOutputSnapshot();
        const auto pdo = hardware->GetCmdPosition();
        if (!hw || ids.size() != limits.dof || output.position.rows() != limits.dof || pdo.rows() != limits.dof)
            return Result::JointStateError;
        for (unsigned i = 0; i < limits.dof; ++i) {
            const auto* drive = hw->findDriveById(ids[i]);
            if (!drive) return Result::JointStateError;
            const auto& tr = drive->transform;
            const auto scale = std::abs(tr.pos_per_unit * tr.ratio);
            if (!(scale > 0 && std::abs(output.position(i) - pdo(i)) * scale <= 1.000001))
                return Result::JointStateError;
            limits.lo[i] = std::max(limits.lo[i], drive->limit.lower);
            limits.hi[i] = std::min(limits.hi[i], drive->limit.upper);
            limits.v[i] = std::min(limits.v[i], drive->limit.vel * streaming_config_.velocity_scale);
        }
        if (!limits.valid()) return Result::IllegalParameter;
        auto next = std::make_shared<stream::Session>(id, streaming_config_, limits, stream::Now(), std::move(gate));
        next->lease = lease;
        if (std::getenv("ROCOS_STREAM_TRACE_DIR")) next->log = std::make_unique<stream::CycleLog>();
        auto servo = std::make_unique<stream::StreamingServo>(*hardware, *model, next);
        {
            std::lock_guard<std::mutex> lock(mtx_);
            auto rc = servo->Reset();
            if (rc != Result::NoError) return rc;
        }
        // The FSM invokes the callback synchronously under the state lock.
        data_ready_callback_ = [&]() {
            std::lock_guard<std::mutex> lock(mtx_);
            stream_session_ = next;
            motion = std::move(servo);
            executor->SwitchMotion(motion.get());
            last_control_progress_ns_.store(ServoSession::Now());
            servo_watchdog_armed_.store(true);
            return Result::NoError;
        };
        bool started = impl_->process_event(EventServoReq{});
        data_ready_callback_ = nullptr;
        if (!started || !stream_session_) return Result::ConflictTaskRunning;
        out = std::move(next);
        return Result::NoError;
    }

    Result Robot::StopStreamingServo(uint64_t id) {
        auto command_lock = LockToolState();
        auto state_lock = impl_->lockState();
        if (!stream_session_ || stream_session_->id != id) return Result::ServoNotInitialized;
        return StopMotion();
    }

    Result Robot::StartServo(uint16_t port, std::shared_ptr<ServoSession> session) {
        auto command_lock = LockToolState();
        // on_entry
        // 同步执行；用共享结果保留具体初始化错误，避免只返回事件接受状态。
        auto startup_result =
            std::make_shared<Result>(Result::ServoNotInitialized);
        data_ready_callback_ = [this, port, startup_result, session]() -> Result {
            Frame tool;
            const auto tool_rc = FrameRegistry::resolveTcp(
                *frames_.snapshot(), Frame::Identity(), tool);
            if (tool_rc != Result::NoError) { *startup_result = tool_rc; return tool_rc; }
            auto servo = std::make_unique<MoveServo>(
                hardware.get(), model.get(), port, servo_settings_, tool, session);
            servo->SetMode(servo_mode_);
            Result rc = servo->Reset();
            *startup_result = rc;
            if (rc != Result::NoError) {
                last_servo_status_ = servo->GetStatus();
                return rc;
            }
            {
                std::lock_guard<std::mutex> lock(mtx_);
                last_control_progress_ns_.store(ServoSession::Now());
                servo_watchdog_armed_.store(true);
                motion = std::move(servo);
                executor->SwitchMotion(motion.get());
            }
            return Result::NoError;
        };

        if (!impl_->process_event(EventServoReq{})) {
            log_ptr_->error("Servo receiver start failed: port={}.", port);
            data_ready_callback_ = nullptr;  // 切换失败，清除无效回调
            if (impl_->is(sml::state<class IDLE>)) return Result::NotEnabled;
            if (impl_->is(sml::state<class ERROR_STATE>)) return Result::Fatal;
            return Result::ConflictTaskRunning;
        }
        data_ready_callback_ = nullptr;
        return *startup_result;
    }

} // namespace rocos
