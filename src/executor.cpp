#include "executor.hpp"
#ifdef ROCOS_ENABLE_TRACE
#include "trace/recorder.hpp"
#endif
#include "move_servo.hpp"

namespace rocos {

Executor::Executor(MotionInterface* motion, ControllerInterface* controller,
                   HardwareInterface* hardware) {

  log_ptr_ = Logger::getInstance("Executor");

  SwitchMotion(motion);
  SwitchController(controller);
  SwitchHardware(hardware);

  profiler_ = std::make_unique<PerformanceProfiler>(
    std::vector<PerformanceMeasureInfo>{
        {kMotionMeasurement, "Motion"},
        {kControllerMeasurement, "Controller"},
        {kExecutorMeasurement, "Executor Update"},
        {kCycleMeasurement, "Cycle Time"}});

}

Executor::~Executor() {
  if (motion_)
    motion_->Stop();

  if (controller_)
    controller_->Reset();

  if (hardware_)
    hardware_->Reset();

  motion_ = nullptr;
  controller_ = nullptr;




}

Result Executor::Update() {

  Result res = Result::NoError;
  int sum = 0; //TODO:

  if (motion_ == nullptr || controller_ == nullptr || hardware_ == nullptr) {
    emitLogEvent(LogEventType::Result, LogModule::Executor,
                 static_cast<int>(Result::ParameterPointerEqualsNullptr));
    return Result::ParameterPointerEqualsNullptr;
  }

#ifdef ROCOS_ENABLE_TRACE
  auto* sample = trace::beginCycle();
  uint64_t phase = 0;
  if (sample) {
    for (auto& joint : sample->joints) {
      joint.reference = joint.command = std::numeric_limits<double>::quiet_NaN();
    }
  }
#endif
  auto* servo=dynamic_cast<ServoMotionInterface*>(motion_);
  auto complete=[&](Result result) {
    if (servo) servo->CompleteCycle(result);
    if (static_cast<int>(result)<0 && servo) hardware_->RequestSafetyStop();
#ifdef ROCOS_ENABLE_TRACE
    if (sample) {
      CycleSampler::sample(hardware_, *sample);
      trace::endCycle(*sample, static_cast<int>(result));
    }
#endif
    return result;
  };
  if (hardware_->SafetyStopRequested()) return complete(Result::LostHeartbeat);
  // 统计相邻 Update 入口的间隔，包含本周期的执行时间。
  profiler_->MeasureEnd(kCycleMeasurement);
  profiler_->MeasureStart(kCycleMeasurement);
  profiler_->MeasureStart(kExecutorMeasurement);

  // ① Motion → 当前参考位姿
  profiler_->MeasureStart(kMotionMeasurement);
  Reference ref;
#ifdef ROCOS_ENABLE_TRACE
  if (sample) phase = trace::nowNs();
#endif
  res = motion_->GenerateRef(ref);
#ifdef ROCOS_ENABLE_TRACE
  if (sample) {
    sample->plan_ns = trace::nowNs() - phase;
    const auto* q = std::get_if<JntArray>(&ref);
    if (q && static_cast<int>(res) >= 0) {
      for (unsigned i = 0; i < q->rows() && i < std::size(sample->joints); ++i)
        sample->joints[i].reference = (*q)(i);
    }
  }
#endif

  profiler_->MeasureEnd(kMotionMeasurement);

  if (static_cast<int>(res) < 0) {
    emitLogEvent(LogEventType::MotionFailed, LogModule::Executor, static_cast<int>(res));
    return complete(res);
  }

  sum += static_cast<int>(res);

  // ② Controller → 参考转关节指令
  profiler_->MeasureStart(kControllerMeasurement);
  JntArray q_cmd;
#ifdef ROCOS_ENABLE_TRACE
  if (sample) phase = trace::nowNs();
#endif
  res = controller_->GenerateCmd(ref, q_cmd);
#ifdef ROCOS_ENABLE_TRACE
  if (sample) {
    sample->controller_ns = trace::nowNs() - phase;
    if (static_cast<int>(res) >= 0) {
      for (unsigned i = 0; i < q_cmd.rows() && i < std::size(sample->joints); ++i)
        sample->joints[i].command = q_cmd(i);
    }
  }
#endif
  profiler_->MeasureEnd(kControllerMeasurement);

  if (static_cast<int>(res) < 0) {
    emitLogEvent(LogEventType::ControllerFailed, LogModule::Executor, static_cast<int>(res));
    return complete(res);
  }

  sum += static_cast<int>(res);


  // ③ 下发硬件
#ifdef ROCOS_ENABLE_TRACE
  if (sample) phase = trace::nowNs();
#endif
  res = controller_->UpdateCmd(q_cmd);
#ifdef ROCOS_ENABLE_TRACE
  if (sample) sample->output_ns = trace::nowNs() - phase;
#endif

  if (static_cast<int>(res) < 0) {
    emitLogEvent(LogEventType::CommandFailed, LogModule::Executor, static_cast<int>(res));
    return complete(res);
  }

  sum += static_cast<int>(res);


  profiler_->MeasureEnd(kExecutorMeasurement);

  if (sum > 0) {
    // 暂停减速完成后，规划器会持续报告到位。保持每周期校验和输出，只通知 FSM 一次。
    if (pause_completion_ == PauseCompletion::Reported) return complete(Result::NoError);
    if (pause_completion_ == PauseCompletion::Pending) pause_completion_ = PauseCompletion::Reported;
    return complete(Result::PlanFinished);
  }

  return complete(Result::NoError);
}

bool Executor::SwitchController(ControllerInterface* new_controller) {

  controller_ = new_controller;
  return true;

}

bool Executor::SwitchHardware(HardwareInterface* new_hardware) {
  hardware_ = new_hardware;
  return true;
}

bool Executor::SwitchMotion(MotionInterface* new_motion) {
  pause_completion_ = PauseCompletion::Inactive;
  motion_ = new_motion; // 资源释放只需在子类析构处理，这里只需要直接替换
  return true;
}

}  // namespace rocos
