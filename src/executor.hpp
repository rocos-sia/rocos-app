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
#pragma once

#include <memory>

#include "controller_interface.hpp"
#include "hardware_interface.hpp"
#include "logger.hpp"
#include "motion_interface.hpp"
#include "result.hpp"
#include "types.hpp"
#include "performance_profiler.hpp"

#include <mutex>

namespace rocos {
    class Executor {
    public:
        explicit Executor(MotionInterface *motion         = nullptr,
                          ControllerInterface *controller = nullptr,
                          HardwareInterface *hardware     = nullptr);

        virtual ~Executor();

        Result Update();

        bool SwitchController(ControllerInterface *new_controller);

        bool SwitchHardware(HardwareInterface *new_hardware);

        bool SwitchMotion(MotionInterface *new_motion);

        inline Result Stop() {
            if (!motion_) return Result::Fatal;
            const auto result = motion_->Stop();
            if (result == Result::NoError) pause_completion_ = PauseCompletion::Inactive;
            return result;
        }

        inline Result Resume() {
            if (!motion_) return Result::Fatal;
            const auto result = motion_->Resume();
            if (result == Result::NoError) pause_completion_ = PauseCompletion::Inactive;
            return result;
        }

        inline Result Pause() {
            if (!motion_) return Result::Fatal;
            const auto result = motion_->Pause();
            if (result == Result::NoError) pause_completion_ = PauseCompletion::Pending;
            return result;
        }

        inline bool CanPause() const {
            if (motion_) {
                return motion_->CanPause();
            }
            return false;
        }

        inline bool CanResume() const {
            if (motion_) {
                return motion_->CanResume();
            }
            return false;
        }

        inline bool CanStop() const {
            if (motion_) {
                return motion_->CanStop();
            }
            return false;
        }


    private:
        enum class PauseCompletion { Inactive, Pending, Reported };
        PauseCompletion pause_completion_{PauseCompletion::Inactive};

        //TODO: 之所以保存接口的裸指针，是因为Executor只是拼装作用，不管理指针的生命周期
        MotionInterface *motion_{nullptr};
        ControllerInterface *controller_{nullptr};
        HardwareInterface *hardware_{nullptr};


        const int kMotionMeasurement = 0;
        const int kControllerMeasurement = 1;
        const int kExecutorMeasurement = 3;
        const int kCycleMeasurement = 4;
        std::unique_ptr<PerformanceProfiler> profiler_{nullptr};
        Logger::logger_ptr log_ptr_;

        // std::mutex mtx_;
    };
} // namespace rocos
