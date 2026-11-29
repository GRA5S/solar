#pragma once
#include "pros/motor_group.hpp"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "solar/auto/pid.hpp"
#include <cstdint>
#include <memory>
#include <optional>
namespace solar {
    struct LiftSettings {
        ControllerSettings controller;
        double tolerance = 2.0;
        int settle_time = 200;
        double min_output = 1500.0;
        int max_voltage = 12000;
        double min_position = -200.0;
        double max_position = 200.0;
    };
    class Lift {
        public:
            Lift(
                pros::MotorGroup* motors, 
                LiftSettings settings,
                pros::Rotation* encoder
            );
            void init();
            void setTarget(double target);
            void stop();
            double getPosition() const;
            std::optional<double> getTarget() const;
            bool atTarget() const;
            bool waitUntilDone(int timeout = 0);
        private:
            void _taskLoop();

            pros::MotorGroup* _motors;
            pros::Rotation* _encoder;
            LiftSettings _settings;
            PID _pid;                           // references _settings.controller
            std::optional<double> _target = std::nullopt;
            uint32_t _settle_start = 0;
            mutable pros::Mutex _mutex;
            std::unique_ptr<pros::Task> _lift_task;
    };
}