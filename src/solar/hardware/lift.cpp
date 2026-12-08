#include "lift.hpp"
#include "pros/motors.h"
#include "pros/rotation.hpp"
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <vector>

namespace solar {
    Lift::Lift(
        pros::MotorGroup* motors,
        LiftSettings settings,
        pros::Rotation* encoder
    ):
        _motors(motors),
        _settings(settings),
        _pid(_settings.controller),
        _encoder(encoder)
    { }

    void Lift::init() {
        _motors->set_brake_mode_all(pros::E_MOTOR_BRAKE_HOLD);
        _encoder->set_reversed(true);
        if (!_lift_task) {
            _lift_task = std::make_unique<pros::Task>([this] { _taskLoop(); });
        }
    }

    void Lift::setTarget(double target, int max_voltage) {
        std::lock_guard<pros::Mutex> lock(_mutex);
        target = -target;
        _target = std::clamp(target, _settings.min_position, _settings.max_position);
        // max_voltage < 0 means "use the default from LiftSettings"
        _max_voltage = (max_voltage < 0) ? _settings.max_voltage
                                         : std::min(max_voltage, 12000);
        _settle_start = 0;
        _pid.reset();
    }

    void Lift::stop() {
        std::lock_guard<pros::Mutex> lock(_mutex);
        _target.reset();
        _settle_start = 0;
        _pid.reset();
        _motors->brake();
    }

    double Lift::getPosition() const {
        return _encoder->get_position();
    }

    std::optional<double> Lift::getTarget() const {
        std::lock_guard<pros::Mutex> lock(_mutex);
        return _target;
    }

    bool Lift::atTarget() const {
        std::lock_guard<pros::Mutex> lock(_mutex);
        if (!_target) return true;
        return std::fabs(getPosition() - *_target) <= _settings.tolerance;
    }

    bool Lift::waitUntilDone(int timeout) {
        const uint32_t start = pros::millis();
        while (!atTarget()) {
            if (timeout > 0 && pros::millis() - start >= timeout) return false;
            pros::delay(10);
        }
        return true;
    }

    void Lift::_taskLoop() {
        while (true) {
            std::optional<double> target;
            double error = 0.0;
            double output = 0.0;
            bool settled = false;
            int max_voltage = 12000;
            {
                std::lock_guard<pros::Mutex> lock(_mutex);
                target = _target;
                max_voltage = _max_voltage;
                if (target) {
                    error = *target - getPosition();
                    if (std::fabs(error) <= _settings.tolerance) {
                        if (_settle_start == 0) {
                            _settle_start = pros::millis();
                        } else if (pros::millis() - _settle_start >= _settings.settle_time) {
                            _target.reset();
                            _pid.reset();
                            _settle_start = 0;
                            settled = true;
                        }
                    } else {
                        _settle_start = 0;
                        output = _pid.update(error);
                    }
                }
            }
            if (target.has_value() && target.value() == 0.0){
                _motors->move_voltage(12000);
            }
            else if (target && !settled) {
                if (std::fabs(error) <= _settings.tolerance) {
                    _motors->brake();
                } else {
                    double voltage = std::clamp(
                        output,
                        -(double) max_voltage,
                        (double) max_voltage
                    );
                    if (std::fabs(voltage) < _settings.min_output) {
                        voltage = std::copysign(_settings.min_output, error);
                    }
                    _motors->move_voltage(static_cast<int>(voltage));
                }
            } else {
                // _motors->brake();
            }

            pros::delay(10);
        }
    }
}