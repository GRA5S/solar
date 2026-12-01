#include "solar/hardware/drivetrain.hpp"
#include "pros/motor_group.hpp"
#include "solar/auto/motion.hpp"
#include "solar/util.hpp"
#include <algorithm>
#include <cassert>
#include <optional>
namespace solar {
    Drivetrain::Drivetrain(
        pros::MotorGroup* left_ports,
        pros::MotorGroup* right_ports,
        double wheel_diameter,
        DrivetrainSettings settings,
        std::optional<DriveCurve> throttle_curve,
        std::optional<DriveCurve> steer_curve
    ):
    _left_motors(left_ports),
    _right_motors(right_ports),
    _wheel_diameter(wheel_diameter),
    _settings(settings),
    _throttle_curve(throttle_curve),
    _steer_curve(steer_curve)
    {
        
    };

    void Drivetrain::setMaxSpeed(std::optional<double> maxSpeed) {
        _settings.maxSpeed = maxSpeed;
    }
    void Drivetrain::setMinSpeed(std::optional<double> minSpeed) {
        assert(!minSpeed || *minSpeed >= 0);
        assert(!(minSpeed && _settings.maxSpeed) || *minSpeed <= *_settings.maxSpeed);
        _settings.minSpeed = minSpeed;
    }
    void Drivetrain::setSlew(std::optional<double> slew) {
        assert(!slew || *slew >= 0);
        _settings.slew = slew;
    }

    void Drivetrain::arcade(std::int32_t throttle, std::int32_t turn) const {
        double curved_throttle = throttle;
		double curved_turn = turn;
        if (_throttle_curve.has_value()) {
            curved_throttle = _throttle_curve.value().curve(throttle);
        }
        if (_steer_curve.has_value()) {
            curved_turn = _steer_curve.value().curve(turn);
        }
        double left = curved_throttle + curved_turn;
        double right = curved_throttle - curved_turn;
        if (_settings.maxSpeed) {
            left = std::clamp(left, -*_settings.maxSpeed, *_settings.maxSpeed);
            right = std::clamp(right, -*_settings.maxSpeed, *_settings.maxSpeed);
        }
        if (_settings.slew) {
            left = slew(left, _prev_left, *_settings.slew);
            right = slew(right, _prev_right, *_settings.slew);
        }
        if (_settings.minSpeed) {
            left = floorMagnitude(left, *_settings.minSpeed);
            right = floorMagnitude(right, *_settings.minSpeed);
        }
        _prev_left = left;
        _prev_right = right;
        move_raw(static_cast<int>(left), static_cast<int>(right));
    }

	void Drivetrain::move_raw(int left, int right) const { // lowk kinda useless cuz the other ones dont even have drive curves atm so this is jsut the same thing as tank but ima implement uit ajnywhay for the future
		_left_motors->move(left);
        _right_motors->move(right);
	}
	void Drivetrain::stop(std::optional<DriveSide> side) const {
		if (!side || side == LEFT) _left_motors->brake();
		if (!side || side == RIGHT) _right_motors->brake();
	}
	void Drivetrain::set_brake_mode(pros::motor_brake_mode_e_t mode) const {
		_left_motors->set_brake_mode_all(mode);
		_right_motors->set_brake_mode_all(mode);
	}
}