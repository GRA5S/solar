#pragma once
#include "solar/auto/motion.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.h"
#include <cstdint>
#include <optional>
namespace solar {
    struct DrivetrainSettings {
        std::optional<double> maxSpeed = std::nullopt;
        std::optional<double> minSpeed = std::nullopt;
        std::optional<double> slew = std::nullopt;
    };
    class Drivetrain{
        public:
            Drivetrain(
                pros::MotorGroup* left_ports,
                pros::MotorGroup* right_ports,
                double wheel_diameter,
                DrivetrainSettings settings = {}
            );
            void move_raw(int left, int right) const;
            void stop(std::optional<DriveSide> side = std::nullopt) const;
            void arcade(std::int32_t throttle, std::int32_t turn) const;
            void set_brake_mode(pros::motor_brake_mode_e_t mode) const;
            void setMaxSpeed(std::optional<double> maxSpeed);
            void setMinSpeed(std::optional<double> minSpeed);
            void setSlew(std::optional<double> slew);
        private:
            // hardware
			pros::MotorGroup* _left_motors;
			pros::MotorGroup* _right_motors;
			double _wheel_diameter;

            // settings
            DrivetrainSettings _settings;
            mutable double _prev_left = 0;
            mutable double _prev_right = 0;
    };
}