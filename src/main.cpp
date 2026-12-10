#include "main.h"
#include "pros/distance.hpp"
#include "pros/motors.h"
#include "pros/rotation.hpp"
#include "pros/rtos.hpp"
#include "solar/chassis.hpp"
#include "solar/hardware/drivetrain.hpp"
#include "solar/hardware/lift.hpp"
#include "solar/hardware/sensors.hpp"
#include "solar/hardware/trackingwheel.hpp"
#include "solar/util.hpp"
#include <algorithm>
#include <atomic>
#include <cstdio>

const double DIST_FROM_GOAL = 7.0;

pros::Controller controller(pros::E_CONTROLLER_MASTER);

pros::MotorGroup rightMotors({7, 10, -8}, pros::MotorGearset::blue);
pros::MotorGroup leftMotors({-4, 3, -2}, pros::MotorGearset::blue);
pros::MotorGroup claw({-16}, pros::MotorGearset::green);
pros::Distance claw_distance(21);
std::atomic<bool> auto_claw{false};
pros::MotorGroup btoggle({13}, pros::MotorGearset::green);

pros::MotorGroup liftMotors({9, -1}, pros::MotorGearset::green); // lift motor group - ports 4, 2 (reversed)

// claw piston, ADI port H
pros::adi::Pneumatics rsalute('g', true);
pros::adi::Pneumatics lsalute('h', true);

pros::Imu imu(14);

// tracking wheels
pros::Rotation horizontal_encoder(15);
pros::Rotation vertical_encoder(6);
pros::Rotation lift_encoder(5);

solar::DriveCurve throttle_curve(
    3,
    10,
    1.019
);
solar::Drivetrain drivetrain(
	&leftMotors,
	&rightMotors,
	2.75,
    {},
    throttle_curve
);

solar::Sensors sensors(
	imu,
	solar::TrackingWheel(
		&vertical_encoder,
		2.75,
		0
	),
	solar::TrackingWheel(
		&horizontal_encoder,
		2.00,
		0
	)
);

solar::ControllerSettings linear_settings{
    .kp = 8,
    .kd = 58,
    .small_error = 0.5,
    .small_error_timeout = 100,
    .large_error = 2,
    .large_error_timeout = 500
};
solar::ControllerSettings angular_settings{
    .kp = 2,
    .kd = 13.875,
    .small_error = 1,
    .small_error_timeout = 100,
    .large_error = 5,
    .large_error_timeout = 500
};

solar::Chassis chassis(
	drivetrain,
	sensors,
	linear_settings,
	angular_settings
);

solar::Lift lift(
    &liftMotors,
    {
        .controller = solar::ControllerSettings{.kp = 4, .kd = 0},
        .tolerance = 200,
        .min_position = -9000,
        .max_position = 0
    },
    &lift_encoder
);

void autoClawTask() {
    while (true) {
        while (!auto_claw) pros::delay(20);
        bool aborted = false;
        
        claw.move_voltage(-12000);
        lift.setTarget(0);

        while (true) {
            if (!auto_claw || lift.getTarget() != 0) aborted = true;
            if (claw_distance.get_distance() < 100 || aborted) break;
            pros::delay(10);
        }
        lift.setTarget(150);
        claw.move_voltage(12000);
        pros::delay(200);
        claw.brake();
        claw.move_voltage(0);
        if (!aborted) auto_claw = false; // normal finish -> dormant
    }
}

void initialize() {
	drivetrain.set_brake_mode(pros::E_MOTOR_BRAKE_BRAKE);
    pros::Task clawTask(autoClawTask);
	chassis.init();
	lift.init();
    pros::Task loggingTask([&]() {
        // while (true) {
        //     // printf("{\"pose\":{\"x\":%.2f,\"y\":%.2f,\"theta\":%.2f},\"t\":%u}\n",
        //     //        chassis.get_pose().x, chassis.get_pose().y, chassis.get_pose().theta, pros::millis());
        //     printf("{\"x\":%.2f,\"t\":%u}\n",
        //     lift.getPosition(), pros::millis());
        //     pros::delay(100);
        // }
    });
}
void goalReset(double goalx, double goaly) {
    chassis.waitUntilDone();
    double theta = solar::degToRad(chassis.get_pose().theta);

    double x = goalx - DIST_FROM_GOAL * sin(theta);
    double y = goaly - DIST_FROM_GOAL * cos(theta);

    chassis.set_pose(x, y, chassis.get_pose().theta);
}
void driveIntoGoal(int speed = 90){
    chassis.waitUntilDone();
    drivetrain.move_raw(speed, speed);
    double lastd = -1;
    while (true) {
        double d = sensors.v_tracking_wheel.getDistance();
        double deltad = d-lastd;
        printf("{%f} {%f}\n", d, deltad);
        
        // printf("{%f}\n", sensors.v_tracking_wheel.readDeltaDistance());
        if (deltad < 0.001) break;
        lastd = d;
        pros::delay(50);
    }
}

void score() {
    lift.stop(); liftMotors.move_voltage(6000);
    pros::delay(500);
    claw.move_voltage(-12000);
}

void autonomous() {
    // pros::delay(1000);
    // lift.setTarget(5000);
    // pros::delay(1000);
    // lift.setTarget(1);
    // pros::delay(500);
    
    auto_claw = false;

    // move and score preload

    lift.setTarget(825);
	chassis.set_pose(-60, -34, 49);
    drivetrain.move_raw(50, 50);
    pros::delay(50);
    driveIntoGoal(40);
    lift.setTarget(170);
    pros::delay(140);
    claw.move_voltage(-5000);
    pros::delay(150);
	// driveIntoGoal(); 
    goalReset(-47, -23.5);
    drivetrain.move_raw(-50, -50);
    // lift.setTarget(1000);

    // //backup and grab pin 2

	chassis.moveToPoint(-54, -34, 500, {.minSpeed = 70, .earlyExitRange = 1, .motionChaining = true, .forwards = false}); // timeout was originally 850
     lift.setTarget(0);
	chassis.turnToPoint(-45, -47, 600, {.minSpeed = 40, .earlyExitRange = 5, .motionChaining = true});
	 claw.move_voltage(-12000);  //opening claw before pin approach
    pros::delay(380);
    chassis.moveToPoint(-44, -47, 500, {.goal_offset = DIST_FROM_GOAL}); 
    pros::delay(350);
    claw.move_voltage(12000);
    pros::delay(200);
    chassis.waitUntilDone(); drivetrain.move_raw(50, 50); pros::delay(100);
	chassis.turnToPoint(-47, -23.5, 400, {.minSpeed = 60, .earlyExitRange = 5, .motionChaining = true}); //timout originally 1000
    chassis.waitUntilDone();
    lift.setTarget(2100);

    // move to goal and score pin 2

    chassis.moveToPoint(-44.4, -23.2, 500, {.minSpeed = 80, .earlyExitRange = 1, .motionChaining = true, .goal_offset = DIST_FROM_GOAL});
	
    chassis.waitUntilDone();driveIntoGoal(40); goalReset(-47, -23.5);
    score();

    // back up and grab pin 3

	chassis.moveToPoint(-44, -44, 400, {.forwards = false});
    claw.move_voltage(-12000);  // opening claw before approach pin 3
    pros::delay(200);
	chassis.turnToPoint(-23.5, -23.5, 300);
    chassis.waitUntilDone();
	chassis.moveToPoint(-24.5, -22.7, 700, {.goal_offset = DIST_FROM_GOAL});
    pros::delay(700);
    claw.move_voltage(12000);
    pros::delay(200);
    chassis.waitUntilDone();

    // move to goal and score pin 3
    chassis.turnToPoint(-47, 23.5, 525);
	chassis.moveToPoint(-47, 23.5, 1200, {.earlyExitRange = 1, .motionChaining = true, .goal_offset = DIST_FROM_GOAL});
    pros::delay(500);lift.setTarget(3000);
    chassis.waitUntilDone();
    driveIntoGoal(); goalReset(-47, 23.5);
    score();

    // toggle

    chassis.moveToPoint(-47, 0, 400, {.forwards = false}); //timeout was originall 600
    chassis.waitUntilDone(); claw.brake(); lift.setTarget(1);
    rsalute.extend();
    chassis.turnToPoint(70, 0, 400); // timeout was originally 1000
    chassis.moveToPoint(-66, 0, 800, {.forwards = false});
    chassis.waitUntilDone();
    lift.setTarget(0);
    btoggle.move_voltage(-12000);
    claw.move_voltage(-12000); //opening claw for mid pin
    pros::delay(500);
    
    // middle pin grab
    chassis.turnToPoint(-22.5, 0, 400);
    chassis.moveToPoint(-22.5, 0, 800, {.goal_offset = DIST_FROM_GOAL});
    pros::delay(500);
    claw.move_voltage(12000); 
    pros::delay(500);
    chassis.waitUntilDone(); 
    lift.setTarget(5300);
    chassis.moveToPoint(5, 0, 800, {.goal_offset = DIST_FROM_GOAL});
    lift.setTarget(1500);
    chassis.waitUntilDone(); 
    claw.move_voltage(-12000);
    pros::delay(300);
}

void opcontrol() {
    lift.stop();
	chassis.cancelAllMotions();

    pros::Task mechanismTask([]() {
        int printCounter = 0;
        while (true) {
            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) {
                liftMotors.move_voltage(6000);
            } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) {
                liftMotors.move_voltage(-12000);
            } else {
                liftMotors.move_voltage(0);
            }

            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) {
                rsalute.set_value(true);
            } else {
                rsalute.set_value(false);
            }

         if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) {
                lsalute.set_value(false);
            } else {
                lsalute.set_value(true);
            }

            if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_B)) {
                btoggle.move_voltage(-12000);
            } else {
                btoggle.brake();
                btoggle.move_voltage(0);
            }

            if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_A)) {
                auto_claw = true;
            } else if (controller.get_digital_new_press(pros::E_CONTROLLER_DIGITAL_X)) {
                auto_claw = false;
            }

            if (!auto_claw) {
                if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) {
                    claw.move_voltage(12000);
                } else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) {
                    claw.move_voltage(-10000);
                }
                else {
                    claw.brake();
                    claw.move_voltage(0);
                }
            }

            if (printCounter % 50 == 0) {
				int liftHottest = (int) std::max(liftMotors.get_temperature(0), liftMotors.get_temperature(1));
				double driveHottestD = leftMotors.get_temperature(0);
				driveHottestD = std::max(driveHottestD, leftMotors.get_temperature(1));
				driveHottestD = std::max(driveHottestD, leftMotors.get_temperature(2));
				driveHottestD = std::max(driveHottestD, rightMotors.get_temperature(0));
				driveHottestD = std::max(driveHottestD, rightMotors.get_temperature(1));
				driveHottestD = std::max(driveHottestD, rightMotors.get_temperature(2));
				int driveHottest = (int) driveHottestD;
				controller.print(0, 0, "L:%dC,D:%dC", liftHottest, driveHottest);
            }
            printCounter++;

            pros::delay(10);
        }
    });

    // drivetrain loop — runs independently at a steady 10ms cadence
    while (true) {
        int leftY = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        int rightX = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        drivetrain.arcade(leftY, rightX);
        pros::delay(10);
    }
}