#include "lemlib/chassis/trackingWheel.hpp"
#include "main.h"
#include "lemlib/api.hpp"
#include "pros/adi.hpp"
#include "pros/misc.h"
#include "pros/rotation.hpp"
#include "lemlib/chassis/trackingWheel.hpp"

// ================= DEVICE CONFIGURATION =================
pros::Controller controller(pros::E_CONTROLLER_MASTER);

pros::MotorGroup leftMotors({-3, 2, -1}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({11, -4, 5}, pros::MotorGearset::blue);

pros::Imu imu(19);
pros::Rotation verticalEnc(7);

// Mechanisms
pros::Motor Intake(-6, pros::MotorGearset::blue);
pros::Motor Scoring(21, pros::MotorGearset::blue);
pros::adi::Pneumatics tonguePiston('A', false);
pros::adi::Pneumatics wingPiston('B', false);

// 3. TRACKING WHEELS (Vertical Only)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -2.5);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              12.50, // 10 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 2.75" omnis
                              450, // drivetrain rpm is 360
                              8 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// lateral motion controller
lemlib::ControllerSettings linearController(5, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            30, // derivative gain (kD)
                                            3, // anti windup
                                            1, // small error range, in inches
                                            100, // small error range timeout, in milliseconds
                                            3, // large error range, in inches
                                            500, // large error range timeout, in milliseconds
                                            20 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(2, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             10, // derivative gain (kD)
                                             3, // anti windup
                                             1, // small error range, in degrees
                                             100, // small error range timeout, in milliseconds
                                             3, // large error range, in degrees
                                             500, // large error range timeout, in milliseconds
                                             10 // maximum acceleration (slew)
);

// ================= LEMLIB SETTINGS =================


// CHANGED: Replaced &horizontal with nullptr
lemlib::OdomSensors sensors(&vertical, nullptr, nullptr, nullptr, &imu);
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors);

// ================= INITIALIZATION =================
void initialize() {
    pros::lcd::initialize();

    // REMOVED: horizontalEnc.set_reversed
    verticalEnc.set_reversed(false);

    imu.reset();

    chassis.calibrate();
    chassis.setPose(0, 0, 0);

    pros::Task screenTask([]() {
        while (true) {
            auto pose = chassis.getPose();
            pros::lcd::print(0, "X: %.2f", chassis.getPose().x);
            pros::lcd::print(1, "Y: %.2f", pose.y);
            pros::lcd::print(2, "Heading: %.2f", chassis.getPose().x);
            pros::delay(20);
        }
    });
}

void disabled() {}
void competition_initialize() {}

void autonomous() {
    leftMotors.move_velocity(5);
    rightMotors.move_velocity(5);
    wingPiston.set_value(true);
	//Starting Point
    chassis.setPose(-46.95, -14.344, 180);
	// Go to center postion
    chassis.moveToPoint(-46.95, -51.154, 4000);
	// Turn towards loader
    chassis.turnToHeading(270,1000);
	// Tongue Down
    tonguePiston.set_value(true);
    pros ::delay(2000);
    leftMotors.move_velocity(25);
    rightMotors.move_velocity(25);
    Intake.move_voltage(-12000);
	// Getting the loader with the toungue
    chassis.moveToPoint(-58.93, -48.154, 500);
    chassis.moveToPoint(-58.68, -48.154, 500);
    chassis.moveToPoint(-58.93, -48.154, 500);
    chassis.moveToPoint(-58.68, -48.154, 500);
    chassis.moveToPoint(-58.93, -48.154, 500);
    chassis.moveToPoint(-58.68, -48.154, 500);
    // Moving back to center point
    chassis.moveToPoint(-36.95, -50.154, 4000, {.forwards = false});
    pros::delay(2000);
    // Pull up toungue
    tonguePiston.set_value(false);
    Intake.move_voltage(0);
    //Turn the wall
    chassis.turnToHeading(180, 1000);
    // Move into wall travel position
    chassis.moveToPoint(-36.95, -66, 1000);
    // Moving towards the movement position
    chassis.moveToPoint(-24.5, -69.5, 1000);
    // Confirming turning position
    chassis.turnToHeading(90, 1000);
    // Wall ride travel
    chassis.moveToPoint(48.95, -69.5, 2500);
    //Turn towards Reset Point
    chassis.turnToHeading(0, 1000);
    leftMotors.move_velocity(2);
    rightMotors.move_velocity(2);

	// Wall ride to reset with the wall
    chassis.moveToPoint(48.95, -84, 1000, {.forwards = false});
    // Center 2 location point
    chassis.moveToPoint(48.95, -51.454, 1000);
    // Turn towards long goal
    chassis.turnToHeading(90, 1000);
    // Goes to Long Goal
    chassis.moveToPoint(23.95, -54.05, 1000, {.forwards = false, .maxSpeed= 50});
	// Score al the blocks
    Intake.move_voltage(-12000);
    pros ::delay(1500);
    Scoring.move_voltage(-9500);
    tonguePiston.set_value(true);
    pros ::delay(3000);
    // Confirming direction of loader
    chassis.turnToHeading(90, 1000);
    Scoring.move_voltage(0);
    // Lines Up with the loader
    // chassis.moveToPoint(57.68, -55.154, 1000);
    // Gets the loader
    chassis.moveToPoint(79.287, -53.154,  3000, {.maxSpeed = 50});
    //Confirming direction of long goal
    chassis.turnToHeading(90, 1000);
    // Move long goal
    chassis.moveToPoint(9.95, -57.654, 3000, {.forwards = false, .maxSpeed = 50});
    // Score the blocks
    pros::delay(2000);
    tonguePiston.set_value(false);
    Scoring.move_voltage(-12000);
    pros::delay(2000);
    // Move back to center point and turning for wall reset
    chassis.moveToPoint(48.95, -53.154, 1000);
    //Assure postion for scoring
    chassis.turnToHeading(0, 1000);
    Intake.move_voltage(0);
    Scoring.move_voltage(0);
    // Move to wall for reset
    chassis.moveToPoint(48.95, -80, 1000, {.forwards = false});
    chassis.setPose(48.95, -80, 180);
    // Going to reverse wall ride postion
    chassis.moveToPoint(48.95, -69, 2500);
    // Turning towards the reverse wall ride
    chassis.turnToHeading(270, 1000);
    // Making it the reverse wall ride
    chassis.moveToPoint(-24.5, -69, 1000);
    chassis.turnToHeading(270, 1000);
    chassis.moveToPoint(-46.95, -51.154, 4000);
  




    // chassis.moveToPoint(48.95, -23.154, 2000);
    // chassis.moveToPoint(-64.95, -23.154, 1000);
    // chassis.moveToPoint(-64.95,0, 2000);
}

void opcontrol() {
    while (true) {
        int throttle = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_Y);
        int turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        chassis.arcade(throttle, turn);

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2)) Intake.move_voltage(12000);
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1)) Intake.move_voltage(-12000);
        else Intake.move_voltage(0);

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R2)) Scoring.move_voltage(12000);
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1)) Scoring.move_voltage(-12000);
        else Scoring.move_voltage(0);

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_Y)) wingPiston.set_value(true);
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_RIGHT)) wingPiston.set_value(false);

        if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN)) tonguePiston.set_value(true);
        else if (controller.get_digital(pros::E_CONTROLLER_DIGITAL_UP)) tonguePiston.set_value(false);

        pros::delay(10);
    }
}