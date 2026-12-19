#include "main.h"
#include "lemlib/api.hpp" // IWYU pragma: keep

#include "lemlib/chassis/trackingWheel.hpp"
#include "pros/misc.h"
#include "subsystems/cascade.hpp"
#include "subsystems/claw.hpp"
#include "subsystems/distanceCorrection.hpp"
#include "autonomous/autonomousRoutines.hpp" // all the autons, plus the brain screen auton selector
#include "lemlib/chassis/odom.hpp"
// set to true to turn the brain screen auton selector back on.
// while false, the selector doesn't start and autonomous() always runs the one auton written in autonomous() below.
constexpr bool USE_AUTON_SELECTOR = false;
// controller
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// motor groups
pros::MotorGroup leftMotors({-9,-10},
                            pros::MotorGearset::blue); // left motor group - ports 3 (reversed), 4, 5 (reversed)
pros::MotorGroup rightMotors({1,17}, pros::MotorGearset::blue); // right motor group - ports 6, 7, 9 (reversed)

// Inertial Sensor on port 10
pros::Imu imu(16);//was 16
float stageCascade=0;
//cascade stuff
PID cascadePID(0,0,1.4);
char c_LeftMotorPort=-2;
char c_RightMotorPort=-18;
// the two extra cascade motors. CHANGE THESE to the real ports (negate a port to reverse that motor).
char c_LeftMotor2Port=7;
char c_RightMotor2Port=4;
char rotationSensorPort=5;
// limit switch at the bottom of the cascade (3-wire port on the brain). CHANGE THIS to the real port.
char cascadeLimitSwitchPort='A';
cascade Cascade(c_LeftMotorPort,c_RightMotorPort,rotationSensorPort,cascadeLimitSwitchPort,cascadePID,c_LeftMotor2Port,c_RightMotor2Port);

//claw stuff (pneumatic, 3-wire port D on the brain)
char clawPort='D';
// distance sensor that looks into the claw for auto-close. CHANGE THIS to the real smart port.
std::uint8_t clawDistancePort=15;//
// speed kp: extra mm of trigger distance per inch/sec of robot speed (full speed is roughly 60-70 in/s). TUNE THIS.
float clawSpeedKp = 1.0f;
claw Claw(clawPort, clawDistancePort, &Cascade, clawSpeedKp, [] {
    // robot speed from LemLib odometry (inches per second)
    lemlib::Pose v = lemlib::getSpeed();
    return static_cast<float>(std::hypot(v.x, v.y));
});
// auto-close: Claw.setAutoClose(true) / Claw.setAutoClose(false)
// tune with Claw.autoCloseDistanceMM (default 50 mm), see subsystems/claw.hpp


// tracking wheels
// horizontal (lateral) tracking wheel encoder. Rotation sensor, port 20, not reversed.
// CHANGE THIS to the real port. Negate it if pushing the robot to the RIGHT makes x go DOWN.
// pros::Rotation horizontalEnc(6);
// vertical tracking wheel encoder. Rotation sensor, port 11, reversed
pros::Rotation verticalEnc(-19); // negative port = reversed, so driving forward counts +y
// horizontal (lateral) tracking wheel. 2" diameter, 5.75" offset, back of the robot (negative).
// CHANGE the wheel size (NEW_2 / NEW_275) and the offset to match the robot.
// offset = distance from the tracking center to the wheel, front-to-back: behind center is negative, in front is positive.
// lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_2, -5.75);
// vertical tracking wheel. 2.75" diameter, 2.5" offset, left of the robot (negative)
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -1.5);
// lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_2, -3);

// drivetrain settings
lemlib::Drivetrain drivetrain(&leftMotors, // left motor group
                              &rightMotors, // right motor group
                              12.5, // 12.5 inch track width
                              lemlib::Omniwheel::NEW_325, // using new 4" omnis
                              360, // drivetrain rpm is 360
                              8 // horizontal drift is 2. If we had traction wheels, it would have been 8
);

// lateral motion controller
lemlib::ControllerSettings linearController(10, // proportional gain (kP)
                                            0, // integral gain (kI)
                                            3, // derivative gain (kD)
                                            3, // anti windup
                                            1, // small error range, in inches
                                            100, // small error range timeout, in milliseconds
                                            3, // large error range, in inches
                                            500, // large error range timeout, in milliseconds
                                            20 // maximum acceleration (slew)
);

// angular motion controller
lemlib::ControllerSettings angularController(3.6, // proportional gain (kP)
                                             0, // integral gain (kI)
                                             14, // derivative gain (kD)
                                             3, // anti windup
                                             1, // small error range, in degrees
                                             100, // small error range timeout, in milliseconds
                                             3, // large error range, in degrees
                                             500, // large error range timeout, in milliseconds
                                             0 // maximum acceleration (slew)
);

// sensors for odometry
lemlib::OdomSensors sensors(&vertical, // vertical tracking wheel
                            nullptr, // vertical tracking wheel 2, set to nullptr as we don't have a second one
                            nullptr, // horizontal (lateral) tracking wheel
                            nullptr, // horizontal tracking wheel 2, set to nullptr as we don't have a second one
                            &imu // inertial sensor
);

// input curve for throttle input during driver control
lemlib::ExpoDriveCurve throttleCurve(3, // joystick deadband out of 127
                                     10, // minimum output where drivetrain will move out of 127
                                     1.019 // expo curve gain
);

// input curve for steer input during driver control
lemlib::ExpoDriveCurve steerCurve(3, // joystick deadband out of 127
                                  10, // minimum output where drivetrain will move out of 127
                                  1.019 // expo curve gain
);

// create the chassis
lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);



// distance sensor odom correction (only runs when you call DistCorrection.updateX() / updateY())
// port 0 = no sensor there (it's ignored, and not drawn on the brain screen).
// offsets: inches from the tracking center to the sensor face. (Has to come after chassis.)
  distanceCorrection DistCorrection(chassis,
      {.port = 3, .forward = 0, .right = -6.0},   // left sensor
      {.port = 4, .forward = 0, .right = 6.0},    // right sensor
      {.port = 0, .forward = 7.5, .right = 0},    // front sensor
      {.port = 0});      
/**
 * Runs initialization code. This occurs as soon as the program is started.
 *
 * All other competition modes are blocked by initialize; it is recommended
 * to keep execution time for this mode under a few seconds.
 */
void initialize() {
    
    // custom brain screen auton selector (don't call pros::lcd::initialize(), it would hide the selector)
    if (USE_AUTON_SELECTOR) {
        autonsRegister(chassis, &Cascade, &Claw);
        autonScreenStart();
    } else {
        // selector is off, so use the plain PROS text screen instead (otherwise the screen stays dark)
        pros::lcd::initialize();
    }

    chassis.calibrate(); // calibrate sensors (also zeroes both tracking wheels)
    Cascade.rotationSensor.reset_position();
    
    // --- automatic distance resets (see subsystems/distanceCorrection.hpp) ---
    // Field objects that block the sensors, in FIELD inches ((0,0) = field center, walls at +/-70.2).
    // ===================== FIELD MAP (field inches, (0,0) = center, +y = top of field image) =====================
    // Everything is padded a bit beyond its real size to cover the sensor cone.

    // ---- Goals (red/blue squares, ~5.5" real -> 9" box) ----
    DistCorrection.addRect("blueGoal1",  19.5,  43.5,  28.5,  52.5);   // ( 24,  48)
    DistCorrection.addRect("blueGoal2",  43.5,  19.5,  52.5,  28.5);   // ( 48,  24)
    DistCorrection.addRect("redGoal1",  -52.5, -28.5, -43.5, -19.5);   // (-48, -24)
    DistCorrection.addRect("redGoal2",  -28.5, -52.5, -19.5, -43.5);   // (-24, -48)

    // ---- Cross/arrow elements on the diagonal tape (~14" tip to tip -> r 8) ----
    DistCorrection.addCircle("cross1", -48,  48, 8.0);
    DistCorrection.addCircle("cross2", -24,  24, 8.0);
    DistCorrection.addCircle("cross3",  24, -24, 8.0);
    DistCorrection.addCircle("cross4",  48, -48, 8.0);

    // ---- Yellow pins on the field (~2.5" real -> r 3.5) ----
    DistCorrection.addCircle("pinCenter",  0,   0, 3.5);
    DistCorrection.addCircle("pin1",     -24,  48, 3.5);
    DistCorrection.addCircle("pin2",      48,  48, 3.5);
    DistCorrection.addCircle("pin3",     -48,  24, 3.5);
    DistCorrection.addCircle("pin4",      24,  24, 3.5);
    DistCorrection.addCircle("pin5",     -24, -24, 3.5);
    DistCorrection.addCircle("pin6",      48, -24, 3.5);
    DistCorrection.addCircle("pin7",     -48, -48, 3.5);
    DistCorrection.addCircle("pin8",      24, -48, 3.5);

    // ---- Red/blue pins at the corners of the center diamond (r 3.5) ----
    DistCorrection.addCircle("diamondTop",     0,  24, 3.5);
    DistCorrection.addCircle("diamondBottom",  0, -24, 3.5);
    DistCorrection.addCircle("diamondLeft",  -24,   0, 3.5);
    DistCorrection.addCircle("diamondRight",  24,   0, 3.5);

    // ---- Stacks of 3 pins against the walls (~9.5" x 3" real -> 13" x 6") ----
    // top wall
    DistCorrection.addRect("wallStackT1", -30.5,  64.0, -17.5,  70.2);
    DistCorrection.addRect("wallStackT2",  17.5,  64.0,  30.5,  70.2);
    // bottom wall
    DistCorrection.addRect("wallStackB1", -30.5, -70.2, -17.5, -64.0);
    DistCorrection.addRect("wallStackB2",  17.5, -70.2,  30.5, -64.0);
    // left wall
    DistCorrection.addRect("wallStackL1", -70.2,  17.5, -64.0,  30.5);
    DistCorrection.addRect("wallStackL2", -70.2, -30.5, -64.0, -17.5);
    // right wall
    DistCorrection.addRect("wallStackR1",  64.0,  17.5,  70.2,  30.5);
    DistCorrection.addRect("wallStackR2",  64.0, -30.5,  70.2, -17.5);

    // ---- Small corner elements on the left/right walls (inside the red/blue tape boxes) ----
    DistCorrection.addRect("cornerTL", -70.2,  55.0, -65.0,  65.0);
    DistCorrection.addRect("cornerBL", -70.2, -65.0, -65.0, -55.0);
    DistCorrection.addRect("cornerTR",  65.0,  55.0,  70.2,  65.0);
    DistCorrection.addRect("cornerBR",  65.0, -65.0,  70.2, -55.0);

    // ---- Yellow bars in the middle of each wall (only if they stick out into the field) ----
    // DistCorrection.addRect("barTop",    -15.0,  67.5,  15.0,  70.2);
    // DistCorrection.addRect("barBottom", -15.0, -70.2,  15.0, -67.5);
    // DistCorrection.addRect("barLeft",   -70.2, -15.0, -67.5,  15.0);
    // DistCorrection.addRect("barRight",   67.5, -15.0,  70.2,  15.0);
    // 
             // center x, y, radius
    // DistCorrection.startAuto();
    // Only turn it on when odom is in field coordinates. closeAuton uses setPose(0,0,0), so not there.
    // DistCorrection.setAutoEnabled(true);


    
    // the default rate is 50. however, if you need to change the rate, you
    // can do the following.
    // lemlib::bufferedStdout().setRate(...);
    // If you use bluetooth or a wired connection, you will want to have a rate of 10ms

    // for more information on how the formatting for the loggers
    // works, refer to the fmtlib docs

    // thread for position logging (odom and the cascade are on the selector's sensor screen)
    pros::Task screenTask([&]() {
        while (true) {
            // log position telemetry
            lemlib::telemetrySink()->info("Chassis pose: {}", chassis.getPose());
            // cascade PID tuning values (these used to be on the brain screen)
            lemlib::telemetrySink()->info("Cascade kp: {} ki: {} deg: {} stage: {}", Cascade.pid.kp, Cascade.pid.ki,
                                          Cascade.rotationSensor.get_position() / 100.0f, stageCascade);
            // with the selector off, show the same info on the brain screen
            if (!USE_AUTON_SELECTOR) {
                lemlib::Pose pose = chassis.getPose();
                pros::lcd::print(0, "X: %.2f", pose.x);
                pros::lcd::print(1, "Y: %.2f", pose.y);
                pros::lcd::print(2, "Theta: %.2f", pose.theta);
                pros::lcd::print(3, "Cascade deg: %.1f  stage: %.0f", Cascade.getHeight(), stageCascade);
                // pros::lcd::print(4, "Cascade kp: %.2f ki: %.2f", Cascade.pid.kp, Cascade.pid.ki);
                // pros::lcd::print(5, "Limit switch: %s", Cascade.atBottom() ? "pressed" : "open");
            }
            // delay to save resources
            pros::delay(50);
        }
    });
}

/**
 * Runs while the robot is disabled
 */
void disabled() {}

/**
 * runs after initialize if the robot is connected to field control
 */
void competition_initialize() {
}

// get a path used for pure pursuit
// this needs to be put outside a function
ASSET(example_txt); // '.' replaced with "_" to make c++ happy

/**
 * Runs during auto
 *
 * Runs the auton picked on the brain screen. The autons themselves are in autonomous/autonomousRoutines.hpp
 */
// The alternate auton: runs when the selector is off, and on controller runs (Timed Run / skills) when it's on.
// Swap in farAuton / SkillsAuton / playoffAuton as needed.
// ALTERNATE_ROUTE: its route preview, so the Robot info screen can place it on the field (nullptr = raw odom).
// e.g. SkillsAuton goes with &SKILLS_ROUTE.
const AutonRoute* const ALTERNATE_ROUTE = nullptr;
void alternateAuton() {
    closeAuton(chassis, &Cascade, &Claw);
}

void autonomous() {
    if (!USE_AUTON_SELECTOR) {
        alternateAuton();
    } else if (autonFromController()) {
        // started from the controller: skip the picked auton, show odom / field spot / motor temps
        autonShowInfo(ALTERNATE_ROUTE);
        alternateAuton();
    } else {
        autonRunPicked();
    }
}

/**
 * Runs in driver control
 */
bool cascadeRising = false;
//tuning pid values:
float kp;
float kd;
float ki;
bool clawToggle = false;
bool clawAutoClose = true;
void opcontrol() {
// controller
        Claw.setAutoClose(false); // turn on auto-close when the claw is extended, off when retracted

    // previous button states, for detecting the single frame a button gets pressed
    bool ldown_prev = false;
    bool r1_prev = false;
    bool x_prev = false;

    // loop to continuously update motors
    while (true) {
    
    bool l1_curr = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
    bool l2_curr = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
    bool r1_curr = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
    bool X_curr = controller.get_digital(pros::E_CONTROLLER_DIGITAL_X);
    bool ldown_curr = controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);

    // --- CASCADE ---
    // L1/L2 are hold-to-move: the cascade runs the whole time the button is held and stops on release.
    // (pros::Motor::move takes -127..127, so 127 is full power.)
    // While a goToStage PID task is running (cascadeRising), leave the motors alone so we don't fight it.
    if (!cascadeRising) {
        if (l1_curr && !l2_curr) {
            Cascade.raiseCascade(127);
        } else if (l2_curr && !l1_curr) {
            Cascade.raiseCascade(-90);
        } else if (ldown_curr && !ldown_prev) {
            Cascade.goToStage(0, cascadeRising);
        } else {
            Cascade.raiseCascade(0);
        }
    }

    // --- CLAW (pneumatic) ---
    // toggles once per press of R1 (only on the frame the button goes down, not every loop while it's held)
    if (r1_curr && !r1_prev) {
            // DistCorrection.updateY();   // fix y against the top/bottom wall

        Claw.toggle();
        clawToggle = Claw.isExtended();
    }


    //CLAW Auto-clamp
    if(X_curr&& !x_prev){
        Claw.speedKp += 0.1f;
        controller.print(0, 0, "claw kp: %.2f   ", Claw.speedKp);
//   bool ok=DistCorrection.reset(SensorSide::Left, OdomAxis::Y);
//     // lemlib::Pose p = chassis.getPose();
//     // pros::lcd::print(4, "pressed  ok=%d  shift=%.2f", ok, DistCorrection.lastShift);
//     // pros::lcd::print(5, "read=%.2f in  x=%.2f y=%.2f", DistCorrection.lastReading, p.x, p.y);
//     // pros::lcd::print(6, "%s", DistCorrection.lastError);

  
//   Claw.setAutoClose(!clawAutoClose);
//         clawAutoClose = !clawAutoClose;
//         if(clawAutoClose){
//             controller.rumble("...");

//         } else {
//             Claw.setAutoClose(false);
//             controller.rumble(".--");

//         }
    }
    ldown_prev = ldown_curr;
    r1_prev = r1_curr;
    x_prev = X_curr;

        // get joystick positions
        // get joystick positions
        const int turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        const int forward = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        chassis.arcade(forward, turn);
        // delay to save resources
        pros::delay(10);
    }
}