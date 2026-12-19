#include "robotPorts.hpp"
#include "lemlib/chassis/odom.hpp" // lemlib::getSpeed() for the claw

// ============================== CONTROLLER ==============================
pros::Controller controller(pros::E_CONTROLLER_MASTER);

// ============================== DRIVETRAIN ==============================
// negative port = reversed motor
pros::MotorGroup leftMotors({-9, -10}, pros::MotorGearset::blue);
pros::MotorGroup rightMotors({1, 17}, pros::MotorGearset::blue);
pros::Imu imu(16);

// ============================== CASCADE ==============================
float stageCascade = 0;
PID cascadePID(0, 0, 1.4);
char c_LeftMotorPort = -2;
char c_RightMotorPort = -18;
// the two extra cascade motors. CHANGE THESE to the real ports (negate a port to reverse that motor).
char c_LeftMotor2Port = 7;
char c_RightMotor2Port = 4;
char rotationSensorPort = 5;
// limit switch at the bottom of the cascade (3-wire port on the brain). CHANGE THIS to the real port.
char cascadeLimitSwitchPort = 'A';
cascade Cascade(c_LeftMotorPort, c_RightMotorPort, rotationSensorPort, cascadeLimitSwitchPort, cascadePID,
                c_LeftMotor2Port, c_RightMotor2Port);

// ============================== CLAW ==============================
// pneumatic, 3-wire port D on the brain
char clawPort = 'D';
// distance sensor that looks into the claw for auto-close. CHANGE THIS to the real smart port.
std::uint8_t clawDistancePort = 15;
// speed kp: extra mm of trigger distance per inch/sec of robot speed (full speed is roughly 60-70 in/s). TUNE THIS.
float clawSpeedKp = 1.0f;
claw Claw(clawPort, clawDistancePort, &Cascade, clawSpeedKp, [] {
    lemlib::Pose v = lemlib::getSpeed(); // robot speed from LemLib odometry (inches per second)
    return static_cast<float>(std::hypot(v.x, v.y));
});
// auto-close: Claw.setAutoClose(true/false). Tune with Claw.autoCloseDistanceMM (default 50 mm), see subsystems/claw.hpp

// ============================== TRACKING WHEELS ==============================
// vertical: rotation sensor, reversed so driving forward counts +y. 2" wheel, 1.5" left of center (negative).
pros::Rotation verticalEnc(-19);
lemlib::TrackingWheel vertical(&verticalEnc, lemlib::Omniwheel::NEW_2, -1.5);
// horizontal (not installed). Negate the port if pushing the robot RIGHT makes x go DOWN.
// offset: front-to-back distance from the tracking center; behind center is negative.
// pros::Rotation horizontalEnc(6);
// lemlib::TrackingWheel horizontal(&horizontalEnc, lemlib::Omniwheel::NEW_2, -3);

// ============================== LEMLIB CHASSIS ==============================
//                            left motors   right motors  track width  wheels                     rpm  horizontal drift
lemlib::Drivetrain drivetrain(&leftMotors, &rightMotors, 12.5,        lemlib::Omniwheel::NEW_325, 360, 8);

//                                    kP   kI  kD  windup  small err/timeout  large err/timeout  slew
lemlib::ControllerSettings linearController(10, 0, 3, 3, 1, 100, 3, 500, 20);    // inches
lemlib::ControllerSettings angularController(3.6, 0, 14, 3, 1, 100, 3, 500, 0);  // degrees

//                        vertical1   vertical2 horizontal1 horizontal2 imu
lemlib::OdomSensors sensors(&vertical, nullptr, nullptr, nullptr, &imu);

// driver input curves:                deadband  min output  expo gain
lemlib::ExpoDriveCurve throttleCurve(3, 10, 1.019);
lemlib::ExpoDriveCurve steerCurve(3, 10, 1.019);

lemlib::Chassis chassis(drivetrain, linearController, angularController, sensors, &throttleCurve, &steerCurve);

// ============================== DISTANCE CORRECTION ==============================
// Only runs when you call DistCorrection.updateX() / updateY(). Has to come after chassis.
// port 0 = no sensor there (ignored, and not drawn on the brain screen).
// offsets: inches from the tracking center to the sensor face.
// height: inches from the floor to the middle of the sensor face. Sets how far away a wall can be before
// the sensor's cone goes over the top of it (see USABLE RANGE in subsystems/distanceCorrection.hpp).
// MEASURE THESE on the robot. 0 = skip that check.
distanceCorrection DistCorrection(chassis,
                                  {.port = 3, .forward = 0, .right = -6.0, .height = 4.0},  // left
                                  {.port = 4, .forward = 0, .right = 6.0, .height = 4.0},   // right
                                  {.port = 0, .forward = 7.5, .right = 0},   // front
                                  {.port = 0});                              // back

// FIELD MAP: field inches, (0,0) = center, +y = top of field image, walls at +/-70.2.
// Everything is padded a bit beyond its real size to cover the sensor cone.
// addRect(name, minX, minY, maxX, maxY)   addCircle(name, centerX, centerY, radius)
void addFieldObstacles() {
    auto& d = DistCorrection;

    // goals (~5.5" real -> 9" box)
    d.addRect("blueGoal1",  19.5,  43.5,  28.5,  52.5);   // ( 24,  48)
    d.addRect("blueGoal2",  43.5,  19.5,  52.5,  28.5);   // ( 48,  24)
    d.addRect("redGoal1",  -52.5, -28.5, -43.5, -19.5);   // (-48, -24)
    d.addRect("redGoal2",  -28.5, -52.5, -19.5, -43.5);   // (-24, -48)

    // cross/arrow elements on the diagonal tape (~14" tip to tip -> r 8)
    d.addCircle("cross1", -48,  48, 8.0);
    d.addCircle("cross2", -24,  24, 8.0);
    d.addCircle("cross3",  24, -24, 8.0);
    d.addCircle("cross4",  48, -48, 8.0);

    // yellow pins (~2.5" real -> r 3.5)
    d.addCircle("pinCenter",  0,   0, 3.5);
    d.addCircle("pin1",     -24,  48, 3.5);
    d.addCircle("pin2",      48,  48, 3.5);
    d.addCircle("pin3",     -48,  24, 3.5);
    d.addCircle("pin4",      24,  24, 3.5);
    d.addCircle("pin5",     -24, -24, 3.5);
    d.addCircle("pin6",      48, -24, 3.5);
    d.addCircle("pin7",     -48, -48, 3.5);
    d.addCircle("pin8",      24, -48, 3.5);

    // red/blue pins at the corners of the center diamond (r 3.5)
    d.addCircle("diamondTop",     0,  24, 3.5);
    d.addCircle("diamondBottom",  0, -24, 3.5);
    d.addCircle("diamondLeft",  -24,   0, 3.5);
    d.addCircle("diamondRight",  24,   0, 3.5);

    // stacks of 3 pins against the walls (~9.5" x 3" real -> 13" x 6")
    d.addRect("wallStackT1", -30.5,  64.0, -17.5,  70.2);  // top
    d.addRect("wallStackT2",  17.5,  64.0,  30.5,  70.2);
    d.addRect("wallStackB1", -30.5, -70.2, -17.5, -64.0);  // bottom
    d.addRect("wallStackB2",  17.5, -70.2,  30.5, -64.0);
    d.addRect("wallStackL1", -70.2,  17.5, -64.0,  30.5);  // left
    d.addRect("wallStackL2", -70.2, -30.5, -64.0, -17.5);
    d.addRect("wallStackR1",  64.0,  17.5,  70.2,  30.5);  // right
    d.addRect("wallStackR2",  64.0, -30.5,  70.2, -17.5);

    // small corner elements on the left/right walls (inside the red/blue tape boxes)
    d.addRect("cornerTL", -70.2,  55.0, -65.0,  65.0);
    d.addRect("cornerBL", -70.2, -65.0, -65.0, -55.0);
    d.addRect("cornerTR",  65.0,  55.0,  70.2,  65.0);
    d.addRect("cornerBR",  65.0, -65.0,  70.2, -55.0);

    // yellow bars in the middle of each wall (only if they stick out into the field)
    // d.addRect("barTop",    -15.0,  67.5,  15.0,  70.2);
    // d.addRect("barBottom", -15.0, -70.2,  15.0, -67.5);
    // d.addRect("barLeft",   -70.2, -15.0, -67.5,  15.0);
    // d.addRect("barRight",   67.5, -15.0,  70.2,  15.0);
}

// ============================== AI VISION SENSOR ==============================
// Has to come after chassis. See subsystems/aiVision.hpp for how to use it.
// CHANGE THESE: port, and where the lens is (inches from the tracking center, + = forward / right).
// yaw: degrees the camera is turned from the robot's front (+ = right, 180 = looking backwards).
// Mount it LEVEL: a camera tilted up or down reads distances short.
aiVision Vision(chassis, {.port = 12, .forward = 6.0, .right = 0, .yaw = 0});

// Field objects. kind/id: what the sensor reports them as:
//   VisionKind::AIObject + the AI model's class id, or VisionKind::Color + a color signature id (1-7)
//   set up in the AI Vision Utility (or Vision.setColor(id, r, g, b) in initialize()).
// width: real width in inches as the camera sees it. MEASURE THESE, distance is only as good as this number.
// minAspect / maxAspect: box height / width. A single pin is about as tall as wide, a 3-pin stack ~3x.
//   Check what the sensor actually reports (print h / w) and set these between the two.
VisionTarget CUP       {.name = "cup",       .kind = VisionKind::Color, .id = 1, .width = 4.0,                   // MEASURE
                        .minAspect = 0.5, .maxAspect = 2.5};
VisionTarget PIN       {.name = "pin",       .kind = VisionKind::Color, .id = 2, .width = 2.5,
                        .minAspect = 0.3, .maxAspect = 1.8};
VisionTarget PIN_STACK {.name = "pinStack",  .kind = VisionKind::Color, .id = 2, .width = 2.5,
                        .minAspect = 1.8, .maxAspect = 6.0};

// TAG MAP: field inches of each tag's CENTER ((0,0) = field center, +y = top of the field image, walls at +/-70.2),
// and the edge length of its black square in inches.
// addTag(id, x, y, size)
// Nothing here yet: put in the real tags (where they are on your field, which ids, what size). Until then
// estimatePose()/correctOdom() find nothing, but lockOnTag() still works (it just centers the tag).
void addFieldTags() {
    auto& v = Vision;
    (void)v;
    // examples, a tag in the middle of each wall at 8" up:
    // v.addTag(1,     0,  70.2, 6.0);  // top wall
    // v.addTag(2,  70.2,     0, 6.0);  // right wall
    // v.addTag(3,     0, -70.2, 6.0);  // bottom wall
    // v.addTag(4, -70.2,     0, 6.0);  // left wall
}
