#pragma once
#include "AutonSelector/autonScreen.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "lemlib/pose.hpp"
#include "pros/rtos.hpp"
#include "subsystems/claw.hpp"
#include "subsystems/cascade.hpp"
#include "subsystems/distanceCorrection.hpp"
#include "driveForward.hpp"
#include "subsystems/aiVision.hpp"
#include "robotPorts.hpp"
// the distance sensor object, made in main.cpp
extern distanceCorrection DistCorrection;
// =====================================================================
// AUTONS
// ---------------------------------------------------------------------
// Every auton lives here: the code the robot runs, and right under it the route the brain screen previews.
// To add an auton:
//   1. Write the function (it gets the chassis, cascade, and claw, like the ones below).
//   2. Optionally write its route: copy each line of the auton into route:: steps (see the list in
//      include/AutonSelector/autonScreen.hpp), and set .start to where the robot starts on the field.
//   3. Add it to autonsRegister() at the bottom. The first one in the list is picked if nothing was saved.
// =====================================================================

// goToStage() keeps updating this from its own task after the auton function returns,
// so it has to outlive the auton (it can't be a local variable)
inline bool autonCascadeRising = false;

// ---------------------------------------------------------------------
// Test auton (the routine autonomous() used to run)
// ---------------------------------------------------------------------
inline void closeAuton(lemlib::Chassis &chassis, cascade *cascadeSub, claw *clawSub){
    float timer;
    //calibration
    chassis.setPose(-62.912,0.166,90);
    //remove rubber bands
    cascadeSub->raiseCascade(-100);
    pros::delay(200);
    cascadeSub->raiseCascade(0);
    //go to first stage in order to raise pin off ground
    cascadeSub->goToStage(1, autonCascadeRising);
    //toggling...
    driveBackward(chassis, 6, 600);
    driveForward(chassis, 3, 300);
    driveBackward(chassis, 6, 300);
    driveForward(chassis, 6, 300);
    //reset odometry
    chassis.turnToHeading(0, 700);
    DistCorrection.resetToWall(SensorSide::Left, OdomAxis::X, -70.0);
//   DistCorrection.reset(SensorSide::Left, OdomAxis::Y);
    //END TOGGLE
    // starts raising while the robot keeps driving (goToStage runs in its own task)
    if (cascadeSub) cascadeSub->goToStage(1, autonCascadeRising);
    chassis.moveToPoint(-47.273,-13.774,1300,{.forwards=false,.maxSpeed=60},false);
    cascadeSub->goToStage(3, autonCascadeRising,3000,75);
    pros::delay(500);
    clawSub->extend();//126
    //end of first pin
    pros::delay(500);
    //backwards and aiming with second pin
        chassis.moveToPoint(-47.783,-4.594,2000,{.forwards=true,.maxSpeed=40},false);
    DistCorrection.resetToWall(SensorSide::Left, OdomAxis::X, -70.0);
    cascadeSub->goToStage(0, autonCascadeRising,3000);
    pros::delay(100);
    clawSub->setAutoClose(true);
    chassis.turnToPoint(-30.613, -17.853, 1300, {.forwards = false});
    chassis.moveToPoint(-30.613, -17.853, 1300, {.forwards = false, .maxSpeed = 60}, false);
    pros::delay(1000);
    // chassis.turnToHeading(47, 1000);

    chassis.turnToPoint(-36.697, -23.092, 1300, {.forwards = false});

    chassis.moveToPoint(-36.697,-23.092,1300,{.forwards=false,.maxSpeed=60},false);
    DistCorrection.resetToWall(SensorSide::Right, OdomAxis::Y, -70.0);
    cascadeSub->goToStage(3, autonCascadeRising,3000);
    clawSub->extend();
    pros::delay(500);

   chassis.moveToPoint(-24.767, -23.092,2000,{.forwards=true,.maxSpeed=90},false);
    chassis.turnToHeading(220, 1000);
    clawSub->extend();
    //drives for third pin and grabs it...
   chassis.moveToPoint(-47.193, -46.562,2000,{.forwards=false,.maxSpeed=90},false);
   
   
   //grabs third pin
    chassis.turnToHeading(0, 1000);
    DistCorrection.resetToWall(SensorSide::Right, OdomAxis::X, -70.0);
    chassis.moveToPoint(-45.193, -30.562,2000,{.forwards=false,.maxSpeed=90},false);
    pros::delay(500);
    cascadeSub->goToStage(1, autonCascadeRising,3000);
    pros::delay(500);
    clawSub->extend();
    //drives backwards
    chassis.moveToPoint(-47.41, -62.336,2000,{.forwards=false,.maxSpeed=90},false);
    driveBackward(chassis, 2, 20); //resets its position




// cascadeSub->goToStage(1, autonCascadeRising,2000,70);

//    pros::delay(500);

//    clawSub->extend();
//    pros::delay(500);
//    chassis.moveToPoint(-18.87, 4.95,2000,{.forwards=true,.maxSpeed=90},false);
//    chassis.turnToHeading(132, 1000);
//     cascadeSub->goToStage(7, autonCascadeRising,2000);
//             clawSub->setAutoClose(false);
//     clawSub->extend();

//     chassis.moveToPoint(-37.77, 18.45,2000,{.forwards=false,.maxSpeed=90},false);
//             clawSub->setAutoClose(true);

//     chassis.moveToPoint(-50, 26.05,3500,{.forwards=false,.maxSpeed=30},false);
//      timer = 0;
//     while(!(clawSub->getAutoClose())){
//         if(timer>10){
//             break;
//         }
//         pros::delay(100);
//         timer++;
//     }
//        cascadeSub->goToStage(4, autonCascadeRising,3000);


//    pros::delay(500); //-24,-21
//    cascadeSub->goToStage(4, autonCascadeRising,3000);
//     pros::delay(500);
//                 clawSub->setAutoClose(false);

//     chassis.turnToHeading(266, 1000);
//     chassis.moveToPoint(-27.5,32,2000,{.forwards=false,.maxSpeed=40},false);
    
//     cascadeSub->goToStage(3, autonCascadeRising,3000,70);
    
//     pros::delay(800);
//     clawSub->extend();

//     chassis.moveToPoint(-66.6,30.3,2000,{.forwards=true,.maxSpeed=90},false);
//     chassis.setPose(-66.6,30.3,chassis.getPose().theta);
//     cascadeSub->goToStage(3, autonCascadeRising,3000,70);
//             clawSub->setAutoClose(false);

//     chassis.moveToPoint(-62.6,30.47,2000,{.forwards=true,.minSpeed=30},false);
//     chassis.turnToHeading(180.13, 1000);
//     chassis.moveToPoint(-62.6,40.6,2000,{.forwards=false,.minSpeed=30},false);
//     clawSub->retract();
//     pros::delay(700);
//     cascadeSub->goToStage(5, autonCascadeRising,3000,70);
//     chassis.moveToPoint(-64,34,2000,{.forwards=true,.minSpeed=30},false);
//     chassis.turnToHeading(267, 1000);
//         cascadeSub->goToStage(6, autonCascadeRising,3000,120);
// pros::delay(2000);
//     //end of 3 stack
//     chassis.moveToPoint(-35.01,chassis.getPose().y,2000,{.forwards=false,.maxSpeed=90},false);
//     cascadeSub->goToStage(4,autonCascadeRising);
// pros::delay(2000);
//     clawSub->extend();

//     cascadeSub->goToStage(1, autonCascadeRising);

// //5th pin:
//     chassis.moveToPoint(-66.6,30.3,2000,{.forwards=true,.maxSpeed=90},false);
//     chassis.setPose(-66.6,30.3,chassis.getPose().theta);
//     cascadeSub->goToStage(3, autonCascadeRising,3000,70);
//             clawSub->setAutoClose(false);

//     chassis.moveToPoint(-62.6,30.47,2000,{.forwards=true,.minSpeed=30},false);
//     chassis.turnToHeading(180.13, 1000);
//     chassis.moveToPoint(-62.6,40.6,2000,{.forwards=false,.minSpeed=30},false);
//     clawSub->retract();
//     pros::delay(700);
//     cascadeSub->goToStage(5, autonCascadeRising,3000,70);
//     chassis.moveToPoint(-66,34,2000,{.forwards=true,.minSpeed=30},false);
//     chassis.turnToHeading(267, 1000);
//         cascadeSub->goToStage(8, autonCascadeRising,4000,200);
// pros::delay(2000);
//     //end of 5stack
//     chassis.moveToPoint(-35.01,chassis.getPose().y-3,2000,{.forwards=false,.maxSpeed=90},false);
//     cascadeSub->goToStage(5,autonCascadeRising);
// pros::delay(2000);
//     clawSub->extend();

//     cascadeSub->goToStage(1, autonCascadeRising);
//     pros::delay(500);
//     chassis.moveToPoint(-57.01,32,2000,{.forwards=true,.maxSpeed=90},false);
//     chassis.turnToHeading(320, 1000);
// chassis.moveToPoint(-24,-10.03,4000,{.forwards=false,.maxSpeed=90},false);

    
    //end auton
//     chassis.turnToHeading(319, 1000);
//     chassis.moveToPoint(-8.01,-9.70,4000,{.forwards=false,.maxSpeed=90},false);
//end of auton
    // chassis.turnToPoint(-24.01,-22.70,2000);
    //-8,-9
    // chassis.moveToPoint(-24.01,-22.70,2000,{.forwards=false,.maxSpeed=30},false);

}
inline void farAuton(lemlib::Chassis &chassis, cascade *cascadeSub, claw *clawSub){
    chassis.setPose(0,0,0);
    cascadeSub->raiseCascade(-100);
    pros::delay(200);
        cascadeSub->raiseCascade(0);
    chassis.moveToPoint(0,-6,900,{.forwards=false},false);
    chassis.moveToPoint(0,8,900,{.minSpeed = 100},false);
    pros::delay(200);
    chassis.moveToPoint(0,-6,900,{.forwards=false},false);
    chassis.moveToPoint(0,8,900,{.minSpeed = 100},false);
    pros::delay(200);
    chassis.setPose(0,0,0);//18 for right,-15.5 for left
    chassis.moveToPoint(0,-15.35,2000,{.forwards=false,.maxSpeed=50},false);
    chassis.turnToHeading(-90, 700);

    //   DistCorrection.reset(SensorSide::Left, OdomAxis::Y);

    //END TOGGLE
    // starts raising while the robot keeps driving (goToStage runs in its own task)
    if (cascadeSub) cascadeSub->goToStage(1, autonCascadeRising);
    chassis.moveToPoint(18.8,-14.4,1300,{.forwards=false,.maxSpeed=60},false);
        chassis.turnToHeading(-97, 1200,{},false);

    // chassis.moveToPoint(20,-17,1000,{.forwards=false,.maxSpeed=10},true);
    chassis.setPose(17,-17.4,chassis.getPose().theta);
    cascadeSub->goToStage(3, autonCascadeRising,3000);
    pros::delay(500);
    clawSub->extend();//126
pros::delay(400);
chassis.moveToPoint(2.160,-16.79,1300,{.forwards=true,.maxSpeed=60},false);
chassis.turnToHeading(-131, 700);
chassis.moveToPoint(12.32,-8,1300,{.forwards=false,.maxSpeed=60},false);
chassis.turnToHeading(-90, 700);
chassis.moveToPoint(35,-6.70,1300,{.forwards=false,.maxSpeed=60},false);
pros::delay(3000);
chassis.moveToPoint(54,-8.64,1300,{.forwards=false,.maxSpeed=60},false);
    clawSub->retract();//126


// chassis.setPose(0,-65,0);
    // cascadeSub->raiseCascade(-100);
    // pros::delay(200);
    //     cascadeSub->raiseCascade(0);
    // cascadeSub->rotationSensor.reset();
    // // if (cascadeSub) cascadeSub->goToStage(3,autonCascadeRising);
    // // cascadeSub->goToStage(3,autonCascadeRising);
    // chassis.moveToPoint(0,7,700,{.forwards=false},false);
    // chassis.moveToPoint(0,-7,700,{.forwards=true},false);
    // pros::delay(200);
    // chassis.moveToPoint(0,7,700,{.forwards=false},false);
    // chassis.moveToPoint(0,-7,500,{.forwards=true,.maxSpeed=75},false);
    // pros::delay(200);
    // chassis.setPose(0,0,0);//18 for right,-15.5 for left
    // chassis.moveToPoint(0,15.5,1000,{.forwards=true},false);
    // chassis.turnToHeading(-90, 700);
//     //END TOGGLE
//     // starts raising while the robot keeps driving (goToStage runs in its own task)
//     if (cascadeSub) cascadeSub->goToStage(1, autonCascadeRising);
//     chassis.moveToPoint(18.4,-15.58,1300,{.forwards=false,.maxSpeed=60},false);
//     chassis.setPose(17,-15.5,chassis.getPose().theta);
//     // chassis.turnToHeading(82, 500);
// chassis.moveToPoint(chassis.getPose().x, -19.5, 500,{.forwards=false,.maxSpeed=60},false);
//     pros::delay(500);
//     cascadeSub->goToStage(2, autonCascadeRising);
//     clawSub->extend();//126
//     pros::delay(500);
// chassis.setPose(16.89,-15.51,chassis.getPose().theta);
// chassis.moveToPoint(8.71, -15.51, 1000,{},false);
// // /    cascadeSub->goToStage(0, autonCascadeRising);
// chassis.turnToHeading(-38, 1000);
// chassis.moveToPoint(16.14,-24.67,1400,{.forwards= false,.maxSpeed= 90});
// cascadeSub->goToStage(1, autonCascadeRising,3000);
// chassis.moveToPoint(23.56, -33.09, 1000,{.forwards= false,.maxSpeed= 50},false);
//     clawSub->retract();//126
// pros::delay(200);
// cascadeSub->goToStage(3, autonCascadeRising,3000);
// pros::delay(200);
// chassis.turnToHeading(-154, 1200);
// chassis.moveToPoint(20.53,-24.83,1400,{.forwards= false,.maxSpeed= 90},false);
// cascadeSub->goToStage(4, autonCascadeRising);
// clawSub->extend();//126
// pros::delay(3000);
// chassis.moveToPoint(2.53,-55.83,1400,{.forwards= false,.maxSpeed= 90},false);

// chassis.moveToPoint(-17.77,-36.21,2000,{.forwards= false,.maxSpeed= 90},false);
//     pros::delay(50);
//         cascadeSub->goToStage(3, autonCascadeRising,3000);


// chassis.turnToHeading(164,  1000);
// pros::delay(2000);
// chassis.moveToPoint(-26.78, -25.78, 2000,{.forwards= false,.maxSpeed= 90},false);
// clawSub->extend();
// clawSub->retract();chassis.moveToPoint(-15.03,-29.83,2000,{.forwards= false,.maxSpeed= 50},false);

// pros::delay(500);
//     chassis.moveToPoint(-5,-18.43,1000,{},false);
//     chassis.turnToHeading(126,700);
//     // //END of first score
//     pros::delay(1000);

//     chassis.moveToPoint(-8,-17.86,1000);
//     chassis.turnToHeading(37.18,700);
//     cascadeSub->goToStage(0, autonCascadeRising);
//     chassis.moveToPoint(-20,-36.5,1600,{.forwards=false,.maxSpeed=40},false);
//     clawSub->retract();


    //skills auton'

//     chassis.setPose(0,0,0);
//     cascadeSub->raiseCascade(-100);
//     pros::delay(200);
//         cascadeSub->raiseCascade(0);
//     cascadeSub->rotationSensor.reset();
//     // if (cascadeSub) cascadeSub->goToStage(3,autonCascadeRising);
//     // cascadeSub->goToStage(3,autonCascadeRising);
//     chassis.moveToPoint(0,-7,700,{.forwards=false},false);
//     chassis.moveToPoint(0,7,700,{.minSpeed = 300},false);
//     pros::delay(200);
//     chassis.moveToPoint(0,-7,700,{.forwards=false},false);
//     chassis.moveToPoint(0,7,500,{.minSpeed=300},false);
//     pros::delay(200);
//     chassis.setPose(0,0,0);//18 for right,-15.5 for left
//     chassis.moveToPoint(0,-18.5,1000,{.forwards=false},false);
//     chassis.turnToHeading(90, 700);
//     //END TOGGLE
//     // starts raising while the robot keeps driving (goToStage runs in its own task)
//     if (cascadeSub) cascadeSub->goToStage(1, autonCascadeRising);
//     chassis.moveToPoint(-18.4,-18.58,1300,{.forwards=false,.maxSpeed=60},false);
//     chassis.setPose(-17,-18.5,chassis.getPose().theta);
//     chassis.turnToHeading(81, 500);
// chassis.moveToPoint(chassis.getPose().x, -18.5, 500,{.forwards=false,.maxSpeed=60},false);
//     pros::delay(500);
//     clawSub->extend();
//         chassis.moveToPoint(-8,-17.86,1000);
//     chassis.turnToHeading(37.18,700);
//     cascadeSub->goToStage(0, autonCascadeRising);
//     chassis.moveToPoint(-20,-36.5,1600,{.forwards=false,.maxSpeed=40},false);
//     clawSub->retract();
// chassis.turnToHeading(35,700);;
// chassis.moveToPoint(-15,-31.8,1000);
//     chassis.turnToHeading(-20,700);
//     chassis.moveToPoint(-1,-49,1600,{.forwards=false,.maxSpeed=40},false);


    // chassis.moveToPoint(-21.25, -36.25, 1000,{.forwards=false,.maxSpeed=40},false);
    // // //END of first score
    // pros::delay(1000);

    // chassis.moveToPoint(-8,-17.86,1000);
    // chassis.turnToHeading(37.18,700);
    // cascadeSub->goToStage(0, autonCascadeRising);





    // pros::delay(500);
    // chassis.turnToHeading(1, 700);
    //     chassis.moveToPoint(18.75,-38.5,1000,{.forwards=false,.maxSpeed=60},false);
    //     if (cascadeSub) cascadeSub->goToStage(0, autonCascadeRising);

    //     clawSub->retract(); 
    // chassis.turnToHeading(180,1200);
    // cascadeSub->goToStage(2, autonCascadeRising);
    // chassis.moveToPoint(28,-26.48,1000,{.forwards=false,.maxSpeed=60},false);
    //     clawSub->extend(); 

//second pin is grabbed
    // chassis.turnToHeading(180, 700);
    // cascadeSub->goToStage(1, autonCascadeRising);
    // chassis.moveToPoint(25, 31, 1400,{.forwards=false,.maxSpeed=60},false);

    // if (clawSub) clawSub->extend();
    // pros::delay(600);
    // // chassis.turnToHeading(20,2000,{.minSpeed = 90},false);
    // chassis.moveToPoint(0,46,1000,{.minSpeed = 60},false);
    
    // pros::delay(600);
// chassis.turnToHeading(77,700,{},false);
    // chassis.moveToPoint(0,55,1000,{.forwards=true},false);
    // chassis.moveToPoint(15,-14,750,{.forwards=true},false);
    // chassis.moveToPoint(-10,-14.627,1000,{.forwards=false},false);
}

inline const AutonRoute TEST_ROUTE = {
    .start = {0, 60, 0},  // PLACEHOLDER: where the robot really starts on the field
    .steps = {
        route::setPose(0, 60, 0),
        // route::action("Cascade to stage 3"),
        route::moveToPoint(0,55,1000,{.minSpeed = 60},false),
        // route::acti  on("Claw extend"),
        route::delay(1000, "stop"),
        route::moveToPoint(0,60,1000,{},false),
        route::moveToPoint(0,-55,1000,{.forwards=false},false),

        // route::turnToHeading(20,2000,{.minSpeed = 90},false),
        // route::moveToPoint(14,-14,1000,{.forwards=false},false),
        // route::turnToHeading(77,700,{},false),
        // route::moveToPoint(-10,-14,1000,{.forwards=false},false),
        // route::moveToPoint(15,-14,750,{.forwards=true},false),
        // route::moveToPoint(-10,-14.627,1000,{.forwards=false},false),
    },
};

// ---------------------------------------------------------------------
// Skills auton
// ---------------------------------------------------------------------
inline const AutonRoute CLOSE_ROUTE = {
    .start = {-62.912, 0.166, 90},
    .steps = {
        route::setPose(-62.912, 0.166, 90),
        route::delay(200, "Remove rubber bands"),        // raiseCascade(-100) ... raiseCascade(0)
        route::action("Cascade to stage 1"),
        // toggling (driveBackward / driveForward, worked out from the pose before each one)
        route::moveToPoint(-68.912, 0.166, 2050, {.forwards = false}, false),  // driveBackward(chassis, 6, 600)
        route::moveToPoint(-65.912, 0.166, 2050, {}, false),                    // driveForward(chassis, 3, 300)
        route::moveToPoint(-71.912, 0.166, 2101, {.forwards = false}, false),  // driveBackward(chassis, 6, 300)
        route::moveToPoint(-65.912, 0.166, 2101, {}, false),                    // driveForward(chassis, 6, 300)
        route::turnToHeading(0, 700),
        // DistCorrection.resetToWall(SensorSide::Left, OdomAxis::X, -70.0)
        route::action("Cascade to stage 1"),
        route::moveToPoint(-47.273, -13.774, 1300, {.forwards = false, .maxSpeed = 60}, false),
        route::action("Cascade to stage 3"),
        route::delay(500),
        route::action("Claw extend"),
        route::delay(500),
        route::moveToPoint(-47.783, -4.594, 2000, {.maxSpeed = 40}, false),
        // DistCorrection.resetToWall(SensorSide::Left, OdomAxis::X, -70.0)
        route::action("Cascade to stage 0"),
        route::delay(100),
        // clawSub->setAutoClose(true)
        route::turnToPoint(-30.613, -17.853, 1300, {.forwards = false}),
        route::moveToPoint(-30.613, -17.853, 1300, {.forwards = false, .maxSpeed = 60}, false),
        route::delay(1000),
        route::turnToPoint(-36.697, -23.092, 1300, {.forwards = false}),
        route::moveToPoint(-36.697, -23.092, 1300, {.forwards = false, .maxSpeed = 60}, false),
        // DistCorrection.resetToWall(SensorSide::Right, OdomAxis::Y, -70.0)
        route::action("Cascade to stage 3"),
        route::action("Claw extend"),
        route::delay(500),
        route::moveToPoint(-24.767, -23.092, 2000, {.maxSpeed = 90}, false),
        route::turnToHeading(220, 1000),
        route::action("Claw extend"),
        route::moveToPoint(-47.193, -46.562, 2000, {.forwards = false, .maxSpeed = 90}, false),
        route::turnToHeading(0, 1000),
        // DistCorrection.resetToWall(SensorSide::Right, OdomAxis::X, -70.0)
        route::moveToPoint(-45.193, -30.562, 2000, {.forwards = false, .maxSpeed = 90}, false),
        route::delay(500),
        route::action("Cascade to stage 1"),
        route::delay(500),
        route::action("Claw extend"),
        },
};

inline void toggle(lemlib::Chassis &chassis){

}

inline void SkillsAuton(lemlib::Chassis &chassis, cascade *cascadeSub, claw *clawSub){
    closeAuton(chassis, cascadeSub, clawSub);

}

inline const AutonRoute SKILLS_ROUTE = {
    .start = {-58, -58, 2},  // PLACEHOLDER: where the robot really starts on the field
    .steps = {
        route::setPose(3,2,2),
        route::moveToPoint(116.647, 0.168, 2000),
        route::action("Cascade to stage 1"),
        route::turnToHeading(0, 900),
        route::moveToPoint(116.647, 45.765 , 2000),
        route::action("Claw retract"),
        route::delay(2000),
        route::moveToPoint(116.647, 24.679, 900,{.forwards = false}),
        route::turnToPoint(60.063,58.873,900),
        route::action("Cascade to stage 0"),
        route::moveToPoint(60, 58.873, 2000,{.maxSpeed= 120}),
        route::action("Claw extend"),
        route::turnToHeading(90, 900),
        route::moveToPoint(119.531, 58.873, 2000),
        route::action("Claw retract"),
    },
    .seconds = 60,
};

// ---------------------------------------------------------------------
// Far auton
// ---------------------------------------------------------------------
// inline void farAuton(lemlib::Chassis &chassis, cascade *cascadeSub, claw *clawSub){

// }

// ---------------------------------------------------------------------
// Close auton
// ---------------------------------------------------------------------
// inline void closeAuton(lemlib::Chassis &chassis, cascade *cascadeSub, claw *clawSub){

// }

// ---------------------------------------------------------------------
// Playoff auton
// ---------------------------------------------------------------------
inline void playoffAuton(lemlib::Chassis &chassis, cascade *cascadeSub, claw *clawSub){

}

// ---------------------------------------------------------------------
// The list on the brain screen. initialize() in main.cpp calls this.
// {"Name\n\nDescription", what it runs, its route (optional)}
// ---------------------------------------------------------------------
// The cascade and claw are optional: pass a pointer for each subsystem the robot has, leave the rest out.
// e.g. autonsRegister(chassis, &Cascade);   or   autonsRegister(chassis, &Cascade, &Claw);
// Autons skip any subsystem that wasn't passed, and the editor only offers Action blocks for the ones that were.
inline void autonsRegister(lemlib::Chassis &chassis, cascade *cascadeSub = nullptr, claw *clawSub = nullptr){
    autonsAdd({
        {"Far Side", [&chassis, cascadeSub, clawSub] { farAuton(chassis, cascadeSub, clawSub); }},
        {"Close Side", [&chassis, cascadeSub, clawSub] { closeAuton(chassis, cascadeSub, clawSub); },CLOSE_ROUTE},
        {"Skills\n\n60 s skills run", [&chassis, cascadeSub, clawSub] { SkillsAuton(chassis, cascadeSub, clawSub); }, SKILLS_ROUTE},
        {"Playoff", [&chassis, cascadeSub, clawSub] { playoffAuton(chassis, cascadeSub, clawSub); }},
    });

    // The auton editor's Action blocks (on the brain screen). The name has to match route::action("name"),
    // and the middle part is the C++ that "Print code" writes for it (it's pasted into an auton function,
    // so it uses that function's clawSub pointer).
    // {"Name", "code;", what it does}
    if (clawSub) {
        autonActionsAdd({
            {"Claw extend", "if (clawSub) clawSub->extend();", [clawSub] { clawSub->extend(); }},
            {"Claw retract", "if (clawSub) clawSub->retract();", [clawSub] { clawSub->retract(); }},
            {"Claw toggle", "if (clawSub) clawSub->toggle();", [clawSub] { clawSub->toggle(); }},
        });
    }
    if (cascadeSub) {
        autonActionsAdd({
            {"Cascade to stage 0", "cascade.goToStage(0, autonCascadeRising);", [cascadeSub] { cascadeSub->goToStage(0, autonCascadeRising); }},
            {"Cascade to stage 1", "cascade.goToStage(1, autonCascadeRising);", [cascadeSub] { cascadeSub->goToStage(1, autonCascadeRising); }},
            {"Cascade to stage 2", "cascade.goToStage(2, autonCascadeRising);", [cascadeSub] { cascadeSub->goToStage(2, autonCascadeRising); }},
            {"Cascade to stage 3", "cascade.goToStage(3, autonCascadeRising);", [cascadeSub] { cascadeSub->goToStage(3, autonCascadeRising); }},
            {"Cascade to stage 4", "cascade.goToStage(4, autonCascadeRising);", [cascadeSub] { cascadeSub->goToStage(4, autonCascadeRising); }},
            {"Cascade to stage 5", "cascade.goToStage(5, autonCascadeRising);", [cascadeSub] { cascadeSub->goToStage(5, autonCascadeRising); }},
            {"Cascade to stage 6", "cascade.goToStage(6, autonCascadeRising);", [cascadeSub] { cascadeSub->goToStage(6, autonCascadeRising); }},
        });
    }
    // when a test run is stopped early (goToStage's own task can still drive the cascade until it times out).
    // The pneumatic claw just holds where it is, so there's nothing to stop.
    autonOnStop([cascadeSub] {
        if (cascadeSub) cascadeSub->raiseCascade(0);
    });
}
