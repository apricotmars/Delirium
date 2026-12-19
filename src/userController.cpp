// Driver control: everything the controller does during opcontrol.
#include "robotPorts.hpp"

bool cascadeRising = false;  // true while a goToStage PID task is driving the cascade
bool clawToggle = false;
bool clawAutoClose = true;

void opcontrol() {
    Claw.setAutoClose(false);

    // previous button states, for detecting the single frame a button gets pressed
    bool ldown_prev = false, r1_prev = false, x_prev = false;

    while (true) {
        bool l1_curr = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L1);
        bool l2_curr = controller.get_digital(pros::E_CONTROLLER_DIGITAL_L2);
        bool r1_curr = controller.get_digital(pros::E_CONTROLLER_DIGITAL_R1);
        bool x_curr = controller.get_digital(pros::E_CONTROLLER_DIGITAL_X);
        bool ldown_curr = controller.get_digital(pros::E_CONTROLLER_DIGITAL_DOWN);

        // --- CASCADE ---
        // L1/L2 hold-to-move (stops on release), DOWN sends it to stage 0.
        // While a goToStage task is running, leave the motors alone so we don't fight it.
        if (!cascadeRising) {
            if (l1_curr && !l2_curr) Cascade.raiseCascade(127);
            else if (l2_curr && !l1_curr) Cascade.raiseCascade(-90);
            else if (ldown_curr && !ldown_prev) Cascade.goToStage(0, cascadeRising);
            else Cascade.raiseCascade(0);
        }

        // --- CLAW (pneumatic) --- toggles once per press of R1
        if (r1_curr && !r1_prev) {
            Claw.toggle();
            clawToggle = Claw.isExtended();
        }

        // --- CLAW auto-clamp tuning --- X bumps the speed kp
        if (x_curr && !x_prev) {
            Claw.speedKp += 0.1f;
            controller.print(0, 0, "claw kp: %.2f   ", Claw.speedKp);
            // old X action, toggling auto-close:
            // clawAutoClose = !clawAutoClose;
            // Claw.setAutoClose(clawAutoClose);
            // controller.rumble(clawAutoClose ? "..." : ".--");
        }

        ldown_prev = ldown_curr;
        r1_prev = r1_curr;
        x_prev = x_curr;

        // --- DRIVE ---
        const int turn = controller.get_analog(pros::E_CONTROLLER_ANALOG_RIGHT_X);
        const int forward = controller.get_analog(pros::E_CONTROLLER_ANALOG_LEFT_Y);
        chassis.arcade(forward, turn);

        pros::delay(10);
    }
}
