#include "vex.h"

task UI;

// If you want to disable Brain UI, cut wireless upload times to ~7s
// Go into `makefile` and set `FAST_COMPILE = 1`
static int run_UI() {
    UI_init();
    UI_render();
    return 0;
}

static int run_pin_test() {
    Assembly::test_pin_alignment();
    return 0;
}

void pre_auton() {
    init({
        // Running the auton selector on the controller disables user control,
        // press X on the controller to close auton selector and enable user control
        .enable_controller_selector = true,

        // Warns disconnected motors and chassis devices. 
        // Displayed on `Error Data` on Config Tab
        .check_disconnected_devices = true
    });

    default_constants();

    UI = task(run_UI);
}

void auton(void) {
    UI.stop();
    assembly.start_auto_clamp();
    auton_scr->start_auton();
}

void user_control(void) {
    while (chassis.calibrating) { task::sleep(50); }

    // Auto-clamp is for autons only; switch it off for driver
    assembly.stop_auto_clamp();
    assembly.sixbar_cancel();  // driver takes over the six bar

    // If auton was cut off by the field, stop the live position display
    auton_scr->stop_odom_display();

    // How you want your drivetrain to stop during driver
    chassis.set_brake_type(brakeType::coast);

    while (true) {
        if (!control_disabled()) {
            // Add your user control code here

            
            chassis.control(drive_mode::SPLIT_ARCADE);
            assembly.control();
        }
        task::sleep(5);
    }
}

int main() {
    Competition.autonomous(auton);
    Competition.drivercontrol(user_control);

    pre_auton();

    // Pin vision test: prints LEFT/RIGHT/ALIGNED to the terminal. Set to false when done testing.
    const bool run_pin_vision_test = true;
    if (run_pin_vision_test) {
        task pin_test(run_pin_test);
    }

    while (true) {
        task::sleep(100);
    }
}
