#include "vex.h"

// The code in this file is example and can be deleted

// This is example code for a push back robot with two 5.5W motors on the lower intake,
// 11W motor on the top intake, a scraper, and wing

// This function is called once at the start of user control
void Assembly::init() {
    // You can declare a task that you want to always run in user control.

    // For example a task that is always checking if the intake is moving forward while being told to,
    // and detected not, then the intake will move in reverse to unjam itself
    sixbar_left.setStopping(vex::brakeType::hold);
    sixbar_right.setStopping(vex::brakeType::hold);
} 

// You want to put this function inside the user control loop in main.
void Assembly::control() {
    static bool initialized = false;

    if (!initialized) {
        init();
        initialized = true;
    }

    // lower_intake_control();
    // upper_intake_control();
    // wing_piston_control();
    // scraper_piston_control();
    // cascadeControl();
    clawControl();
    sixBarControl();
    toggleControl();
}


// // Spins intake forward if L1 is being held, reverse if L2 is being held; stops otherwise
// void Assembly::lower_intake_control() {
//     if (Controller.ButtonL1.pressing()) {
//         lower_intake_motors.spin(fwd, 12, volt);
//     } else if (Controller.ButtonL2.pressing()) {
//         lower_intake_motors.spin(fwd, -12, volt);
//     } else {
//         lower_intake_motors.stop();
//     }
// }

// // Spins intake forward if R2 is being held, reverse if Button Down is being held; stops otherwise
// void Assembly::upper_intake_control() {
//     if (Controller.ButtonR2.pressing()) {
//         upper_intake_motor.spin(fwd, 12, volt);
//     } else if (Controller.ButtonDown.pressing()) {
//         upper_intake_motor.spin(fwd, -12, volt);
//     } else {
//         upper_intake_motor.stop();
//     }
// }

// // Extends piston when button R1 is pressed, releases otherwise 
// void Assembly::wing_piston_control() {
//     if (Controller.ButtonR1.pressing()) {
//         wing_piston.open();
//     } else {
//         wing_piston.close();
//     }
// }

// // Extends or retracts piston when button A is pressed, 
// // can only extend or retract again until button A is released and pressed again
// void Assembly::scraper_piston_control() {
//     if (btnA_new_press(Controller.ButtonA.pressing())) {
//         scraper_piston.toggle();
//     }
// }

// void Assembly::cascadeControl(){
//     if (Controller.ButtonR1.pressing()) {
//         cascade_left.spin(fwd, 8, volt);
//         cascade_right.spin(reverse, 8, volt);
//     } 
//     else if (Controller.ButtonR2.pressing()) {
//         cascade_left.spin(reverse, 8, volt);
//         cascade_right.spin(fwd, 8 , volt);
//     } 
//     else if (Controller.ButtonL1.pressing()) {
//         cascade_left.spin(reverse, 8, volt);
//         cascade_right.spin(reverse, 8, volt);
//     } 
//     else if (Controller.ButtonL2.pressing()) {
//         cascade_left.spin(fwd, 8, volt);
//         cascade_right.spin(fwd, 8, volt);
//     } 
//     else { 
//         cascade_left.stop();
//         cascade_right.stop();
//     }
// }

// ---------------- Driver lift bump ----------------
// When the driver clamps and the clamp distance sensor sees something in the claw,
// the six-bar lifts a little so the object clears the ground.
static const double lift_bump_detect_mm = 40;    // object must be this close to count as "in the claw" (mm)
static const double lift_bump_revs      = 0.08;  // how far to raise the lift (motor revs, same units as autons)
static const double lift_bump_volts     = 12;     // how hard to raise it
static const int    lift_bump_delay_ms = 200;    // wait this long after clamping before lifting
static bool lift_bump_active = false;            // true while the bump is moving; R1/R2 cancel it
static bool lift_bump_pending = false;           // true while waiting out the delay after a clamp
static uint32_t lift_bump_start_time = 0;        // when the clamp happened (ms)

static void start_lift_bump() {
    Assembly::sixbar_left.spinFor(fwd, lift_bump_revs, rev, lift_bump_volts, volt, false);
    Assembly::sixbar_right.spinFor(reverse, lift_bump_revs, rev, lift_bump_volts, volt, false);
    lift_bump_active = true;
}

// Up opens the claw, Down closes it, X flips whichever state it is in.
// Each acts on the press itself, and the solenoid latches, so the claw stays
// where it was last commanded instead of needing a button held down.
void Assembly::clawControl() {
    // Local edge detectors: the btn*_new_press macros share one static per
    // button across the whole program, and the UI task already uses them.
    // Start as "already held" so a button still held when driver control begins
    // (e.g. the X press that closes the auton selector) is ignored until released.
    static bool prev_up = true, prev_down = true, prev_toggle = true;

    bool up = Controller.ButtonUp.pressing();
    bool down = Controller.ButtonDown.pressing();
    bool toggle = Controller.ButtonX.pressing();

    bool was_open = claw_is_open();

    if (up && !prev_up) {
        claw.open();
    } else if (down && !prev_down) {
        claw.close();
    } else if (toggle && !prev_toggle) {
        claw.toggle();
    }

    // Driver just clamped: if something is actually in the claw, lift it slightly
    if (was_open && !claw_is_open()) {
        bool in_claw = clamp_distance.isObjectDetected() &&
                       clamp_distance.objectDistance(vex::distanceUnits::mm) <= lift_bump_detect_mm;
        if (in_claw) {
            lift_bump_pending = true;
            lift_bump_start_time = vex::timer::system();
        }
    }

    // Cancel the pending bump if the claw reopened or the driver moves the lift
    if (lift_bump_pending) {
        bool driver_input = Controller.ButtonR1.pressing() || Controller.ButtonR2.pressing();
        if (claw_is_open() || driver_input) {
            lift_bump_pending = false;
        } else if (vex::timer::system() - lift_bump_start_time >= (uint32_t)lift_bump_delay_ms) {
            lift_bump_pending = false;
            start_lift_bump();
        }
    }

    prev_up = up;
    prev_down = down;
    prev_toggle = toggle;
}

void Assembly::sixBarControl(){
    // Let a lift bump finish unless the driver takes over with R1/R2
    if (lift_bump_active) {
        bool driver_input = Controller.ButtonR1.pressing() || Controller.ButtonR2.pressing();
        bool done = sixbar_left.isDone() && sixbar_right.isDone();
        if (driver_input || done) {
            lift_bump_active = false;
        } else {
            return;
        }
    }

    if (Controller.ButtonR1.pressing()) {
        sixbar_left.spin(fwd, 9.5, volt);
        sixbar_right.spin(reverse, 9.5, volt);
    } 
    else if (Controller.ButtonR2.pressing()) {
        // Lowering speed (volts): lower = slower. Gravity helps, so keep this small.
        const double lift_lower_volts = 2;
        sixbar_left.spin(reverse, lift_lower_volts, volt);
        sixbar_right.spin(fwd, lift_lower_volts, volt);
    } 
    else{
        sixbar_left.stop();
        sixbar_right.stop();
    }
}

void Assembly::toggleControl(){
    if (Controller.ButtonL1.pressing()) {
        toggle.spin(fwd, 12, volt);
    } 
    else if (Controller.ButtonL2.pressing()) {
        toggle.spin(reverse, 12, volt);
    } 
    else{
        toggle.stop();
    }
}

// Smallest bounding box that counts as the toggle, tuned so stray specks of color are ignored.
static const int toggle_min_area = 25000;

// Max time a toggle flip may spin before giving up and moving on with the auton.
static const int toggle_flip_timeout_ms = 1500;

// Shows what the camera saw when a toggle flip ended, so field problems can be diagnosed.
// Brain screen bottom line: result, how many objects of that color, and the size of the biggest.
// Rumbles the controller if the flip timed out (camera never saw the color big enough).
static void report_toggle_flip(const char* color, vex::aivision::colordesc& desc, bool timed_out) {
    int count = Assembly::ai_vision.takeSnapshot(desc, 6);
    int area = count > 0 ? Assembly::ai_vision.objects[0].width * Assembly::ai_vision.objects[0].height : 0;
    Brain.Screen.printAt(10, 230, true, "toggle %s: %s count=%d area=%d (need %d)      ", color, timed_out ? "TIMEOUT" : "ok", count, area, toggle_min_area);
    if (timed_out) Controller.rumble("---");
}

//Spins the toggle until the camera sees red, then stops and holds.
void Assembly::flip_toggle_to_red() {
    vex::timer flip_timer;  // gives up after toggle_flip_timeout_ms so camera can't stall the auton
    while (!(ai_vision.takeSnapshot(red_toggle, 6) > 0 && ai_vision.objects[0].width * ai_vision.objects[0].height >= toggle_min_area)) {
        if (flip_timer.time(msec) >= toggle_flip_timeout_ms) break;
        toggle.spin(fwd, 12, volt);
        vex::task::sleep(20);
    }
    toggle.stop();
    report_toggle_flip("red", red_toggle, flip_timer.time(msec) >= toggle_flip_timeout_ms);
}

// Spins the toggle until the camera sees blue, then stops and holds
void Assembly::flip_toggle_to_blue() {
    vex::timer flip_timer;  // gives up after toggle_flip_timeout_ms so camera can't stall the auton
    while (!(ai_vision.takeSnapshot(blue_toggle, 6) > 0 && ai_vision.objects[0].width * ai_vision.objects[0].height >= toggle_min_area)) {
        if (flip_timer.time(msec) >= toggle_flip_timeout_ms) break;
        toggle.spin(fwd, 12, volt);
        vex::task::sleep(20);
    }
    toggle.stop();
    report_toggle_flip("blue", blue_toggle, flip_timer.time(msec) >= toggle_flip_timeout_ms);
}


// ---------------- Six bar moves for autons ----------------
// sixbar_move() starts both sides moving, then watches them (in the background, or inline if wait = true).
// Each side ends one of three ways:
//   reached its target   -> holds there, same as the old spinFor
//   blocked (stuck short of the target for sixbar_stall_ms) -> lowering: coast so it rests on whatever stopped it
//                                                           -> lifting: hold where it is, stop pushing
//   took longer than sixbar_timeout_ms -> same as blocked
// So an unreachable target (lowering into the floor or a goal) no longer stalls the motors until the next command.

static const int    sixbar_timeout_ms     = 2000;  // give up on a move after this long
static const int    sixbar_stall_grace_ms = 150;   // let the arm get moving before checking for a stall
static const int    sixbar_stall_ms       = 200;   // stuck this long = blocked
static const double sixbar_stall_pct      = 3;     // slower than this (% of max speed) counts as stuck
static const double sixbar_near_revs      = 0.03;  // this close to the target counts as arriving, not stuck
static const int    sixbar_loop_ms        = 10;

struct SixbarSide {
    mik::motor_group* group;
    double target;   // where the group's average encoder should end up (rev)
    bool finished;
    int stuck_ms;
};

static SixbarSide sixbar_sides[2];
static bool sixbar_lowering = false;
static vex::task sixbar_task;
static bool sixbar_task_running = false;

static double group_speed_pct(mik::motor_group& group) {
    double total = 0;
    for (auto* m : group.getMotors()) total += fabs(m->velocity(vex::velocityUnits::pct));
    return group.count() > 0 ? total / group.count() : 0;
}

static int sixbar_monitor() {
    vex::timer move_timer;
    while (true) {
        bool all_finished = true;
        int elapsed = move_timer.time(msec);

        for (auto& side : sixbar_sides) {
            if (side.finished) continue;
            if (side.group->isDone()) { side.finished = true; continue; }

            double error = fabs(side.target - side.group->averagePosition(rev));
            bool slow = group_speed_pct(*side.group) < sixbar_stall_pct;
            if (elapsed > sixbar_stall_grace_ms && slow && error > sixbar_near_revs) {
                side.stuck_ms += sixbar_loop_ms;
            } else {
                side.stuck_ms = 0;
            }

            if (side.stuck_ms >= sixbar_stall_ms || elapsed >= sixbar_timeout_ms) {
                side.group->stop(sixbar_lowering ? vex::brakeType::coast : vex::brakeType::hold);
                side.finished = true;
                continue;
            }
            all_finished = false;
        }

        if (all_finished) break;
        vex::task::sleep(sixbar_loop_ms);
    }
    sixbar_task_running = false;
    return 0;
}

void Assembly::sixbar_cancel() {
    if (sixbar_task_running) sixbar_task.stop();
    sixbar_task_running = false;
}

void Assembly::sixbar_move(double revs, double volts, bool wait) {
    sixbar_cancel();  // a new move replaces the old one

    // Left side goes up with fwd, right side goes up with reverse
    double distance = fabs(revs);
    vex::directionType left_dir  = revs >= 0 ? fwd : reverse;
    vex::directionType right_dir = revs >= 0 ? reverse : fwd;

    sixbar_sides[0] = {&sixbar_left,  sixbar_left.averagePosition(rev)  + revs, false, 0};
    sixbar_sides[1] = {&sixbar_right, sixbar_right.averagePosition(rev) - revs, false, 0};
    sixbar_lowering = revs < 0;

    sixbar_left.spinFor(left_dir, distance, rev, volts, volt, false);
    sixbar_right.spinFor(right_dir, distance, rev, volts, volt, false);

    if (wait) {
        sixbar_monitor();
    } else {
        sixbar_task_running = true;
        sixbar_task = vex::task(sixbar_monitor);
    }
}


// ---------------- Auto-clamp ----------------
// Closes the claw when the clamp distance sensor sees something right at the clamp.
// Runs as a background task during autons, alongside the normal claw.open()/claw.close() calls.
//
// ARMED    -> object within clamp_trigger_mm for clamp_trigger_ms while claw is open -> close claw, DISARM
// DISARMED -> nothing within clamp_rearm_mm for clamp_rearm_ms -> ARM again
// Also disarms whenever the claw is closed on something (e.g. a preload or an auton claw.close()),
// so opening the claw to drop that object never re-grabs it.
// Auto-clamp only ever closes the claw, never opens it.

static const double clamp_trigger_mm = 50;    // clamp when object is this close (mm)
static const double clamp_rearm_mm   = 120;   // re-arm once object is farther than this (mm)
static const int    clamp_trigger_ms = 20;    // object must stay close this long before clamping
static const int    clamp_rearm_ms   = 300;   // must stay clear this long before re-arming
static const int    clamp_loop_ms    = 10;

// claw.open() physically closes the claw (piston is plumbed backwards), so these swap them.
void Assembly::claw_grab()    { claw.open(); }
void Assembly::claw_release() { claw.close(); }
bool Assembly::claw_is_open() { return !claw.state(); }

bool Assembly::wait_for_clamp(int timeout_ms) {
    vex::timer t;
    while (claw_is_open() && t.time(msec) < timeout_ms) {
        vex::task::sleep(10);
    }
    if (claw_is_open()) {
        claw_grab();  // sensor didn't see it in time: grab anyway
        return false;
    }
    return true;
}

static vex::task auto_clamp_task;
static bool auto_clamp_running = false;
static volatile bool auto_clamp_arm_request = false;  // set by arm_auto_clamp(), read by the loop

void Assembly::arm_auto_clamp() { auto_clamp_arm_request = true; }

static int auto_clamp_loop() {
    auto_clamp_arm_request = false;  // ignore requests left over from a previous run
    bool armed = true;
    int close_time = 0;
    int clear_time = 0;

    while (true) {
        bool detected = Assembly::clamp_distance.isObjectDetected();
        double dist = Assembly::clamp_distance.objectDistance(vex::distanceUnits::mm);
        bool object_close = detected && dist <= clamp_trigger_mm;
        bool object_clear = !detected || dist > clamp_rearm_mm;
        bool claw_open = Assembly::claw_is_open();

        if (auto_clamp_arm_request) {
            // Auton says we've left the last goal: arm now instead of waiting to see clear
            auto_clamp_arm_request = false;
            armed = true;
            close_time = 0;
            clear_time = 0;
        }

        if (!claw_open && !object_clear) {
            // Claw is holding something: don't re-grab it when it gets opened
            armed = false;
        }

        if (armed) {
            if (object_close && claw_open) {
                close_time += clamp_loop_ms;
                if (close_time >= clamp_trigger_ms) {
                    Assembly::claw_grab();
                    Controller.rumble(".");  // feedback so you can tell auto-clamp fired
                    armed = false;
                    close_time = 0;
                    clear_time = 0;
                }
            } else {
                close_time = 0;
            }
        } else {
            if (object_clear) {
                clear_time += clamp_loop_ms;
                if (clear_time >= clamp_rearm_ms) {
                    armed = true;
                    clear_time = 0;
                }
            } else {
                clear_time = 0;
            }
        }

        vex::task::sleep(clamp_loop_ms);
    }
    return 0;
}

void Assembly::start_auto_clamp() {
    if (auto_clamp_running) auto_clamp_task.stop();
    auto_clamp_task = vex::task(auto_clamp_loop);
    auto_clamp_running = true;
}

void Assembly::stop_auto_clamp() {
    if (auto_clamp_running) auto_clamp_task.stop();
    auto_clamp_running = false;
}
