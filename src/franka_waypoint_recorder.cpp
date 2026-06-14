/*#include <franka/robot.h>
#include <franka/exception.h>
#include <franka/gripper.h>
#include <iostream>
#include <iomanip>
#include <vector>
#include <array>
#include <thread>
#include <atomic>
#include <mutex>
#include <termios.h>
#include <unistd.h>

#include "examples_common.h"

// ── Types ──────────────────────────────────────────────────────────────────────
using JointAngles = std::array<double, 7>;

struct Waypoint {
    JointAngles q;
    double gripper_width;   // metres; saved at time of 's' press
};

// ── Gripper constants ──────────────────────────────────────────────────────────
constexpr double GRIPPER_OPEN_WIDTH  = 0.08;   // fully open  (~80 mm)
constexpr double GRIPPER_CLOSE_WIDTH = 0.00;   // fully closed
constexpr double GRIPPER_SPEED       = 0.1;    // m/s

// ── Raw terminal mode ──────────────────────────────────────────────────────────
static termios g_original_term;

void setRawMode(bool enable) {
    if (enable) {
        tcgetattr(STDIN_FILENO, &g_original_term);
        termios raw = g_original_term;
        raw.c_lflag &= ~(ICANON | ECHO);
        raw.c_cc[VMIN] = 1; raw.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    } else {
        tcsetattr(STDIN_FILENO, TCSANOW, &g_original_term);
    }
}

// ── Helpers ────────────────────────────────────────────────────────────────────
void printJoints(const JointAngles& q) {
    std::cout << std::fixed << std::setprecision(1);
    for (size_t i = 0; i < q.size(); ++i)
        std::cout << "  q" << (i+1) << "=" << q[i] * 180.0 / M_PI << "°";
}

void printWaypoint(const Waypoint& wp) {
    printJoints(wp.q);
    std::cout << std::fixed << std::setprecision(1)
              << "  gripper=" << wp.gripper_width * 1000.0 << " mm";
}

// ── Non-blocking gripper command (gripper.move() is blocking — run detached) ──
// A mutex prevents overlapping commands crashing the gripper driver.
std::mutex gripper_mutex;

void sendGripperMove(franka::Gripper& gripper, double width) {
    std::thread([&gripper, width]() {
        std::lock_guard<std::mutex> lk(gripper_mutex);
        try {
            gripper.move(width, GRIPPER_SPEED);
        } catch (const franka::Exception& e) {
            std::cerr << "\n[Gripper] " << e.what() << "\n";
        }
    }).detach();
}

// ══════════════════════════════════════════════════════════════════════════════
int main() {
    try {
        franka::Robot   robot("172.16.0.2");
        franka::Gripper gripper("172.16.0.2");

        robot.setCollisionBehavior(
            {{100,100,100,100,100,100,100}}, {{100,100,100,100,100,100,100}},
            {{100,100,100,100,100,100}},     {{100,100,100,100,100,100}}
        );

        // Home gripper once so it knows its max width
        std::cout << "\n=== Franka Waypoint Recorder ===\n"
                  << "Homing gripper..." << std::flush;
        gripper.homing();
        std::cout << " done.\n";

        franka::GripperState gs = gripper.readOnce();
        std::cout << "Gripper max width: " << gs.max_width * 1000.0 << " mm\n";

        // ── Step 1: wait for Enter ─────────────────────────────────────────────
        std::cout << "Press [Enter] to enter hand-guide mode..." << std::flush;
        std::cin.get();

        // ── Step 2: hand-guide + record ────────────────────────────────────────
        std::vector<Waypoint> waypoints;
        JointAngles           current_q{};
        std::atomic<double>   current_gripper_width{gs.width};  // live gripper width
        std::mutex            q_mutex;
        std::atomic<bool>     stop_guiding{false};

        setRawMode(true);
        std::cout << "\n[GUIDE MODE]\n"
                  << "  [↑]        Open gripper\n"
                  << "  [↓]        Close gripper\n"
                  << "  [s]        Save current pose + gripper state\n"
                  << "  [p]        Finish and go to playback\n\n";

        // ── Keyboard thread ────────────────────────────────────────────────────
        // Arrow keys arrive as 3-byte escape sequences: ESC [ A/B
        std::thread kb([&]() {
            while (!stop_guiding) {
                char c = static_cast<char>(getchar());

                // ── Arrow key detection ──────────────────────────────────────
                if (c == '\033') {
                    char seq1 = static_cast<char>(getchar());
                    char seq2 = static_cast<char>(getchar());

                    if (seq1 == '[') {
                        if (seq2 == 'A') {
                            // ↑ Up arrow → open gripper
                            std::cout << "\n  ↑ Opening gripper...\n" << std::flush;
                            current_gripper_width.store(GRIPPER_OPEN_WIDTH);
                            sendGripperMove(gripper, GRIPPER_OPEN_WIDTH);

                        } else if (seq2 == 'B') {
                            // ↓ Down arrow → close gripper
                            std::cout << "\n  ↓ Closing gripper...\n" << std::flush;
                            current_gripper_width.store(GRIPPER_CLOSE_WIDTH);
                            sendGripperMove(gripper, GRIPPER_CLOSE_WIDTH);
                        }
                    }
                    continue;
                }

                // ── Save waypoint ────────────────────────────────────────────
                if (c == 's' || c == 'S') {
                    Waypoint wp;
                    { std::lock_guard<std::mutex> lk(q_mutex); wp.q = current_q; }
                    wp.gripper_width = current_gripper_width.load();
                    waypoints.push_back(wp);
                    std::cout << "\n  ✔ Point " << waypoints.size() << " saved:";
                    printWaypoint(wp);
                    std::cout << "\n" << std::flush;

                // ── Stop recording ───────────────────────────────────────────
                } else if (c == 'p' || c == 'P') {
                    stop_guiding = true;
                }
            }
        });

        // ── Zero-torque gravity-comp loop ──────────────────────────────────────
        size_t tick = 0;
        robot.control([&](const franka::RobotState& state,
                           franka::Duration) -> franka::Torques {

            { std::lock_guard<std::mutex> lk(q_mutex); current_q = state.q; }

            if (++tick % 200 == 0) {
                std::cout << "\r  q (deg):";
                for (size_t i = 0; i < 7; ++i)
                    std::cout << std::fixed << std::setprecision(1)
                              << "  " << state.q[i] * 180.0 / M_PI;
                std::cout << "  grip=" << std::setprecision(1)
                          << current_gripper_width.load() * 1000.0 << "mm"
                          << "  [saved: " << waypoints.size() << "]   " << std::flush;
            }

            if (stop_guiding)
                return franka::MotionFinished(
                    franka::Torques(std::array<double,7>{0,0,0,0,0,0,0}));

            return franka::Torques(std::array<double,7>{0,0,0,0,0,0,0});
        });

        kb.join();
        setRawMode(false);
        tcflush(STDIN_FILENO, TCIFLUSH);

        // ── Step 3: show saved waypoints, confirm ─────────────────────────────
        if (waypoints.empty()) {
            std::cout << "\n\nNo waypoints saved – exiting.\n";
            return 0;
        }

        std::cout << "\n\n" << waypoints.size() << " waypoint(s) saved:\n";
        for (size_t i = 0; i < waypoints.size(); ++i) {
            std::cout << "  [" << (i+1) << "]";
            printWaypoint(waypoints[i]);
            std::cout << "\n";
        }

        std::cout << "\nPress [Enter] to execute in order, or Ctrl+C to abort...";
        std::cin.get();

        // ── Step 4: replay ────────────────────────────────────────────────────
        std::cout << "\nExecuting " << waypoints.size() << " waypoint(s)...\n";

        for (size_t i = 0; i < waypoints.size(); ++i) {
            const Waypoint& wp = waypoints[i];
            std::cout << "  → [" << (i+1) << "/" << waypoints.size() << "]"
                      << " Moving joints..." << std::flush;

            // 1. Move joints
            MotionGenerator motion(0.2, wp.q);
            robot.control(motion);
            std::cout << " reached." << std::flush;

            // 2. Set gripper (blocking — intentional, wait before next point)
            std::cout << "  Setting gripper to "
                      << std::fixed << std::setprecision(1)
                      << wp.gripper_width * 1000.0 << " mm..." << std::flush;
            {
                std::lock_guard<std::mutex> lk(gripper_mutex);
                gripper.move(wp.gripper_width, GRIPPER_SPEED);
            }
            std::cout << " done.\n";
        }

        std::cout << "\nAll waypoints complete.\n";

    } catch (const franka::Exception& e) {
        setRawMode(false);
        std::cerr << "\n[Franka Exception] " << e.what() << std::endl;
        return -1;
    }
    return 0;
}
*/

#include <franka/robot.h>
#include <franka/exception.h>
#include <franka/gripper.h>
#include <iostream>
#include <iomanip>
#include <vector>
#include <array>
#include <thread>
#include <atomic>
#include <mutex>
#include <termios.h>
#include <unistd.h>

#include "examples_common.h"

// ── Types ──────────────────────────────────────────────────────────────────────
using JointAngles = std::array<double, 7>;

struct Waypoint {
    JointAngles q;
    double gripper_width;   // actual width read from gripper at save time (metres)
    bool   is_grasping;     // true = closed on object, false = open
};

// ── Gripper constants ──────────────────────────────────────────────────────────
constexpr double GRIPPER_OPEN_WIDTH   = 0.08;
constexpr double GRIPPER_SPEED        = 0.1;
constexpr double GRIPPER_GRASP_FORCE  = 20.0;
constexpr double GRIPPER_OUTER_TOL    = 0.08;
constexpr double GRIPPER_INNER_TOL    = 0.005;
constexpr double GRIPPER_GRASP_THRESH = 0.07;

// ── Raw terminal mode ──────────────────────────────────────────────────────────
static termios g_original_term;

void setRawMode(bool enable) {
    if (enable) {
        tcgetattr(STDIN_FILENO, &g_original_term);
        termios raw = g_original_term;
        raw.c_lflag &= ~(ICANON | ECHO);
        raw.c_cc[VMIN] = 1; raw.c_cc[VTIME] = 0;
        tcsetattr(STDIN_FILENO, TCSANOW, &raw);
    } else {
        tcsetattr(STDIN_FILENO, TCSANOW, &g_original_term);
    }
}

// ── Helpers ────────────────────────────────────────────────────────────────────
void printJoints(const JointAngles& q) {
    std::cout << std::fixed << std::setprecision(1);
    for (size_t i = 0; i < q.size(); ++i)
        std::cout << "  q" << (i+1) << "=" << q[i] * 180.0 / M_PI << "°";
}

void printWaypoint(const Waypoint& wp) {
    printJoints(wp.q);
    std::cout << std::fixed << std::setprecision(1)
              << "  gripper=" << wp.gripper_width * 1000.0 << "mm"
              << " (" << (wp.is_grasping ? "GRASPING" : "OPEN") << ")";
}

// ── Gripper mutex ──────────────────────────────────────────────────────────────
std::mutex gripper_mutex;

// ── Non-blocking gripper open (during recording) ───────────────────────────────
void sendGripperOpen(franka::Gripper& gripper) {
    std::thread([&gripper]() {
        std::lock_guard<std::mutex> lk(gripper_mutex);
        try {
            gripper.stop();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            gripper.move(GRIPPER_OPEN_WIDTH, GRIPPER_SPEED);
        } catch (const franka::Exception& e) {
            std::cerr << "\n[Gripper Open] " << e.what() << "\n";
        }
    }).detach();
}

// ── Non-blocking gripper grasp (during recording) ─────────────────────────────
void sendGripperGrasp(franka::Gripper& gripper) {
    std::thread([&gripper]() {
        std::lock_guard<std::mutex> lk(gripper_mutex);
        try {
            gripper.stop();
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
            bool ok = gripper.grasp(0.0, GRIPPER_SPEED, GRIPPER_GRASP_FORCE,
                                    GRIPPER_INNER_TOL, GRIPPER_OUTER_TOL);
            if (!ok)
                std::cerr << "\n[Gripper Grasp] grasp() returned false (no object?)\n";
        } catch (const franka::Exception& e) {
            std::cerr << "\n[Gripper Grasp] " << e.what() << "\n";
        }
    }).detach();
}

// ── Blocking gripper open (during playback) ────────────────────────────────────
void playbackGripperOpen(franka::Gripper& gripper) {
    std::lock_guard<std::mutex> lk(gripper_mutex);
    gripper.stop();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    gripper.move(GRIPPER_OPEN_WIDTH, GRIPPER_SPEED);
}

// ── Blocking gripper grasp (during playback) ───────────────────────────────────
void playbackGripperGrasp(franka::Gripper& gripper) {
    std::lock_guard<std::mutex> lk(gripper_mutex);
    gripper.stop();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    gripper.grasp(0.0, GRIPPER_SPEED, GRIPPER_GRASP_FORCE,
                  GRIPPER_INNER_TOL, GRIPPER_OUTER_TOL);
}

// ══════════════════════════════════════════════════════════════════════════════
int main() {
    try {
        franka::Robot   robot("172.16.0.2");
        franka::Gripper gripper("172.16.0.2");

        robot.setCollisionBehavior(
            {{100,100,100,100,100,100,100}}, {{100,100,100,100,100,100,100}},
            {{100,100,100,100,100,100}},     {{100,100,100,100,100,100}}
        );

        // ── Home gripper ───────────────────────────────────────────────────────
        std::cout << "\n=== Franka Waypoint Recorder ===\n"
                  << "Homing gripper..." << std::flush;
        gripper.homing();
        franka::GripperState gs = gripper.readOnce();
        std::cout << " done. Max width: "
                  << std::fixed << std::setprecision(1)
                  << gs.max_width * 1000.0 << " mm\n";

        // ── Step 1: wait for Enter ─────────────────────────────────────────────
        std::cout << "Press [Enter] to enter hand-guide mode..." << std::flush;
        std::cin.get();

        // ── Step 2: hand-guide + record ────────────────────────────────────────
        std::vector<Waypoint> waypoints;
        JointAngles           current_q{};
        std::mutex            q_mutex;
        std::atomic<bool>     stop_guiding{false};
        std::atomic<bool>     gripper_is_open{true};

        setRawMode(true);
        std::cout << "\n[GUIDE MODE]\n"
                  << "  [↑]   Open gripper fully\n"
                  << "  [↓]   Close gripper — grasp whatever is there\n"
                  << "  [s]   Save current pose + gripper state\n"
                  << "  [p]   Finish recording and go to playback\n\n";

        // ── Keyboard thread ────────────────────────────────────────────────────
        std::thread kb([&]() {
            while (!stop_guiding) {
                char c = static_cast<char>(getchar());

                // ── Arrow keys: ESC [ A/B ────────────────────────────────────
                if (c == '\033') {
                    char seq1 = static_cast<char>(getchar());
                    char seq2 = static_cast<char>(getchar());
                    if (seq1 == '[') {
                        if (seq2 == 'A') {
                            // ↑ Up — open fully
                            std::cout << "\n  ↑ Opening gripper...\n" << std::flush;
                            gripper_is_open.store(true);
                            sendGripperOpen(gripper);
                        } else if (seq2 == 'B') {
                            // ↓ Down — grasp unknown object
                            std::cout << "\n  ↓ Grasping object...\n" << std::flush;
                            gripper_is_open.store(false);
                            sendGripperGrasp(gripper);
                        }
                    }
                    continue;
                }

                // ── Save waypoint ────────────────────────────────────────────
                if (c == 's' || c == 'S') {
                    Waypoint wp;
                    { std::lock_guard<std::mutex> lk(q_mutex); wp.q = current_q; }

                    // Read actual gripper width — where it physically stopped
                    franka::GripperState cur = gripper.readOnce();
                    wp.gripper_width = cur.width;
                    wp.is_grasping   = (cur.width < GRIPPER_GRASP_THRESH);

                    waypoints.push_back(wp);
                    std::cout << "\n  ✔ Point " << waypoints.size() << " saved:";
                    printWaypoint(wp);
                    std::cout << "\n" << std::flush;

                // ── Stop recording ───────────────────────────────────────────
                } else if (c == 'p' || c == 'P') {
                    stop_guiding = true;
                }
            }
        });

        // ── Zero-torque gravity-comp loop ──────────────────────────────────────
        size_t tick = 0;
        try {
            robot.control([&](const franka::RobotState& state,
                               franka::Duration) -> franka::Torques {

                { std::lock_guard<std::mutex> lk(q_mutex); current_q = state.q; }

                if (++tick % 200 == 0) {
                    std::cout << "\r  q:";
                    for (size_t i = 0; i < 7; ++i)
                        std::cout << std::fixed << std::setprecision(1)
                                  << "  " << state.q[i] * 180.0 / M_PI << "°";
                    std::cout << "  grip=" << (gripper_is_open ? "OPEN" : "CLOSED")
                              << "  [saved: " << waypoints.size() << "]   " << std::flush;
                }

                if (stop_guiding)
                    return franka::MotionFinished(
                        franka::Torques(std::array<double,7>{0,0,0,0,0,0,0}));

                return franka::Torques(std::array<double,7>{0,0,0,0,0,0,0});
            });

        } catch (...) {
            // robot.control() threw — must stop and join kb before it gets
            // destroyed, otherwise std::terminate() is called (the crash you saw)
            stop_guiding = true;
            kb.join();
            setRawMode(false);
            throw;   // rethrow so the outer catch prints the actual error
        }

        // Normal exit path — user pressed 'p'
        kb.join();
        setRawMode(false);
        tcflush(STDIN_FILENO, TCIFLUSH);

        // ── Step 3: show saved waypoints ──────────────────────────────────────
        if (waypoints.empty()) {
            std::cout << "\n\nNo waypoints saved – exiting.\n";
            return 0;
        }

        std::cout << "\n\n" << waypoints.size() << " waypoint(s) saved:\n";
        for (size_t i = 0; i < waypoints.size(); ++i) {
            std::cout << "  [" << (i+1) << "]";
            printWaypoint(waypoints[i]);
            std::cout << "\n";
        }

        // ── Step 4: playback loop ─────────────────────────────────────────────
        size_t cycle = 0;

        while (true) {
            std::cout << "\n--------------------------------------------------\n";
            if (cycle == 0) {
                std::cout << "Press [Enter] to start playback, or [q] + Enter to quit: ";
            } else {
                std::cout << "Cycle " << cycle << " complete.\n"
                          << "Press [Enter] to play again, or [q] + Enter to quit: ";
            }
            std::cout.flush();

            std::string input;
            std::getline(std::cin, input);

            if (!input.empty() && (input[0] == 'q' || input[0] == 'Q')) {
                std::cout << "Exiting.\n";
                break;
            }

            ++cycle;
            std::cout << "\n[Cycle " << cycle << "] Executing "
                      << waypoints.size() << " waypoint(s)...\n";

            for (size_t i = 0; i < waypoints.size(); ++i) {
                const Waypoint& wp = waypoints[i];
                std::cout << "  → [" << (i+1) << "/" << waypoints.size() << "]"
                          << " Moving joints..." << std::flush;

                // 1. Move joints
                MotionGenerator motion(0.2, wp.q);
                robot.control(motion);
                std::cout << " reached." << std::flush;

                // 2. Gripper — blocking, waits before moving to next point
                if (wp.is_grasping) {
                    std::cout << "  Grasping..." << std::flush;
                    playbackGripperGrasp(gripper);
                } else {
                    std::cout << "  Opening gripper..." << std::flush;
                    playbackGripperOpen(gripper);
                }
                std::cout << " done.\n";
            }
        }

        std::cout << "All done. " << cycle << " cycle(s) completed.\n";

    } catch (const franka::Exception& e) {
        setRawMode(false);
        std::cerr << "\n[Franka Exception] " << e.what() << std::endl;
        return -1;
    }
    return 0;
}
