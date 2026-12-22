// Portable rover control step. Shared verbatim by firmware/ and sim/.
// Rules: no Arduino headers, no heap, no I/O, no globals, float math only.
//
// Frame (REP-103): x forward, y to the LEFT, yaw counter-clockwise positive.
// The reference line is y = 0, the robot starts at (0, 0) facing +x.
// Sensor order everywhere is LEFT, FRONT, RIGHT. Physically the left sonar
// points 30 deg to the left (+30 deg CCW) and the right one 30 deg right.
#pragma once
#include <cstdint>

namespace rover {

enum Sonar : int { SONAR_LEFT = 0, SONAR_FRONT = 1, SONAR_RIGHT = 2, SONAR_COUNT = 3 };
enum Motor : int { FL = 0, RL = 1, FR = 2, RR = 3, MOTOR_COUNT = 4 };

enum class Mode : int32_t {
    CALIBRATE = 0,   // stationary at start, estimating gyro bias
    CRUISE = 1,      // heading hold + return to the reference line
    AVOID_LEFT = 2,  // obstacle ahead, steering left around it
    AVOID_RIGHT = 3, // obstacle ahead, steering right around it
    BACKUP = 4,      // boxed in, reversing then turning
};

struct RoverInputs {
    float dt;                      // s, time since previous call (nominal 0.02)
    float range_m[SONAR_COUNT];    // m, latest ultrasonic range (left, front, right)
    bool range_fresh[SONAR_COUNT]; // true only for the sensor that produced a new echo this tick
    float lidar_m;                 // m, larger of the TF-Luna frames since the previous tick; 0 = none reliable
    bool lidar_fresh;              // a checksum-valid lidar frame arrived since the previous tick
    float gyro_z;                  // rad/s, yaw rate, CCW positive
    float vbat;                    // V, battery voltage at the motor rail
};

struct RoverDebug {
    Mode mode;
    float heading;   // rad, integrated gyro (bias removed)
    float lateral;   // m, dead-reckoned offset from the reference line (+ = left)
    float fwd;       // forward command before mixing, in "nominal duty" units
    float turn;      // turn command before mixing, + = CCW
};

struct MotorCommands {
    float duty[MOTOR_COUNT]; // [-1, 1], FL, RL, FR, RR. FL == RL and FR == RR
    RoverDebug dbg;
};

// All tunables. Values are defaults for a 4x TT-motor skid-steer on 2S Li-ion.
struct RoverParams {
    // Power
    float v_nominal = 7.4f;    // V, battery voltage the gains were tuned at
    float vbat_min = 5.5f;     // V, floor used for compensation (protects against bad ADC reads)
    float max_duty = 0.70f;    // -, hard cap: 0.70 x 8.4 V = 5.9 V, inside the TT motor 3-6 V rating
    // Start-up gyro calibration
    float calib_time = 0.5f;   // s, robot held still, gyro averaged into a bias
    // Speeds (in nominal-duty units, i.e. duty at v_nominal)
    float v_per_duty = 0.85f;  // m/s per unit nominal duty, used only for dead reckoning
    float fwd_cruise = 0.55f;  // -, cruise forward command (~0.47 m/s)
    float fwd_min_frac = 0.35f;// -, slowest cruise fraction when the front range is short
    float d_slow = 0.80f;      // m, front range where slowing starts
    float d_stop = 0.30f;      // m, front range where the slowest cruise fraction is reached
    // Heading hold / line return (CRUISE)
    float k_lat = 2.0f;        // rad/m, heading reference per metre of lateral offset
    float psi_max = 0.70f;     // rad, max heading reference while returning to the line
    float kp_head = 0.45f;     // duty/rad, heading P gain
    float kd_head = 0.04f;     // duty/(rad/s), damping on measured yaw rate
    float turn_max = 0.40f;    // -, clamp on the turn command
    float d_side = 0.30f;      // m, side range below which CRUISE pushes away from that side
    float k_side = 2.0f;       // rad/m, heading push per metre of side intrusion
    // Avoidance state machine
    float d_avoid_enter = 0.35f; // m, front range that starts AVOID
    float d_avoid_exit = 0.65f;  // m, obstacle-side sonar range needed to end AVOID
    float d_side_enter = 0.18f;  // m, side range that starts AVOID away from that side
    float d_front_clear = 0.60f; // m, AVOID turns in place until the front reads at least this
    float scan_lead = 0.60f;     // rad, heading lead while turning in place (sets the pivot rate)
    float avoid_margin = 0.15f;  // rad, extra turn added once the front reads clear (body width)
    float avoid_heading_max = 1.10f; // rad, never aim further than this from the line direction
    float fwd_avoid = 0.30f;     // -, forward command while avoiding
    float pivot_err = 0.50f;     // rad, heading error above which AVOID turns in place
    float d_clear = 0.20f;       // m, distance to keep going after the obstacle side reads clear
                                 //    (covers the 45-90 deg blind sector beside the body)
    float d_commit = 0.50f;      // m, after AVOID, drive parallel to the line this far before returning
    float avoid_min_time = 0.40f;// s, minimum dwell in AVOID
    float avoid_max_time = 2.5f; // s, AVOID longer than this without clearing -> BACKUP
    float cruise_min_time = 0.20f;// s, minimum dwell in CRUISE before a side sonar may start AVOID
    float d_backup = 0.15f;      // m, front range that forces BACKUP immediately
    float fwd_backup = -0.35f;   // -, reverse command in BACKUP
    float backup_time = 0.6f;    // s, minimum BACKUP duration
    float d_backup_clear = 1.0f; // m, BACKUP reverses until the front reads this (room to steer round)
    float backup_max_time = 2.0f;// s, BACKUP ends after this even if the front is still close
    // Evaluation only (not used by controlStep): reaction-time trigger distance
    float d_trigger = 0.40f;     // m, unused since reaction time starts at d_slow; kept so params_fnv and old logs stay valid
};

// Explicit controller state. Zero-initialise ({}), then pass to every call.
struct RoverState {
    float t;                       // s, time since start
    float bias_sum;                // rad/s * samples, gyro sum during calibration
    int32_t bias_n;                // samples in bias_sum
    float gyro_bias;               // rad/s
    float heading;                 // rad
    float lateral;                 // m
    float range_prev[SONAR_COUNT]; // m, previous reading per sensor (for the 2-sample min filter)
    float range_last[SONAR_COUNT]; // m, latest reading per sensor
    float range_filt[SONAR_COUNT]; // m, min of the last two readings (drops single max-range dropouts)
    bool range_seen[SONAR_COUNT];  // a reading has arrived for this sensor
    Mode mode;
    float mode_time;               // s, time in the current mode
    bool avoid_locked;             // AVOID found a clear heading and is driving on it
    float approach_heading;        // rad, heading when the last AVOID started
    float avoid_target;            // rad, heading held in AVOID once locked
    float avoid_dist;              // m, distance driven in AVOID since the obstacle side read clear
    float commit_left;             // m, remaining parallel drive after an AVOID
    int32_t last_avoid_dir;        // +1 left, -1 right, 0 none yet (tie-break and BACKUP turn)
};

MotorCommands controlStep(const RoverInputs& in, RoverState& st, const RoverParams& p);

// Mixing helper, exposed for unit tests. fwd/turn in nominal-duty units.
// Applies battery compensation (v_nominal / vbat) and the max_duty cap while
// keeping the full turn term: forward speed is reduced first.
void mixWheels(float fwd, float turn, float vbat, const RoverParams& p, float duty[MOTOR_COUNT]);

// FNV-1a over the bytes of RoverParams (all floats, no padding). Written into
// every record/log header by the sim and the firmware, so a replay with
// different tunables is refused instead of reported as a mismatch.
uint32_t paramsHash(const RoverParams& p);

} // namespace rover
