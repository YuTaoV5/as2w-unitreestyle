#pragma once

// GLIDE -- as2w-biped-glide-26000 (delivery 2026-11-26, package
// AS2W-glide-26000-deployment-v3.2).
//
// Contract source: config/contract.json + runtime/DEPLOYMENT_CONTRACT.md +
// runtime/observation_index.csv + runtime/FLAGS.md + manifest.json. Every
// value in this header is an ACTUAL delivered value; changing any of them is a
// NEW policy revision and needs the full offline chain again
// (parity -> sim2sim -> x86/ARM64 builds + audit).
//
// This is the FIRST policy in this tree with a real command channel and a
// stateful outer wrapper:
//   * ONNX: checkpoint/glide_26000.onnx, opset 17, single file.
//       inputs  observation[1,50] float32, history[1,10,50] float32,
//               command[1,3] float32
//       outputs issued[1,16] float32, raw[1,16] float32
//     The history-velocity estimator lives INSIDE the graph, so the deployment
//     only has to keep the 10x50 observation history.
//   * 50 Hz (20 ms). 16 axes in the delivered BY-LEG order
//     FR,FL,RR,RL x (hip,thigh,calf) then FR,FL,RR,RL foot = the same order
//     every other policy in this tree uses (Pol2Cfg maps to deploy.yaml's
//     BY-TYPE order).
//   * obs50 = [task-frame gyro*0.25 (3) | task-frame projected gravity (3) |
//     q12 - pose_reference (12) | dq16*0.05 (16) | previous issued, ten axes
//     masked to 0 and the four wheels clipped to +-20 (16)]. Nothing is
//     clipped at the end (the delivered reference chain has no clip).
//   * history 10x50, oldest first, initialised to TEN COPIES OF THE FIRST
//     OBSERVATION; the last slot always equals the current observation.
//   * command[3] = [vx (m/s, task forward), 0, wz (rad/s, +yaw left)] after the
//     heading/parking wrapper. The delivery's training range is [-1,1].
//   * targets: legs = pd_target_reference + 0.25*issued[:12]; wheels =
//     clip(issued[12:]*1.0, +-98.47) joint-side rad/s. Ten axes are MASKED
//     (0-5 front legs, 6/9 rear hip roll, 12/13 front wheels): their leg
//     target stays at pd_target_reference (a fixed PD hold) and the front
//     wheel target is exactly 0. Only 7,8,10,11 (rear thigh/calf) and 14,15
//     (rear wheels) are policy-driven.
//   * PD: legs kp 25 / kd 0.8, wheels kp 0 / kd 0.5. Effort limits 60/60/90
//     legs and 15 wheels, URDF speed guards 25/25/16.67 and 98.47 rad/s are
//     enforced by the simulator/low-level, not by this wrapper.
//   * entry: an already standing two-leg (rear-wheel support) pose at near
//     zero speed with the front wheels off the ground.
//     config/contract.json's pose_reference_rad / pd_target_reference_rad are
//     that pose (thigh 2.63 / calf -2.07), i.e. the C1-9000 EXIT posture.
//   * the delivery has NO exit manoeuvre, NO fall detector and NO timeout: the
//     outer FSM owns takeover success, the cap and the dismount.
//
// Outer wrapper (runtime/control.py Commands + Parking, ported 1:1):
//   * the first 2 s after arm() pass the intent through untouched (the
//     delivery's own takeover wait);
//   * afterwards a straight-line request is yaw-corrected onto the wrapped
//     entry heading with P=1 and the output clipped to +-1 rad/s; a nonzero wz
//     request passes straight through;
//   * releasing the stick after a turn runs the delivered turn brake (1.5 deg
//     budget, >= 3 rad/s^2, <= 2 deg reference travel), then the P heading
//     hold (+-0.20 rad/s) and, once the robot is quiet for 0.24 s, a latched
//     rear-axle anchor with a +-0.04 m/s position correction.
//   * DEPLOYMENT VARIANT (documented here and asserted by --offline-audit,
//     default OFF): the anchor position term needs world-frame rear-axle
//     travel (odometry). The real robot has no calibrated world-velocity
//     source (wheel dq sign/scale is still unverified in this project), so
//     `park_position_hold: 0` keeps the whole heading/brake behaviour and
//     forces the position correction to exactly 0. Turning it on requires a
//     validated odometry feed AND a separate field acceptance.

#include <array>
#include <cmath>
#include <filesystem>
#include <string>

#include "isaaclab/algorithms/algorithms.h"

namespace as2w_glide_deploy {

inline constexpr std::size_t MotorCount = 16;
inline constexpr std::size_t LegJointCount = 12;
inline constexpr std::size_t ObsDim = 50;
inline constexpr std::size_t HistoryLen = 10;
inline constexpr std::size_t ActionDim = 16;
inline constexpr std::size_t CommandDim = 3;

using Vector3 = std::array<float, 3>;
using Motors = std::array<float, MotorCount>;
using Features = std::array<float, ObsDim>;
using History = std::array<Features, HistoryLen>;

// deploy.yaml (BY-TYPE) order -- the order the shared publisher uses for
// hardcoded poses and the FixSquat fold.
inline constexpr std::array<const char*, MotorCount> JointOrder{
    "FL_hip", "FR_hip", "RL_hip", "RR_hip",
    "FL_thigh", "FR_thigh", "RL_thigh", "RR_thigh",
    "FL_calf", "FR_calf", "RL_calf", "RR_calf",
    "FL_foot", "FR_foot", "RL_foot", "RR_foot"};

// Policy (delivery) order -> configuration order.
inline constexpr std::array<std::size_t, MotorCount> Pol2Cfg{
    1, 5, 9,     // FR hip thigh calf
    0, 4, 8,     // FL
    3, 7, 11,    // RR
    2, 6, 10,    // RL
    13, 12, 15, 14};  // FR FL RR RL foot

// ---- delivered constants (config/contract.json) -------------------------
inline constexpr float StepDt = .02f;
inline constexpr float GyroScale = .25f;
inline constexpr float DqScale = .05f;
inline constexpr float LegScale = .25f;          // leg_action_scale_rad
inline constexpr float WheelScale = 1.f;         // wheel_action_scale_rad_s
inline constexpr float WheelTargetClip = 98.47f; // speed_limits_rad_s[12:]
inline constexpr float WheelActionClip = 20.f;   // remask clip on issued[12:]
inline constexpr float LegKp = 25.f, LegKd = .8f, WheelKd = .5f;

// task_in_body_quaternion_wxyz: fixed task frame in the asset base_link.
inline constexpr std::array<float, 4> TaskInBody{
    .7013292730609392f, 4.9679412095188225e-05f,
    .7128374610602146f, 4.887737790755086e-05f};

// observation q reference (pose_reference_rad), policy order legs only.
inline constexpr std::array<float, LegJointCount> PoseReference{
    -.0009527459042146802f, 2.6302738189697266f, -2.0684573650360107f,
    .02433396875858307f, 2.6373565196990967f, -2.097215414047241f,
    .025268739089369774f, 2.4260746240615845f, -1.4783680438995361f,
    -.025268739089369774f, 2.4260746240615845f, -1.4783680438995361f};

// pd_target_reference_rad: the fixed PD target of the masked leg axes.
inline constexpr std::array<float, LegJointCount> PdReference{
    .0010959387589500017f, 2.6665951336772347f, -2.1735224114602927f,
    .022300254443661908f, 2.672890215452998f, -2.2036210964492224f,
    .016124537067638785f, 2.3125647920477577f, -.9092577934980984f,
    -.01616765607467977f, 2.313177796112949f, -.9117400129045651f};

// masked_ids / active_ids (policy order).
inline constexpr std::array<std::size_t, 10> MaskedIds{0, 1, 2, 3, 4, 5, 6, 9, 12, 13};
inline constexpr std::array<std::size_t, 6> ActiveIds{7, 8, 10, 11, 14, 15};

// Delivered timing of the outer wrapper.
inline constexpr float TakeoverWaitS = 2.f;
inline constexpr float YawBudgetRad = .02617993877991494f;       // 1.5 deg
inline constexpr float YawTravelLimitRad = .03490658503988659f;  // 2 deg
inline constexpr float MinBrakeDecelRadS2 = 3.f;
inline constexpr float BrakeMaxS = 1.5f;
inline constexpr float BrakeQuietRadS = .12f;
inline constexpr float BrakeQuietS = .12f;
inline constexpr float ParkQuietSpeedMps = .03f;
inline constexpr float ParkAnchorS = .24f;
inline constexpr float ParkFilterTauS = .20f;
inline constexpr float ParkVxGain = .50f;
inline constexpr float ParkVxLimit = .04f;
inline constexpr float ParkWzLimit = .20f;
inline constexpr float ZeroIntentEps = 1e-4f;

struct SensorState {
    Vector3 gyro{};                              // IMU gyro, BODY frame
    std::array<float, 4> body_to_world_wxyz{};
    Motors position{};                           // CONFIG order (16)
    Motors velocity{};                           // CONFIG order (16)
    // World-frame rear-axle XY travel for the parking anchor, and the world
    // horizontal root velocity for the parking quiet gate. Only consumed when
    // Config::park_position_hold is on AND pose_valid is true.
    std::array<float, 2> axle_xy{};
    std::array<float, 2> world_velocity_xy{};
    bool pose_valid = false;
};

struct MotorTarget { float q = 0, dq = 0, kp = 0, kd = 0; };
struct Targets {
    std::array<MotorTarget, MotorCount> motors{};
    Motors action{};       // issued action in policy order (diagnostics)
    Vector3 command{};     // wrapped command actually fed to the actor
    bool active = false;
};

struct Config {
    std::filesystem::path onnx;
    std::string model_version;
    std::array<std::string, MotorCount> joint_names;
    Motors defaults{}, stiffness{}, damping{};
    float dt = StepDt;
    float vx_limit = .5f, vy_limit = 0.f, wz_limit = .5f;
    bool park_position_hold = false;
};

Config load_config(const std::filesystem::path& yaml);

class Controller {
public:
    explicit Controller(Config config);

    // Clears the action history, re-initialises the 10x50 observation history
    // from the NEXT sensor frame, resets the 2 s takeover wait, the heading
    // wrap and the whole parking state.
    void arm();
    void stop();
    bool armed() const { return armed_; }

    Targets step(const SensorState& sensors, const Vector3& intent,
                 float age_seconds);

    // Diagnostics.
    const Features& last_observation() const { return last_obs_; }
    const History& last_history() const { return history_; }
    const Motors& last_raw_action() const { return last_raw_; }   // policy order
    const Motors& last_issued_action() const { return last_issued_; }
    const Vector3& last_wrapped_command() const { return last_cmd_; }
    float last_yaw() const { return yaw_; }
    float last_yaw_rate() const { return yaw_rate_; }
    float last_gravity_x() const { return last_gravity_x_; }
    float last_gravity_y() const { return last_gravity_y_; }
    bool braking() const { return parking_.braking; }
    bool anchored() const { return parking_.anchored; }
    int frames() const { return frames_; }

private:
    struct Parking {
        float yaw_reference = 0.f;
        float release_yaw = 0.f;
        float brake_command = 0.f;
        float ramp_deceleration = MinBrakeDecelRadS2;
        float previous_wz = 0.f;
        float brake_age = 0.f;
        float yaw_quiet_age = 0.f;
        float anchor_age = 0.f;
        float anchor_xy[2] = {0.f, 0.f};
        float anchor_yaw = 0.f;
        float park_age = 0.f;
        float filtered_error = 0.f;
        bool previous_turn = false;
        bool braking = false;
        bool anchored = false;
    };

    bool build_observation(const SensorState& s, Features& obs);
    void wrapped_command(int step_index, float yaw, float yaw_rate,
                         const std::array<float, 2>& axle, float planar_speed,
                         const Vector3& intent, Vector3& out);

    Config config_;
    isaaclab::OrtRunner runner_;
    Motors previous_{};        // policy order, masked + wheel-clipped issued
    Motors last_raw_{};
    Motors last_issued_{};
    Features last_obs_{};
    History history_{};
    Vector3 last_cmd_{};
    float heading_ = 0.f;
    float yaw_ = 0.f;
    float yaw_rate_ = 0.f;
    float last_gravity_x_ = 0.f;
    float last_gravity_y_ = 0.f;
    Parking parking_{};
    bool wrapper_last_turn_ = false;
    bool history_ready_ = false;
    bool armed_ = false;
    int frames_ = 0;
};
}  // namespace as2w_glide_deploy
