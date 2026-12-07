#include "Drone.hpp"
#include <algorithm>
#include <cmath>

namespace swarm {

DroneProfile Drone::get_default_profile(DroneType type) {
    DroneProfile p;
    switch (type) {
        case DroneType::HEAVY_QUAD:
            // Heavy 2.0kg heavy quadrotor (simulator/urdf/heavy_quad_2kg.urdf)
            p.mass_kg = 2.000f;
            p.arm_length = 0.210f;
            p.prop_radius = 0.090f;          // 18 cm diameter propellers
            p.visual_radius = 0.28f;
            p.collision_radius = 0.38f;
            p.max_speed = 3.5f;
            p.max_force = 28.0f;

            p.ixx = 0.01820f;
            p.iyy = 0.01950f;
            p.izz = 0.03340f;

            p.k_thrust = 3.42e-6f;           // C_T ~= 0.105 for 18cm prop => hover omega = 1197.6 rad/s (~11,436 RPM)
            p.k_torque = 1.43e-7f;
            p.hover_omega_rad_s = 1197.6f;
            p.max_omega_rad_s = 2100.0f;
            p.drag_cd = 0.60f;
            p.projected_area = 0.0864f;      // 0.32m x 0.27m
            p.inflow_susceptibility = 0.15f;

            p.downwash_radius_top = 0.285f;  // R_eq = 2*R_p + 0.5*L
            p.downwash_reach = 2.40f;        // [1.30, 2.18]m disturbance zone even at partial power
            p.downwash_expansion_tan = 0.20f;
            p.jet_contraction_factor = 1.28f;// Non-uniform tip inflow (1.15) * annular hub cutout (1.042) * 4-rotor merging (1.07)
            p.downwash_peak_velocity = 22.71f;// w_0 = 2 * v_0 = 22.71 m/s at hover
            p.wind_susceptibility = 0.05f;

            p.avoid_radius_xy = 0.70f;       // strong lateral perturbation at dx = 0.50m
            p.avoid_depth_down = 2.20f;      // vertical downwash zone up to 2.18m
            p.avoid_height_up = 0.25f;       // aspiration zone within 10-15cm above HEAVY_QUAD
            p.urdf_file = "simulator/urdf/heavy_quad_2kg.urdf";
            break;

        case DroneType::BOLT:
            // Crazyflie Bolt (simulator/urdf/crazyflie_bolt.urdf)
            p.mass_kg = 0.350f;              // 350g AUW (200g base frame)
            p.arm_length = 0.085f;
            p.prop_radius = 0.0375f;         // 7.5 cm diameter propellers
            p.visual_radius = 0.15f;
            p.collision_radius = 0.22f;
            p.max_speed = 4.8f;
            p.max_force = 4.5f;

            p.ixx = 3.850e-4f;
            p.iyy = 3.850e-4f;
            p.izz = 6.900e-4f;

            p.k_thrust = 4.15e-7f;           // Hover omega = 1438.2 rad/s (~13732 RPM)
            p.k_torque = 1.12e-8f;
            p.hover_omega_rad_s = 1438.2f;
            p.max_omega_rad_s = 2400.0f;
            p.drag_cd = 0.50f;
            p.projected_area = 0.0144f;      // 0.12m x 0.12m
            p.inflow_susceptibility = 0.65f;

            p.downwash_radius_top = 0.118f;  // R_eq = 2*R_p + 0.5*L
            p.downwash_reach = 1.35f;        // >= 1.20m vertical downwash zone
            p.downwash_expansion_tan = 0.17f;
            p.jet_contraction_factor = 1.00f;
            p.downwash_peak_velocity = 17.81f;
            p.wind_susceptibility = 0.35f;

            p.avoid_radius_xy = 0.40f;
            p.avoid_depth_down = 1.30f;      // >= 1.20m below Bolt
            p.avoid_height_up = 0.20f;
            p.urdf_file = "simulator/urdf/crazyflie_bolt.urdf";
            break;

        case DroneType::CRAZYFLIE:
            // Bitcraze Crazyflie 2.1 (simulator/urdf/crazyflie_2_1.urdf)
            p.mass_kg = 0.027f;              // 27g
            p.arm_length = 0.046f;
            p.prop_radius = 0.0225f;         // 4.5 cm diameter propellers
            p.visual_radius = 0.06f;
            p.collision_radius = 0.12f;
            p.max_speed = 5.5f;
            p.max_force = 0.85f;

            p.ixx = 1.657e-5f;
            p.iyy = 1.665e-5f;
            p.izz = 2.926e-5f;

            p.k_thrust = 2.88e-8f;           // Hover omega = 1515.8 rad/s (~14475 RPM)
            p.k_torque = 7.24e-10f;
            p.hover_omega_rad_s = 1515.8f;
            p.max_omega_rad_s = 2600.0f;
            p.drag_cd = 0.45f;
            p.projected_area = 0.0044f;      // 0.066m x 0.066m
            p.inflow_susceptibility = 1.45f;

            p.downwash_radius_top = 0.068f;  // R_eq = 2*R_p + 0.5*L
            p.downwash_reach = 0.45f;        // ~30cm vertical downwash influence, crash at <= 11cm
            p.downwash_expansion_tan = 0.15f;
            p.downwash_peak_velocity = 8.24f;
            p.wind_susceptibility = 1.0f;

            p.avoid_radius_xy = 0.28f;
            p.avoid_depth_down = 0.38f;      // ~30cm downwash zone
            p.avoid_height_up = 0.16f;       // 11cm vertical crossing limit
            p.urdf_file = "simulator/urdf/crazyflie_2_1.urdf";
            break;
    }
    return p;
}

Drone::Drone(int id, DroneType type, const Vec3& pos, const Vec3& vel)
    : id_(id), type_(type), profile_(get_default_profile(type)),
      position_(pos), velocity_(vel),
      propeller_omega_rad_s_(profile_.hover_omega_rad_s),
      reference_position_(pos) {}

Vec3 Drone::body_up_axis() const {
    // Convert Euler roll (around Z/X) and pitch into the tilted rotor thrust normal vector (+Y up in sim)
    Vec3 eul_rad = orientation_.to_euler_deg() * 0.0174532925f;
    float roll = eul_rad.x;
    float pitch = eul_rad.y;
    Vec3 up{
        std::sin(pitch) * std::cos(roll),
        std::cos(pitch) * std::cos(roll),
        -std::sin(roll)
    };
    return up.normalized();
}

std::array<Vec3, 4> Drone::visual_rotor_positions() const {
    std::array<Vec3, 4> rotors{};
    Vec3 eul_rad = orientation_.to_euler_deg() * 0.0174532925f;
    float roll = std::clamp(eul_rad.x, -0.75f, 0.75f);
    float pitch = std::clamp(eul_rad.y, -0.75f, 0.75f);
    float arm_len = profile_.visual_radius * 1.5f;

    for (int i = 0; i < 4; ++i) {
        float angle = i * (3.14159265f * 0.5f) + 0.785398f; // 45, 135, 225, 315 deg X-frame
        float dx = std::cos(angle) * arm_len;
        float dz = std::sin(angle) * arm_len;
        float dy = -dx * std::sin(pitch) + dz * std::sin(roll);
        rotors[i] = Vec3{
            position_.x + dx * std::cos(pitch),
            position_.y + 0.015f + dy,
            position_.z + dz * std::cos(roll)
        };
    }
    return rotors;
}

std::array<Vec3, 4> Drone::physical_rotor_positions() const {
    std::array<Vec3, 4> rotors{};
    Vec3 eul_rad = orientation_.to_euler_deg() * 0.0174532925f;
    float roll = std::clamp(eul_rad.x, -0.75f, 0.75f);
    float pitch = std::clamp(eul_rad.y, -0.75f, 0.75f);
    float arm_len = profile_.arm_length;

    for (int i = 0; i < 4; ++i) {
        float angle = i * (3.14159265f * 0.5f) + 0.785398f;
        float dx = std::cos(angle) * arm_len;
        float dz = std::sin(angle) * arm_len;
        float dy = -dx * std::sin(pitch) + dz * std::sin(roll);
        rotors[i] = Vec3{
            position_.x + dx * std::cos(pitch),
            position_.y + dy,
            position_.z + dz * std::cos(roll)
        };
    }
    return rotors;
}

float Drone::induced_velocity_v0() const {
    // Actuator Disk Momentum Theory with Non-Uniform Annular Inflow Factor kappa_w:
    // v_0 = kappa_w * omega_p * sqrt(k_T / (2 * pi * rho * R_p^2))
    constexpr float kRhoAir = 1.225f;
    constexpr float kPi = 3.14159265f;
    float denom = 2.0f * kPi * kRhoAir * profile_.prop_radius * profile_.prop_radius;
    if (denom <= 1e-9f) return 0.0f;
    return profile_.jet_contraction_factor * propeller_omega_rad_s_ * std::sqrt(profile_.k_thrust / denom);
}

float Drone::slipstream_velocity_w0() const {
    return 2.0f * induced_velocity_v0();
}

void Drone::apply_force(const Vec3& force) {
    acceleration_ += force / profile_.mass_kg;
}

void Drone::apply_torque(const Vec3& torque) {
    accumulated_torque_ += torque;
}

void Drone::update_physics(float dt, const Arena& arena) {
    constexpr float G_ACCEL = 9.81f;

    // Check catastrophic attitude flip (|roll| or |pitch| > 68 deg => rotor stall / crash)
    Vec3 eul_check = orientation_.to_euler_deg();
    if (!crashed_ && (std::abs(eul_check.x) > 68.0f || std::abs(eul_check.y) > 68.0f)) {
        trigger_crash();
    }

    if (crashed_) {
        propeller_omega_rad_s_ = 0.0f;
        acceleration_ = Vec3{0.0f, -G_ACCEL, 0.0f};
        velocity_ += acceleration_ * dt;

        // Tumble freely in air; stop and settle flat on floor impact
        if (position_.y > arena.min_y() + 0.005f) {
            Quat omega_q{0.0f, angular_velocity_.x, angular_velocity_.y, angular_velocity_.z};
            Quat q_dot = orientation_ * omega_q;
            orientation_.w += 0.5f * q_dot.w * dt;
            orientation_.x += 0.5f * q_dot.x * dt;
            orientation_.y += 0.5f * q_dot.y * dt;
            orientation_.z += 0.5f * q_dot.z * dt;
            orientation_ = orientation_.normalized();
        } else {
            velocity_.x *= std::max(0.0f, 1.0f - 8.0f * dt);
            velocity_.z *= std::max(0.0f, 1.0f - 8.0f * dt);
            velocity_.y = 0.0f;
            angular_velocity_ = Vec3{0.0f, 0.0f, 0.0f};
        }

        position_ += velocity_ * dt;
        arena.clamp_position(position_, velocity_);
        if (position_.y <= arena.min_y() + 0.002f) {
            position_.y = arena.min_y();
            velocity_.y = 0.0f;
        }
        last_acceleration_ = acceleration_;
        acceleration_ = Vec3{0.0f, 0.0f, 0.0f};
        accumulated_torque_ = Vec3{0.0f, 0.0f, 0.0f};
        trail_.push_back(position_);
        if (trail_.size() > MAX_TRAIL_LENGTH) {
            trail_.pop_front();
        }
        return;
    }

    // 1. Clamp translational acceleration by maximum propulsion force / mass
    float max_accel = profile_.max_force / profile_.mass_kg;
    acceleration_ = acceleration_.clamped(max_accel);

    // 2. Compute required collective thrust vector F_thrust = m * (a - g)
    // In simulator frame: +Y is vertical altitude, X/Z are horizontal
    Vec3 thrust_vec{
        profile_.mass_kg * acceleration_.x,
        profile_.mass_kg * (acceleration_.y + G_ACCEL),
        profile_.mass_kg * acceleration_.z
    };
    thrust_vec.y = std::max(0.15f * profile_.mass_kg * G_ACCEL, thrust_vec.y);
    float total_thrust_n = thrust_vec.length();

    // 3. Compute explainable propeller rotation speed omega_p (rad/s) from thrust:
    // T = 4 * k_T * omega_p^2  =>  omega_p = sqrt(T / (4 * k_T))
    float target_omega = std::sqrt(total_thrust_n / std::max(1e-10f, 4.0f * profile_.k_thrust));
    target_omega = std::clamp(target_omega, 0.2f * profile_.hover_omega_rad_s, profile_.max_omega_rad_s);
    // First-order motor ESC lag (time constant ~ 0.03s)
    float motor_alpha = std::clamp(dt / 0.03f, 0.0f, 1.0f);
    propeller_omega_rad_s_ += (target_omega - propeller_omega_rad_s_) * motor_alpha;

    // 4. 6-DOF Rotational & Attitude Quaternion Dynamics:
    // Desired roll (around X/Z) and pitch from commanded horizontal acceleration
    float desired_roll = std::clamp(-acceleration_.z / G_ACCEL, -0.55f, 0.55f);
    float desired_pitch = std::clamp(acceleration_.x / G_ACCEL, -0.55f, 0.55f);
    float desired_yaw = 0.0f;

    Vec3 cur_euler_rad = orientation_.to_euler_deg() * 0.0174532925f;
    // Attitude PD stabilizing controller + external aerodynamic disturbance torque
    float kp_att = 135.0f;
    float kd_att = 20.0f;

    Vec3 alpha_rot{
        kp_att * (desired_roll - cur_euler_rad.x) - kd_att * angular_velocity_.x + (accumulated_torque_.x / profile_.ixx),
        kp_att * (desired_pitch - cur_euler_rad.y) - kd_att * angular_velocity_.y + (accumulated_torque_.y / profile_.iyy),
        kp_att * (desired_yaw - cur_euler_rad.z) - kd_att * angular_velocity_.z + (accumulated_torque_.z / profile_.izz)
    };

    angular_velocity_ += alpha_rot * dt;
    angular_velocity_ = angular_velocity_.clamped(14.0f); // Max 14 rad/s angular rate

    // Quaternion kinematic integration: dq/dt = 0.5 * q * (0, omega)
    Quat omega_q{0.0f, angular_velocity_.x, angular_velocity_.y, angular_velocity_.z};
    Quat q_dot = orientation_ * omega_q;
    orientation_.w += 0.5f * q_dot.w * dt;
    orientation_.x += 0.5f * q_dot.x * dt;
    orientation_.y += 0.5f * q_dot.y * dt;
    orientation_.z += 0.5f * q_dot.z * dt;
    orientation_ = orientation_.normalized();

    // 5. Under-actuated Quadrotor Attitude-to-Translation Coupling:
    // When external wind shear torque tilts the drone away from its desired attitude (delta_roll, delta_pitch),
    // its tilted propeller thrust deflects horizontally and loses vertical lift (cos(roll)*cos(pitch) loss).
    Vec3 new_euler_rad = orientation_.to_euler_deg() * 0.0174532925f;
    float err_roll = new_euler_rad.x - desired_roll;
    float err_pitch = new_euler_rad.y - desired_pitch;
    if (is_in_wake_ || std::abs(err_roll) > 0.03f || std::abs(err_pitch) > 0.03f) {
        acceleration_.x += G_ACCEL * std::sin(err_pitch) * 0.55f;
        acceleration_.z -= G_ACCEL * std::sin(err_roll) * 0.55f;
        float tilt_cos = std::cos(new_euler_rad.x) * std::cos(new_euler_rad.y);
        float lift_loss = std::max(0.0f, 1.0f - tilt_cos);
        acceleration_.y -= G_ACCEL * lift_loss * 0.85f;
    }

    // 6. Integrate linear velocity and position
    velocity_ += acceleration_ * dt;
    velocity_ *= (1.0f - 0.25f * dt); // Air frame drag
    velocity_ = velocity_.clamped(profile_.max_speed);
    position_ += velocity_ * dt;

    // Keep within arena bounds
    arena.clamp_position(position_, velocity_);

    // Save net step acceleration for effort telemetry and reset per-step accumulators
    last_acceleration_ = acceleration_;
    acceleration_ = Vec3{0.0f, 0.0f, 0.0f};
    accumulated_torque_ = Vec3{0.0f, 0.0f, 0.0f};

    // Spin rotors visually proportional to real propeller omega
    rotor_angle_ += (propeller_omega_rad_s_ * 0.045f);
    if (rotor_angle_ > 360.0f) rotor_angle_ = std::fmod(rotor_angle_, 360.0f);

    // Update motion trail
    trail_.push_back(position_);
    if (trail_.size() > MAX_TRAIL_LENGTH) {
        trail_.pop_front();
    }
}

void Drone::park_on_ground(const Vec3& target_pos, float dt) {
    crashed_ = false;
    float alpha = std::clamp(14.0f * dt, 0.0f, 1.0f);
    position_ += (target_pos - position_) * alpha;
    velocity_ = Vec3{0.0f, 0.0f, 0.0f};
    acceleration_ = Vec3{0.0f, 0.0f, 0.0f};
    last_acceleration_ = Vec3{0.0f, 0.0f, 0.0f};
    accumulated_torque_ = Vec3{0.0f, 0.0f, 0.0f};
    angular_velocity_ = Vec3{0.0f, 0.0f, 0.0f};
    orientation_ = Quat{1.0f, 0.0f, 0.0f, 0.0f};
    reference_position_ = target_pos;
    propeller_omega_rad_s_ *= std::max(0.0f, 1.0f - 6.0f * dt);
    rotor_angle_ = std::fmod(rotor_angle_ + propeller_omega_rad_s_ * 0.045f, 360.0f);
    if (!trail_.empty() && position_.y <= 0.08f) {
        trail_.clear();
    }
}

} // namespace swarm
