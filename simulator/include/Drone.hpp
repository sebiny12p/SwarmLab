#pragma once

#include <vector>
#include <array>
#include <deque>
#include <string>
#include <cmath>
#include <algorithm>
#include "Vec3.hpp"
#include "Arena.hpp"

namespace swarm {

enum class DroneType {
    HEAVY_QUAD,      // Heavyweight ~2000g (18cm props)
    BOLT,       // Mid-tier ~350g AUW / 200g base (7.5cm props)
    CRAZYFLIE   // Micro ~27g (4.5cm props)
};

struct DroneProfile {
    // 1. Mass & Geometric dimensions (matching simulator/urdf/*.urdf)
    float mass_kg = 0.027f;
    float arm_length = 0.046f;         // Motor arm length L (m)
    float prop_radius = 0.0225f;       // Single propeller radius R_p (m)
    float visual_radius = 0.08f;
    float collision_radius = 0.25f;
    float max_speed = 6.0f;
    float max_force = 12.0f;

    // 2. Inertial Tensor diagonal (kg * m^2) from URDF
    float ixx = 1.657e-5f;
    float iyy = 1.665e-5f;
    float izz = 2.926e-5f;

    // 3. Rotor Propulsion & Aerodynamic Drag Constants
    // Thrust per rotor: T_k = k_thrust * omega_k^2 (N)
    // Total thrust (4 rotors): T = 4 * k_thrust * omega_p^2
    float k_thrust = 2.88e-8f;         // N * s^2 / rad^2
    float k_torque = 7.24e-10f;        // N * m * s^2 / rad^2
    float hover_omega_rad_s = 1515.8f; // Hover propeller angular velocity (rad/s)
    float max_omega_rad_s = 2600.0f;   // Max propeller angular velocity (rad/s)
    float drag_cd = 0.45f;             // Parasitic drag coefficient C_D
    float projected_area = 0.0044f;    // Effective aerodynamic cross-section A_proj (m^2)
    float inflow_susceptibility = 1.2f;// Rotor thrust degradation coupling in descending wake

    // 4. Explainable Wake Cone Geometry (Actuator Disk + Non-Uniform Annular Jet + Wall-Jet)
    float downwash_radius_top = 0.068f;// Equivalent quadrotor disk radius R_eq = 2*R_p + 0.5*L
    float downwash_reach = 0.45f;      // Effective axial reach of downwash jet (m)
    float downwash_expansion_tan = 0.16f; // Turbulent jet spreading rate alpha_jet = tan(theta_0)
    float jet_contraction_factor = 1.00f; // Non-uniform inflow + hub-blockage + multi-rotor jet merging factor kappa_w
    float downwash_peak_velocity = 8.24f; // Hover slipstream speed w_0 = 2 * v_0 (m/s)
    float wind_susceptibility = 1.0f;

    // 5. Experimental Heterogeneous Avoidance Envelope (calibrated from & Sim runs)
    float avoid_radius_xy = 0.28f;     // Horizontal side-pass safety radius (m)
    float avoid_depth_down = 0.38f;    // Vertical downwash avoidance depth below drone (m)
    float avoid_height_up = 0.16f;     // Vertical over-crossing / aspiration clearance above drone (m)

    const char* urdf_file = "simulator/urdf/crazyflie_2_1.urdf";
};

class Drone {
public:
    Drone(int id, DroneType type, const Vec3& pos, const Vec3& vel = Vec3{0, 0, 0});

    [[nodiscard]] int id() const { return id_; }
    [[nodiscard]] DroneType type() const { return type_; }
    [[nodiscard]] const Vec3& position() const { return position_; }
    [[nodiscard]] const Vec3& velocity() const { return velocity_; }
    [[nodiscard]] const Vec3& acceleration() const { return acceleration_; }
    [[nodiscard]] const Vec3& last_acceleration() const { return last_acceleration_; }
    [[nodiscard]] const DroneProfile& profile() const { return profile_; }

    // 6-DOF Attitude Quaternion & Rotational State
    [[nodiscard]] const Quat& orientation() const { return orientation_; }
    [[nodiscard]] const Vec3& angular_velocity() const { return angular_velocity_; }
    [[nodiscard]] Vec3 euler_deg() const { return orientation_.to_euler_deg(); }
    [[nodiscard]] Vec3 body_up_axis() const;

    // 3D positions of the 4 propellers ("windmills") in world coordinates, tilted by 6-DOF orientation
    [[nodiscard]] std::array<Vec3, 4> visual_rotor_positions() const;
    [[nodiscard]] std::array<Vec3, 4> physical_rotor_positions() const;

    // Explainable Rotor Speed & Local Wind State
    [[nodiscard]] float propeller_omega_rad_s() const { return propeller_omega_rad_s_; }
    [[nodiscard]] float propeller_rpm() const { return propeller_omega_rad_s_ * 9.5492966f; }
    [[nodiscard]] float induced_velocity_v0() const;
    [[nodiscard]] float slipstream_velocity_w0() const;

    [[nodiscard]] const Vec3& local_wind_velocity() const { return local_wind_velocity_; }
    void set_local_wind_velocity(const Vec3& w) { local_wind_velocity_ = w; }
    void add_local_wind_velocity(const Vec3& w) { local_wind_velocity_ += w; }

    [[nodiscard]] const Vec3& reference_position() const { return reference_position_; }
    void set_reference_position(const Vec3& ref) { reference_position_ = ref; }

    [[nodiscard]] bool is_in_wake() const { return is_in_wake_; }
    void set_in_wake(bool in_wake) { is_in_wake_ = in_wake; }
    [[nodiscard]] bool is_in_core() const { return is_in_core_; }
    void set_in_core(bool in_core) { is_in_core_ = in_core; }
    [[nodiscard]] bool is_crashed() const { return crashed_; }
    void trigger_crash() {
        if (!crashed_) {
            crashed_ = true;
            propeller_omega_rad_s_ = 0.0f;
        }
    }
    void clear_crash() { crashed_ = false; }

    void set_position(const Vec3& p) { position_ = p; }
    void set_velocity(const Vec3& v) { velocity_ = v; }
    void set_orientation(const Quat& q) { orientation_ = q.normalized(); }
    void set_angular_velocity(const Vec3& w) { angular_velocity_ = w; }
    void set_propeller_omega_rad_s(float omega) { propeller_omega_rad_s_ = std::max(0.0f, omega); }
    void spin_rotor_visual(float dt) { rotor_angle_ = std::fmod(rotor_angle_ + propeller_omega_rad_s_ * 0.045f * (dt / 0.016f), 360.0f); }

    void apply_force(const Vec3& force);
    void apply_torque(const Vec3& torque);
    void update_physics(float dt, const Arena& arena);
    void park_on_ground(const Vec3& target_pos, float dt);
    void clear_trail() { trail_.clear(); }

    // Trail for rendering motion history
    [[nodiscard]] const std::deque<Vec3>& trail() const { return trail_; }
    [[nodiscard]] float rotor_angle() const { return rotor_angle_; }

    static DroneProfile get_default_profile(DroneType type);

private:
    int id_;
    DroneType type_;
    DroneProfile profile_;

    Vec3 position_{0.0f, 0.0f, 0.0f};
    Vec3 velocity_{0.0f, 0.0f, 0.0f};
    Vec3 acceleration_{0.0f, 0.0f, 0.0f};
    Vec3 last_acceleration_{0.0f, 0.0f, 0.0f};

    Quat orientation_{1.0f, 0.0f, 0.0f, 0.0f};
    Vec3 angular_velocity_{0.0f, 0.0f, 0.0f};
    Vec3 accumulated_torque_{0.0f, 0.0f, 0.0f};

    float propeller_omega_rad_s_ = 1515.8f;
    Vec3 local_wind_velocity_{0.0f, 0.0f, 0.0f};
    Vec3 reference_position_{0.0f, 0.0f, 0.0f};

    float rotor_angle_ = 0.0f;
    bool is_in_wake_ = false;
    bool is_in_core_ = false;
    bool crashed_ = false;

    std::deque<Vec3> trail_;
    static constexpr size_t MAX_TRAIL_LENGTH = 45;
};

} // namespace swarm
