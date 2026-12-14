#pragma once

#include <string>
#include <cstdint>
#include <vector>

namespace swarm {

enum class WaypointMode {
    FIGURE_8,
    CIRCLE,
    HOVER_CENTER,
    MANUAL_CLICK
};

enum class FormationMode {
    FREE_FLOCKING,
    ESCORT_RING,
    V_FORMATION,
    BONNEFOND_VAT      // Bonnefond, Simonin, Guerin-Lassous (IROS 2021) VAT + Heterogeneous Avoidance
};

enum class ScenarioMode {
    INTERACTIVE_SWARM,         // Free or Formation multi-agent swarm flight
    CROSSING_VERTICAL_CROSSING_1M,  // Robots going over/under each other at 1m high (NO avoidance)
    CROSSING_HORIZONTAL_PASS_1M     // Robots passing side-by-side at 1m high (NO avoidance)
};

enum class CameraPreset {
    FREE_ORBIT,
    TOP_DOWN,
    CHASE_HEAVY_QUAD,
    CHASE_SCOUT
};

enum class CagePreset {
    STANDARD_ROOM,         // 3.0m x 3.0m x 3.0m
    MOTION_CAPTURE_CAGE  // 4.6m x 3.46m x 1.9m
};

struct ArenaConfig {
    float width = 3.0f;        // X axis span [-width/2, width/2]
    float length = 3.0f;       // Z axis span [-length/2, length/2]
    float height = 3.0f;       // Y axis span [0, height]
    float soft_margin = 0.5f;  // Distance from boundary to start applying soft repulsion
    float wall_repulsion = 15.0f; // Force coefficient for walls/ceiling/floor
    CagePreset cage_preset = CagePreset::STANDARD_ROOM;
    bool show_lighthouse = true;
};

struct ObstacleConfig {
    bool enabled = false;
    float x = 0.35f;
    float z = 0.25f;
    float radius = 0.16f;
    float repulsion_dist = 0.65f;
    float repulsion_strength = 16.0f;
};

struct VirtualDroneObstacleConfig {
    bool enabled = false;
    bool is_leader = false;      // True: Tripod HEAVY_QUAD acts as the swarm formation leader (all real drones orbit/escort it!)
    float x = 0.0f;              // Tripod X position in cage (m)
    float y = 1.00f;             // Tripod height in cage (m)
    float z = 0.0f;              // Tripod Z position in cage (m)
    bool motors_on = true;       // True: spinning rotors + full HEAVY_QUAD downwash wake cone avoidance; False: static tripod body only
    float clearance_m = 0.55f;   // Horizontal clearance around tripod/HEAVY_QUAD frame (m)
    float tripod_thrust = 20000.0f; // Live open-loop thrust sent to real anchored tripod HEAVY_QUAD (0..38000)
};

struct DroneLinePatrol {
    int drone_id = -1;
    bool active = true;
    float x = 0.0f;           // Line center X (m)
    float y = 1.00f;          // Line elevation Y (m)
    float z = 0.0f;           // Line center Z (m)
    float angle_deg = 0.0f;   // Direction angle in XZ plane (0=Z, 90=X, any 0..360)
    float pitch_deg = 0.0f;   // Vertical tilt angle (-45..+45 deg, 0=horizontal)
    float span_m = 1.10f;     // Half-length of sweep (-span..+span)
    float speed_mps = 0.32f;  // Constant horizontal sweep speed (m/s)
};

struct FlockingConfig {
    float separation_weight = 2.5f;
    float alignment_weight = 1.2f;
    float cohesion_weight = 1.0f;
    float goal_weight = 1.5f;
    float aerodynamic_avoidance_weight = 4.5f; // Standard balanced aerodynamic avoidance
    float envelope_scale = 1.00f;              // Scaled wind bubble around fixed propeller core (0.00x Core-Only .. 1.00x Calib .. 1.50x Safe)
    bool use_heterogeneous_avoidance = true;   // True: drone-type-specific avoidance; False: homogeneous spherical

    float neighbor_radius = 3.0f;
    float min_separation_dist = 0.6f;
    float safe_wake_margin = 0.35f; // Extra clearance radius outside the wake cone
    FormationMode formation_mode = FormationMode::ESCORT_RING;

    // Bonnefond (2021, 2023) VAT Model Parameters (Vasarhelyi + Attraction)
    float vat_v_flock = 0.35f;      // Preferred self-propulsion speed v^flock (m/s)
    float vat_r0_rep = 0.55f;       // Base repulsion threshold r_0^rep (m)
    float vat_p_rep = 1.10f;        // Linear repulsion gain p^rep
    float vat_r0_att = 0.95f;       // Attraction slack threshold r_0^att (m)
    float vat_p_att = 0.45f;        // Linear attraction gain p^att
    float vat_c_frict = 1.20f;      // Viscous velocity alignment gain C_frict
    float vat_v_frict = 0.12f;      // Allowed velocity slack V_frict (m/s)
    float vat_acc_frict = 0.80f;    // Braking acceleration a_frict (m/s^2)
    float vat_p_frict = 3.50f;      // Linear braking slope p_frict (1/s)
    float vat_r0_frict = 0.45f;     // Friction stopping distance r_0^frict (m)
};

struct PIRScenarioConfig {
    ScenarioMode mode = ScenarioMode::INTERACTIVE_SWARM;
    int leader_type_idx = 1;         // 0: CRAZYFLIE, 1: BOLT, 2: HEAVY_QUAD
    int follower_type_idx = 0;       // 0: CRAZYFLIE, 1: BOLT, 2: HEAVY_QUAD
    float leader_altitude_m = 1.00f; // 1.0 meter high per Mid-project meeting specs
    float delta_z_m = -0.22f;        // Vertical separation for over/under crossing (+ above, - below)
    float delta_x_m = 0.20f;         // Lateral separation for side-by-side pass at 1m high
    float sweep_speed_mps = 0.32f;   // Constant horizontal sweep speed (m/s)
    float sweep_span_m = 1.15f;      // Sweep from -1.15m to +1.15m
    bool both_moving_cross = false;  // True: both robots fly in opposite directions & cross at 1m; False: Drone 0 hovers at 1m, Drone 1 crosses
};

struct FleetConfig {
    int num_heavy_quad = 1;         // Heavy 2kg drone
    int num_bolt = 0;          // Medium ~350g drones
    int num_crazyflie = 3;     // Micro 27g drones
    uint32_t spawn_seed = 1337;// RNG seed for initial 3D spatial placement
};

struct DisplayConfig {
    bool show_wake_cones = false; // Starts deactivated by default (toggle via 'W')
    bool show_safety_radii = false;
    bool show_trajectories = true;
    bool show_particles = true;     // Airflow downwash streamlines from the 4 propellers
    bool show_twin_overlay = true;  // Real-vs-Sim twin overlay sphere & tether (toggle via 'T' or bottom dock)
    bool show_hud = true;
    bool camera_orbit_auto = false;
    CameraPreset camera_preset = CameraPreset::FREE_ORBIT;
    WaypointMode waypoint_mode = WaypointMode::FIGURE_8;
    int graph_mode = 0;             // 0: Speed & Incursions, 1: Min Clearance Distance
    int selected_drone_id = 0;      // ID of selected drone in 3D / Drone Inspector / Line Sweep
    int leader_drone_id = 0;        // ID of active leader drone in leader-based formation modes
    bool pick_leader_mode = false;  // When true, clicking a drone in 3D promotes it to leader
    int ui_tab = 0;                 // 0: Scenario, 1: Arena & Fleet, 2: Telemetry
    bool show_settings_modal = false;
    int settings_tab = 0;           // 0: VAT Gains, 1: Bridge & Ports, 2: App Prefs
    bool show_replay_modal = false;
    bool skip_opening_animation = false;
    float ui_scale = 1.00f;         // Global UI text & button scale (0.85x .. 1.65x)
    bool auto_record_on_launch = true; // Auto-start CSV recording on Take Off / Simulation Resume
};

struct SimState {
    bool is_paused = false;
    float time_scale = 1.0f;
    bool reset_requested = false;
    float current_time = 0.0f;
    int active_downwash_incursions = 0;
    bool export_csv_requested = false;
    bool is_recording_log = false;
    std::string active_log_filepath = "";
    std::string export_status_msg = "";
    float export_status_timer = 0.0f;
    float gust_timer = 0.0f;
    float gust_force_x = 0.0f;
    float gust_force_z = 0.0f;
    float cumulative_incursion_time = 0.0f;
};

enum class HILFlightCommand {
    GROUND = 0,
    FLY = 1,
    LAND = 2,
    ESTOP = 3
};

struct BridgeConfig {
    bool enabled = false;
    std::string target_ip = "127.0.0.1";
    int target_port = 9090;
    int feedback_port = 9092;
    float broadcast_rate_hz = 30.0f;
    uint64_t packets_sent = 0;
    HILFlightCommand hil_cmd = HILFlightCommand::GROUND;
    uint32_t hil_cmd_seq = 0;
    bool hardware_synced = false;
    int synced_drone_count = 0;
    bool restart_requested = false;
    bool return_to_home_land = true;
    std::string land_single_hw_label;
    uint32_t land_single_seq = 0;
    bool hw_taking_off = false;  // bridge reports its takeoff sequence: twins are held on the real poses meanwhile
    // Mirror + stream mode (opt-in, --mirror-stream): while live, each digital twin is pinned to its drone's
    // latest Lighthouse pose, so flocking and avoidance are computed on where the real drone actually is.
    // The twin's commanded velocity is sent to the bridge, which streams short-leash position setpoints.
    bool mirror_stream = false;
    float mirror_pose_timeout_s = 0.35f; // older real pose => not mirrored, bridge holds that drone in place
};

struct ReplayConfig {
    bool active = false;
    bool playing = true;
    float current_time = 0.0f;
    float duration = 0.0f;
    float playback_speed = 1.0f;
    std::string loaded_path = "";
};

struct LeaderConfig {
    bool is_anchored = false;      // If true, designated leader is locked stationary (0 m/s)
    float anchor_height = 1.0f;    // Default 1.0m station height for PIR scenarios
};

struct SimulationConfig {
    ArenaConfig arena;
    FlockingConfig flocking;
    PIRScenarioConfig crossing_scenario;
    FleetConfig fleet;
    DisplayConfig display;
    SimState state;
    BridgeConfig bridge;
    LeaderConfig leader;
    ObstacleConfig obstacle;
    VirtualDroneObstacleConfig virtual_obstacle;
    std::vector<DroneLinePatrol> line_patrols;
    ReplayConfig replay;
};

} // namespace swarm
