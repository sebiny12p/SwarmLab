#pragma once

#include "raylib.h"
#include "Swarm.hpp"
#include "SimulationConfig.hpp"
#include "FlightReplay.hpp"

namespace swarm {

class Renderer3D {
public:
    Renderer3D(int width, int height, const char* title, bool skip_intro = false);
    ~Renderer3D();

    void update_camera(SimulationConfig& config, const Swarm& swarm);
    void render(Swarm& swarm, SimulationConfig& config);

    [[nodiscard]] bool should_close() const;

private:
    void handle_mouse_input(Swarm& swarm, SimulationConfig& config);
    void draw_arena(const Arena& arena);
    void draw_drone(const Drone& drone, const SimulationConfig& config);
    void draw_wake_cone(const Drone& drone, const Arena& arena, const SimulationConfig& config);
    void draw_safety_envelope(const Drone& drone, const SimulationConfig& config);

    void draw_top_transport_bar(SimulationConfig& config, Swarm& swarm);
    void draw_hardware_flight_bar(SimulationConfig& config, Swarm& swarm);
    void draw_preflight_checklist(const SimulationConfig& config, const Swarm& swarm);
    void draw_bottom_viewport_dock(SimulationConfig& config, Swarm& swarm);
    void draw_ui_panel(SimulationConfig& config, Swarm& swarm);
    void draw_drone_inspector_card(int x, int y, int w, int h, SimulationConfig& config, const Swarm& swarm);
    void draw_telemetry_graph(int x, int y, int w, int h, const Swarm& swarm, int graph_mode);
    void draw_opening_animation(float dt);
    void draw_settings_modal(SimulationConfig& config, Swarm& swarm);
    void draw_replay_modal(SimulationConfig& config, Swarm& swarm);
    void draw_save_csv_modal(SimulationConfig& config);
    void draw_replay_timeline_bar(SimulationConfig& config, Swarm& swarm);

    Camera3D camera_{};
    float camera_angle_h_ = 0.785f; // ~45 deg
    float camera_angle_v_ = 0.523f; // ~30 deg
    float camera_dist_ = 8.5f;
    Vector3 camera_target_{0.0f, 1.5f, 0.0f};

    Texture2D intro_logo_tex_{};
    bool intro_logo_loaded_ = false;
    float intro_elapsed_ = 0.0f;
    bool intro_active_ = true;
    FlightReplayPlayer replay_player_;
    std::vector<std::string> replay_files_;
    int replay_filter_ = 0;
    int replay_page_ = 0;

    // Animated Pre-Flight Safety Checklist state
    float checklist_anim_alpha_ = 0.0f;
    bool checklist_had_issues_ = false;
    float checklist_clear_timer_ = 0.0f;

    // Interactive 3D dragging state (Tripod HEAVY_QUAD & Line Sweep endpoints/center, alongside sliders)
    enum class DragTarget { NONE, TRIPOD, LINE_P0, LINE_P1, LINE_CENTER };
    DragTarget drag_target_ = DragTarget::NONE;
    int drag_drone_id_ = -1;
    float drag_plane_y_ = 1.0f;

    // Save / Rename recorded CSV modal state
    bool show_save_csv_modal_ = false;
    std::string pending_csv_path_;
    std::string csv_name_input_;

    // Settings -> Lighthouse Config Flasher state
    std::string lh_flash_config_path_;
    std::string lh_flash_addr_input_;

    int screen_width_;
    int screen_height_;
};

} // namespace swarm
