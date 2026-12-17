#include "Renderer3D.hpp"
#include "SettingsManager.hpp"
#include "MissionManager.hpp"
#include "Win32Utils.hpp"
#include <cmath>
#include <ctime>
#include <string>
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <cstdlib>
#include <vector>
#if defined(__EMSCRIPTEN__)
#include <emscripten/emscripten.h>
#include <emscripten/html5.h>
#endif

namespace swarm {

static Font g_ui_font{};
static bool g_has_ui_font = false;
static bool g_modal_block_input = false;
static float g_ui_scale = 1.0f;
static float g_web_render_scale = 1.0f;
static bool g_ui_clip_active = false;
static Rectangle g_ui_clip_rec{0.0f, 0.0f, 0.0f, 0.0f};

constexpr float kFontScale = 1.36f;

inline Vector2 GetUIMousePosition() {
    Vector2 m = GetMousePosition();
    float s = (g_ui_scale > 0.01f) ? g_ui_scale : 1.0f;
    return Vector2{m.x / s, m.y / s};
}

inline void DrawUIText(const char* text, float posX, float posY, int fontSize, Color color) {
    if (g_has_ui_font) {
        float eff_sz = static_cast<float>(fontSize) * kFontScale;
        ::DrawTextEx(g_ui_font, text, Vector2{posX, posY - eff_sz * 0.10f}, eff_sz, 0.4f, color);
    } else {
        ::DrawText(text, static_cast<int>(posX), static_cast<int>(posY), std::max(8, fontSize), color);
    }
}

inline int MeasureUIText(const char* text, int fontSize) {
    if (g_has_ui_font) {
        Vector2 sz = ::MeasureTextEx(g_ui_font, text, static_cast<float>(fontSize) * kFontScale, 0.4f);
        return static_cast<int>(std::ceil(sz.x));
    }
    return ::MeasureText(text, std::max(8, fontSize));
}

inline int MeasureUITextHeight(const char* text, int fontSize) {
    if (g_has_ui_font) {
        Vector2 sz = ::MeasureTextEx(g_ui_font, text, static_cast<float>(fontSize) * kFontScale, 0.4f);
        return static_cast<int>(std::ceil(sz.y));
    }
    return std::max(8, fontSize);
}

namespace {
std::string make_timestamped_export_path(const char* prefix) {
    std::filesystem::create_directories("exports");
    std::time_t now = std::time(nullptr);
    std::tm tm_now{};
#if defined(_WIN32)
    localtime_s(&tm_now, &now);
#else
    localtime_r(&now, &tm_now);
#endif
    char buf[64];
    std::snprintf(buf, sizeof(buf), "exports/%s_%04d%02d%02d_%02d%02d%02d.csv",
                  prefix, tm_now.tm_year + 1900, tm_now.tm_mon + 1, tm_now.tm_mday,
                  tm_now.tm_hour, tm_now.tm_min, tm_now.tm_sec);
    return std::string(buf);
}

void start_csv_recording(SimulationConfig& config, const Swarm& swarm, const char* status_prefix) {
    if (config.state.is_recording_log) return;
    config.state.is_recording_log = true;
    config.state.active_log_filepath = make_timestamped_export_path("rec");
    swarm.append_timeseries_csv(config.state.active_log_filepath, true);
    swarm.append_timeseries_csv(config.state.active_log_filepath, false);
    config.state.export_status_msg = std::string(status_prefix) + config.state.active_log_filepath;
    config.state.export_status_timer = 4.0f;
}

DroneType idx_to_type(int idx) {
    if (idx <= 0) return DroneType::CRAZYFLIE;
    if (idx == 1) return DroneType::BOLT;
    return DroneType::HEAVY_QUAD;
}

static bool DrawSlider(int x, int y, int w, int h, const char* label, float* val, float min_v, float max_v, const char* fmt) {
    DrawUIText(label, x, y, 12, Color{215, 225, 240, 255});

    Rectangle bar_rec{static_cast<float>(x), static_cast<float>(y + 15), static_cast<float>(w), static_cast<float>(h)};
    DrawRectangleRounded(bar_rec, 0.45f, 4, Color{38, 46, 62, 255});

    float norm = (*val - min_v) / (max_v - min_v);
    norm = std::clamp(norm, 0.0f, 1.0f);

    Rectangle fill_rec{bar_rec.x, bar_rec.y, bar_rec.width * norm, bar_rec.height};
    DrawRectangleRounded(fill_rec, 0.45f, 4, Color{0, 175, 245, 255});

    Vector2 handle_center{bar_rec.x + bar_rec.width * norm, bar_rec.y + bar_rec.height * 0.5f};
    DrawCircleV(handle_center, bar_rec.height * 0.68f, Color{255, 255, 255, 255});

    char buf[32];
    snprintf(buf, sizeof(buf), fmt, *val);
    DrawUIText(buf, x + w + 10, y + 14, 12, Color{95, 215, 255, 255});

    if (g_modal_block_input) return false;
    Vector2 m = GetUIMousePosition();
    if (g_ui_clip_active && !CheckCollisionPointRec(m, g_ui_clip_rec)) return false;
    if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) &&
        CheckCollisionPointRec(m, Rectangle{bar_rec.x - 6, bar_rec.y - 6, bar_rec.width + 12, bar_rec.height + 12})) {
        float new_norm = (m.x - bar_rec.x) / bar_rec.width;
        *val = min_v + std::clamp(new_norm, 0.0f, 1.0f) * (max_v - min_v);
        return true;
    }
    return false;
}

static bool DrawButton(Rectangle rec, const char* text, Color bg_col, int font_size = 12, Color border_override = Color{255, 255, 255, 55}) {
    Vector2 m = GetUIMousePosition();
    bool in_clip = !g_ui_clip_active || CheckCollisionPointRec(m, g_ui_clip_rec);
    bool hovered = !g_modal_block_input && in_clip && CheckCollisionPointRec(m, rec);
    Color col = hovered ? Color{static_cast<unsigned char>(std::min(255, bg_col.r + 28)),
                                static_cast<unsigned char>(std::min(255, bg_col.g + 28)),
                                static_cast<unsigned char>(std::min(255, bg_col.b + 28)), bg_col.a} : bg_col;

    DrawRectangleRounded(rec, 0.28f, 4, col);
    DrawRectangleRoundedLines(rec, 0.28f, 4, 1.0f, border_override);

    int eff_fs = font_size;
    int tw = MeasureUIText(text, eff_fs);
    while (eff_fs > 6 && static_cast<float>(tw) > rec.width - 8.0f) {
        eff_fs--;
        tw = MeasureUIText(text, eff_fs);
    }
    int th = MeasureUITextHeight(text, eff_fs);
    DrawUIText(text, rec.x + (rec.width - tw) * 0.5f, rec.y + (rec.height - th * 0.85f) * 0.5f, eff_fs, WHITE);

    return hovered && IsMouseButtonPressed(MOUSE_BUTTON_LEFT);
}

static bool DrawIntStepper(int x, int y, const char* label, int* val, int min_v, int max_v, Color badge_col) {
    DrawUIText(label, x, y + 5, 12, Color{220, 228, 240, 255});

    int btn_w = 28;
    int btn_h = 24;
    int right_x = x + 212;

    bool changed = false;
    if (DrawButton(Rectangle{static_cast<float>(right_x), static_cast<float>(y), static_cast<float>(btn_w), static_cast<float>(btn_h)}, "-", Color{45, 55, 75, 255})) {
        if (*val > min_v) { (*val)--; changed = true; }
    }

    char buf[16];
    snprintf(buf, sizeof(buf), "%d", *val);
    int tw = MeasureUIText(buf, 14);
    DrawUIText(buf, right_x + btn_w + (42 - tw) / 2, y + 5, 14, badge_col);

    if (DrawButton(Rectangle{static_cast<float>(right_x + btn_w + 42), static_cast<float>(y), static_cast<float>(btn_w), static_cast<float>(btn_h)}, "+", Color{45, 55, 75, 255})) {
        if (*val < max_v) { (*val)++; changed = true; }
    }
    return changed;
}

static void download_csv_in_browser(const std::string& csv_path) {
#if defined(__EMSCRIPTEN__)
    std::ifstream f(csv_path, std::ios::binary);
    if (!f.is_open()) return;
    std::string content((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    std::string fname = std::filesystem::path(csv_path).filename().string();
    if (fname.empty()) fname = "swarmlab_telemetry.csv";
    EM_ASM({
        var name = UTF8ToString($0);
        var text = UTF8ToString($1);
        var blob = new Blob([text], { type: "text/csv;charset=utf-8;" });
        var url = URL.createObjectURL(blob);
        var a = document.createElement("a");
        a.href = url;
        a.download = name;
        document.body.appendChild(a);
        a.click();
        document.body.removeChild(a);
        setTimeout(function() { URL.revokeObjectURL(url); }, 1500);
    }, fname.c_str(), content.c_str());
#else
    (void)csv_path;
#endif
}

static void launch_interactive_bridge_terminal() {
#if defined(__EMSCRIPTEN__)
    return;
#else
    namespace fs = std::filesystem;
    const char* app_dir = GetApplicationDirectory();
    std::string base_dir = app_dir ? std::string(app_dir) : std::string();
    fs::path script;
    for (const std::string& cand : {
             base_dir + "../../hardware/swarm_hil_bridge.py",
             base_dir + "../hardware/swarm_hil_bridge.py",
             base_dir + "hardware/swarm_hil_bridge.py",
             std::string("hardware/swarm_hil_bridge.py"),
             std::string("../hardware/swarm_hil_bridge.py"),
             std::string("../../hardware/swarm_hil_bridge.py")
         }) {
        if (fs::exists(cand)) {
            script = fs::canonical(cand);
            break;
        }
    }
    if (script.empty()) return;

#if defined(_WIN32)
    std::string hw_dir = script.parent_path().string();
    std::string cmd = "start \"SwarmLab Hardware Bridge\" powershell -NoExit -Command \"Set-Location '" + hw_dir + "'; python swarm_hil_bridge.py --interactive\"";
    std::system(cmd.c_str());
#else
    std::string hw_dir = script.parent_path().string();
    std::string cmd = "x-terminal-emulator -e bash -c \"cd '" + hw_dir + "' && python3 swarm_hil_bridge.py --interactive; exec bash\" &";
    std::system(cmd.c_str());
#endif
#endif
}

static void launch_flight_report_plotter(const std::string& csv_path) {
#if defined(__EMSCRIPTEN__)
    download_csv_in_browser(csv_path);
    return;
#else
    namespace fs = std::filesystem;
    if (csv_path.empty()) return;
    const char* app_dir = GetApplicationDirectory();
    std::string base_dir = app_dir ? std::string(app_dir) : std::string();
    fs::path script;
    for (const std::string& cand : {
             base_dir + "../../analysis/generate_flight_report.py",
             base_dir + "../analysis/generate_flight_report.py",
             base_dir + "analysis/generate_flight_report.py",
             std::string("analysis/generate_flight_report.py"),
             std::string("../analysis/generate_flight_report.py"),
             std::string("../../analysis/generate_flight_report.py")
         }) {
        if (fs::exists(cand)) {
            script = fs::canonical(cand);
            break;
        }
    }
    if (script.empty()) return;
    std::string abs_csv = fs::exists(csv_path) ? fs::canonical(csv_path).string() : csv_path;
#if defined(_WIN32)
    std::string cmd = "start /B python \"" + script.string() + "\" \"" + abs_csv + "\" --open";
    std::system(cmd.c_str());
#else
    std::string cmd = "python3 \"" + script.string() + "\" \"" + abs_csv + "\" &";
    std::system(cmd.c_str());
#endif
#endif
}

// Opens hardware/lighthouse_geometry.py <mode> --addr <addr> in its own terminal (mode: estimate | save).
// addr only holds [0-9a-zA-Z/:] (filtered at input), so it is safe inside the quotes below.
static void launch_lighthouse_geometry_tool(const std::string& mode, const std::string& addr) {
#if defined(__EMSCRIPTEN__)
    (void)mode; (void)addr;
    return;
#else
    namespace fs = std::filesystem;
    if (addr.empty()) return;
    const char* app_dir = GetApplicationDirectory();
    std::string base_dir = app_dir ? std::string(app_dir) : std::string();
    fs::path script;
    for (const std::string& cand : {
             base_dir + "../../hardware/lighthouse_geometry.py",
             base_dir + "../hardware/lighthouse_geometry.py",
             base_dir + "hardware/lighthouse_geometry.py",
             std::string("hardware/lighthouse_geometry.py"),
             std::string("../hardware/lighthouse_geometry.py")
         }) {
        if (fs::exists(cand)) {
            script = fs::canonical(cand);
            break;
        }
    }
    if (script.empty()) return;
    std::string hw_dir = script.parent_path().string();
#if defined(_WIN32)
    std::string cmd = "start \"SwarmLab Lighthouse Geometry\" powershell -NoExit -Command \"Set-Location '" + hw_dir +
                      "'; python lighthouse_geometry.py " + mode + " --addr '" + addr + "'\"";
    std::system(cmd.c_str());
#else
    std::string cmd = "x-terminal-emulator -e bash -c \"cd '" + hw_dir +
                      "' && python3 lighthouse_geometry.py " + mode + " --addr '" + addr + "'; exec bash\" &";
    std::system(cmd.c_str());
#endif
#endif
}

static std::string find_default_lh_config() {
    namespace fs = std::filesystem;
    const char* app_dir = GetApplicationDirectory();
    std::string base_dir = app_dir ? std::string(app_dir) : std::string();
    for (const std::string& cand : {
             base_dir + "../../hardware/lighthouse_example.yaml",
             base_dir + "../hardware/lighthouse_example.yaml",
             base_dir + "hardware/lighthouse_example.yaml",
             std::string("hardware/lighthouse_example.yaml"),
             std::string("../hardware/lighthouse_example.yaml")
         }) {
        if (fs::exists(cand)) return fs::canonical(cand).string();
    }
    return "";
}

static void launch_lighthouse_flasher(const std::string& addr, const std::string& yaml_path, bool set_ch80) {
#if defined(__EMSCRIPTEN__)
    (void)addr; (void)yaml_path; (void)set_ch80;
    return;
#else
    namespace fs = std::filesystem;
    if (addr.empty()) return;
    const char* app_dir = GetApplicationDirectory();
    std::string base_dir = app_dir ? std::string(app_dir) : std::string();
    fs::path script;
    for (const std::string& cand : {
             base_dir + "../../hardware/flash_lighthouse.py",
             base_dir + "../hardware/flash_lighthouse.py",
             base_dir + "hardware/flash_lighthouse.py",
             std::string("hardware/flash_lighthouse.py"),
             std::string("../hardware/flash_lighthouse.py")
         }) {
        if (fs::exists(cand)) {
            script = fs::canonical(cand);
            break;
        }
    }
    if (script.empty()) return;
    std::string cfg_arg = yaml_path.empty() ? "" : (" --config '" + yaml_path + "'");
    std::string ch_arg = set_ch80 ? " --set-ch80" : "";
#if defined(_WIN32)
    std::string hw_dir = script.parent_path().string();
    std::string cmd = "start \"SwarmLab Lighthouse Flasher\" powershell -NoExit -Command \"Set-Location '" + hw_dir +
                      "'; python flash_lighthouse.py --addr '" + addr + "'" + cfg_arg + ch_arg + "\"";
    std::system(cmd.c_str());
#else
    std::string hw_dir = script.parent_path().string();
    std::string cmd = "x-terminal-emulator -e bash -c \"cd '" + hw_dir +
                      "' && python3 flash_lighthouse.py --addr '" + addr + "'" + cfg_arg + ch_arg + "; exec bash\" &";
    std::system(cmd.c_str());
#endif
#endif
}
} // anonymous namespace

Renderer3D::Renderer3D(int width, int height, const char* title, bool skip_intro)
    : screen_width_(width), screen_height_(height), intro_active_(!skip_intro) {
#if defined(__EMSCRIPTEN__)
    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_VSYNC_HINT);
#else
    SetConfigFlags(FLAG_MSAA_4X_HINT | FLAG_WINDOW_RESIZABLE | FLAG_VSYNC_HINT);
#endif
    InitWindow(width, height, title);
    SetExitKey(KEY_NULL);
    SetTargetFPS(60);
    enable_dark_title_bar(GetWindowHandle());

    const char* app_dir = GetApplicationDirectory();
    std::string base_dir = app_dir ? std::string(app_dir) : std::string();
    std::vector<std::string> icon_candidates = {
        base_dir + "assets/swarmlab_icon.png",
        base_dir + "../assets/swarmlab_icon.png",
        base_dir + "../../assets/swarmlab_icon.png",
        "/assets/swarmlab_icon.png",
        "assets/swarmlab_icon.png",
        "../assets/swarmlab_icon.png",
        "simulator/assets/swarmlab_icon.png",
        "../../assets/swarmlab_icon.png"
    };
    for (const std::string& icon_path : icon_candidates) {
        if (FileExists(icon_path.c_str())) {
            Image icon = LoadImage(icon_path.c_str());
            if (icon.data != nullptr) {
                SetWindowIcon(icon);
                intro_logo_tex_ = LoadTextureFromImage(icon);
                if (intro_logo_tex_.id > 0) {
                    SetTextureFilter(intro_logo_tex_, TEXTURE_FILTER_BILINEAR);
                    intro_logo_loaded_ = true;
                }
                UnloadImage(icon);
            }
            break;
        }
    }

    for (const char* font_path : {
            "C:/Windows/Fonts/seguisb.ttf",
            "C:/Windows/Fonts/segoeui.ttf",
            "C:/Windows/Fonts/arial.ttf",
            "/assets/ui_medium.ttf",
            "assets/ui_medium.ttf",
            "../assets/ui_medium.ttf",
            "simulator/assets/ui_medium.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf",
            "/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf",
            "/System/Library/Fonts/Supplemental/Arial.ttf" }) {
        if (FileExists(font_path)) {
            g_ui_font = LoadFontEx(font_path, 64, nullptr, 0);
            if (g_ui_font.texture.id > 0) {
                SetTextureFilter(g_ui_font.texture, TEXTURE_FILTER_BILINEAR);
                g_has_ui_font = true;
            }
            break;
        }
    }

    camera_.position = Vector3{8.0f, 6.0f, 8.0f};
    camera_.target = Vector3{0.0f, 1.5f, 0.0f};
    camera_.up = Vector3{0.0f, 1.0f, 0.0f};
    camera_.fovy = 45.0f;
    camera_.projection = CAMERA_PERSPECTIVE;
}

Renderer3D::~Renderer3D() {
    if (g_has_ui_font) {
        UnloadFont(g_ui_font);
        g_has_ui_font = false;
    }
    if (intro_logo_loaded_) {
        UnloadTexture(intro_logo_tex_);
    }
    CloseWindow();
}

bool Renderer3D::should_close() const {
    return WindowShouldClose();
}

void Renderer3D::handle_mouse_input(Swarm& swarm, SimulationConfig& config) {
    Vector2 mp = GetMousePosition();
    Vector2 ui_mp = GetUIMousePosition();
    float ui_w = static_cast<float>(screen_width_) / g_ui_scale;
    float ui_h = static_cast<float>(screen_height_) / g_ui_scale;
    bool modal_open = config.display.show_settings_modal || config.display.show_replay_modal || show_save_csv_modal_;
    bool over_hil_bar = (ui_mp.x >= 10 && ui_mp.x <= 575 && ui_mp.y >= 52 && ui_mp.y <= 96);
    bool over_replay_bar = config.replay.active && (ui_mp.y > ui_h - 104);
    bool over_ui = modal_open || (ui_mp.x > ui_w - 365) || (ui_mp.y < 54) || (ui_mp.y > ui_h - 54) || over_hil_bar || over_replay_bar;

    if (!IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        drag_target_ = DragTarget::NONE;
        drag_drone_id_ = -1;
    }

    if (over_ui && drag_target_ == DragTarget::NONE) return;

    float hx = std::max(0.5f, swarm.arena().config().width * 0.5f - 0.35f);
    float hz = std::max(0.5f, swarm.arena().config().length * 0.5f - 0.35f);
    float max_y = std::max(0.6f, swarm.arena().config().height - 0.20f);

    bool is_leader_mode = (config.crossing_scenario.mode == ScenarioMode::INTERACTIVE_SWARM) &&
                          (config.flocking.formation_mode == FormationMode::ESCORT_RING ||
                           config.flocking.formation_mode == FormationMode::V_FORMATION);
    if (!is_leader_mode || IsKeyPressed(KEY_ESCAPE)) {
        config.display.pick_leader_mode = false;
    }

    if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) && !over_ui) {
        Ray ray = GetMouseRay(mp, camera_);

        // 1. Check 3D drag hit on any active Line Sweep endpoints, center, or line segment (skip when picking a leader)
        if (config.crossing_scenario.mode == ScenarioMode::INTERACTIVE_SWARM && !config.display.pick_leader_mode) {
            auto ray_segment_dist = [](const Ray& r, Vector3 a, Vector3 b, float& out_ray_t) -> float {
                Vector3 rd = r.direction;
                float rlen = std::sqrt(rd.x * rd.x + rd.y * rd.y + rd.z * rd.z);
                if (rlen < 1e-6f) { out_ray_t = 0.0f; return 1e9f; }
                rd.x /= rlen; rd.y /= rlen; rd.z /= rlen;

                Vector3 u{b.x - a.x, b.y - a.y, b.z - a.z};
                Vector3 w0{a.x - r.position.x, a.y - r.position.y, a.z - r.position.z};
                float aa = u.x * u.x + u.y * u.y + u.z * u.z;
                float bb = u.x * rd.x + u.y * rd.y + u.z * rd.z;
                float dd = u.x * w0.x + u.y * w0.y + u.z * w0.z;
                float ee = rd.x * w0.x + rd.y * w0.y + rd.z * w0.z;
                float denom = aa - bb * bb;
                float s = 0.0f;
                if (aa > 1e-6f) {
                    if (denom > 1e-6f) {
                        s = std::clamp((bb * ee - dd) / denom, 0.0f, 1.0f);
                    } else {
                        s = std::clamp(-dd / aa, 0.0f, 1.0f);
                    }
                }
                float t = std::max(0.0f, s * bb + ee);
                if (t == 0.0f && aa > 1e-6f) {
                    s = std::clamp(-dd / aa, 0.0f, 1.0f);
                }
                out_ray_t = t;
                Vector3 ps{a.x + s * u.x, a.y + s * u.y, a.z + s * u.z};
                Vector3 pr{r.position.x + t * rd.x, r.position.y + t * rd.y, r.position.z + t * rd.z};
                float dx_ = ps.x - pr.x, dy_ = ps.y - pr.y, dz_ = ps.z - pr.z;
                return std::sqrt(dx_ * dx_ + dy_ * dy_ + dz_ * dz_);
            };

            DragTarget best_line_target = DragTarget::NONE;
            int best_line_drone = -1;
            float best_line_y = 1.0f;
            float best_line_dist = 1e9f;

            for (const auto& lp : config.line_patrols) {
                if (!lp.active) continue;
                float rad = lp.angle_deg * (3.14159265f / 180.0f);
                float prad = lp.pitch_deg * (3.14159265f / 180.0f);
                float cos_p = std::cos(prad);
                float sin_p = std::sin(prad);
                float dx = std::sin(rad) * cos_p * lp.span_m;
                float dy = sin_p * lp.span_m;
                float dz = std::cos(rad) * cos_p * lp.span_m;
                float ly = std::clamp(lp.y, 0.30f, max_y);
                Vector3 p0{std::clamp(lp.x - dx, -hx, hx), std::clamp(ly - dy, 0.30f, max_y), std::clamp(lp.z - dz, -hz, hz)};
                Vector3 p1{std::clamp(lp.x + dx, -hx, hx), std::clamp(ly + dy, 0.30f, max_y), std::clamp(lp.z + dz, -hz, hz)};
                Vector3 pc{lp.x, ly, lp.z};

                RayCollision c0 = GetRayCollisionSphere(ray, p0, 0.20f);
                if (c0.hit && c0.distance < best_line_dist) {
                    best_line_dist = c0.distance;
                    best_line_target = DragTarget::LINE_P0;
                    best_line_drone = lp.drone_id;
                    best_line_y = ly;
                }
                RayCollision c1 = GetRayCollisionSphere(ray, p1, 0.20f);
                if (c1.hit && c1.distance < best_line_dist) {
                    best_line_dist = c1.distance;
                    best_line_target = DragTarget::LINE_P1;
                    best_line_drone = lp.drone_id;
                    best_line_y = ly;
                }
                RayCollision cc = GetRayCollisionSphere(ray, pc, 0.20f);
                if (cc.hit && cc.distance < best_line_dist) {
                    best_line_dist = cc.distance;
                    best_line_target = DragTarget::LINE_CENTER;
                    best_line_drone = lp.drone_id;
                    best_line_y = ly;
                }
                float seg_t = 0.0f;
                float seg_d = ray_segment_dist(ray, p0, p1, seg_t);
                if (seg_d < 0.16f && seg_t > 0.0f && seg_t < best_line_dist) {
                    best_line_dist = seg_t;
                    best_line_target = DragTarget::LINE_CENTER;
                    best_line_drone = lp.drone_id;
                    best_line_y = ly;
                }
            }

            if (best_line_target != DragTarget::NONE) {
                drag_target_ = best_line_target;
                drag_drone_id_ = best_line_drone;
                drag_plane_y_ = best_line_y;
                config.display.selected_drone_id = best_line_drone;
                return;
            }
        }

        // 2. Check 3D drag hit on Virtual Heavy Quad on Tripod (works alongside sliders!)
        if (config.virtual_obstacle.enabled) {
            Vector3 tp{config.virtual_obstacle.x, config.virtual_obstacle.y, config.virtual_obstacle.z};
            if (GetRayCollisionSphere(ray, tp, 0.30f).hit) {
                drag_target_ = DragTarget::TRIPOD;
                drag_plane_y_ = config.virtual_obstacle.y;
                return;
            }
        }

        // 3. Otherwise pick a drone or set manual 3D click waypoint
        float closest_dist = 1e9f;
        int hit_drone_id = -1;
        for (const auto& d : swarm.drones()) {
            float pick_radius = std::max(d.profile().collision_radius * 2.5f, 0.28f);
            RayCollision coll = GetRayCollisionSphere(ray, d.position(), pick_radius);
            if (coll.hit && coll.distance < closest_dist) {
                closest_dist = coll.distance;
                hit_drone_id = d.id();
            }
        }

        if (hit_drone_id != -1) {
            config.display.selected_drone_id = hit_drone_id;
            if (config.display.pick_leader_mode && is_leader_mode) {
                config.display.leader_drone_id = hit_drone_id;
                config.virtual_obstacle.is_leader = false;
                config.display.pick_leader_mode = false;
                config.state.export_status_msg = TextFormat("DRONE #%d IS NOW THE SWARM LEADER!", hit_drone_id);
                config.state.export_status_timer = 3.0f;
            }
        } else if (config.display.waypoint_mode == WaypointMode::MANUAL_CLICK &&
                   config.crossing_scenario.mode == ScenarioMode::INTERACTIVE_SWARM) {
            float plane_y = swarm.arena().config().height * 0.55f;
            if (std::abs(ray.direction.y) > 1e-4f) {
                float t = (plane_y - ray.position.y) / ray.direction.y;
                if (t > 0.0f) {
                    Vector3 hit = Vector3{
                        ray.position.x + ray.direction.x * t,
                        plane_y,
                        ray.position.z + ray.direction.z * t
                    };
                    swarm.set_manual_waypoint(Vec3{hit.x, hit.y, hit.z});
                }
            }
        }
    }

    // Active 3D drag update (horizontal XZ plane, or hold SHIFT to drag elevation Y!)
    if (drag_target_ != DragTarget::NONE && IsMouseButtonDown(MOUSE_BUTTON_LEFT)) {
        bool shift_held = IsKeyDown(KEY_LEFT_SHIFT) || IsKeyDown(KEY_RIGHT_SHIFT);
        Vector2 md = GetMouseDelta();
        Ray ray = GetMouseRay(mp, camera_);

        if (drag_target_ == DragTarget::TRIPOD) {
            if (shift_held) {
                config.virtual_obstacle.y = std::clamp(config.virtual_obstacle.y - md.y * 0.006f, 0.40f, 1.55f);
                drag_plane_y_ = config.virtual_obstacle.y;
            } else if (std::abs(ray.direction.y) > 1e-4f) {
                float t = (drag_plane_y_ - ray.position.y) / ray.direction.y;
                if (t > 0.0f) {
                    config.virtual_obstacle.x = std::clamp(ray.position.x + ray.direction.x * t, -hx, hx);
                    config.virtual_obstacle.z = std::clamp(ray.position.z + ray.direction.z * t, -hz, hz);
                }
            }
        } else {
            for (auto& lp : config.line_patrols) {
                if (lp.drone_id == drag_drone_id_ && lp.active) {
                    if (shift_held) {
                        lp.y = std::clamp(lp.y - md.y * 0.006f, 0.35f, max_y);
                        drag_plane_y_ = lp.y;
                    } else if (std::abs(ray.direction.y) > 1e-4f) {
                        float t = (drag_plane_y_ - ray.position.y) / ray.direction.y;
                        if (t > 0.0f) {
                            float wx = std::clamp(ray.position.x + ray.direction.x * t, -hx, hx);
                            float wz = std::clamp(ray.position.z + ray.direction.z * t, -hz, hz);
                            if (drag_target_ == DragTarget::LINE_CENTER) {
                                lp.x = wx;
                                lp.z = wz;
                            } else {
                                float vx = wx - lp.x;
                                float vz = wz - lp.z;
                                float dist = std::hypot(vx, vz);
                                if (dist > 0.15f) {
                                    lp.span_m = std::clamp(dist, 0.30f, 1.80f);
                                    float ang = std::atan2(vx, vz) * (180.0f / 3.14159265f);
                                    if (drag_target_ == DragTarget::LINE_P0) ang += 180.0f;
                                    while (ang < 0.0f) ang += 360.0f;
                                    while (ang >= 360.0f) ang -= 360.0f;
                                    lp.angle_deg = ang;
                                }
                            }
                        }
                    }
                    break;
                }
            }
        }
    }
}

void Renderer3D::update_camera(SimulationConfig& config, const Swarm& swarm) {
    screen_width_ = GetScreenWidth();
    screen_height_ = GetScreenHeight();

    if (intro_active_) {
        // Gentle cubic camera glide-in behind the splash dissolve
        float rev = std::clamp((intro_elapsed_ - 1.25f) / 1.25f, 0.0f, 1.0f);
        float ease = 1.0f - std::pow(1.0f - rev, 3.0f);
        float h = camera_angle_h_ + 0.45f * (1.0f - ease);
        float v = camera_angle_v_ + 0.14f * (1.0f - ease);
        float dist = camera_dist_ + 2.8f * (1.0f - ease);
        camera_target_ = Vector3{0.0f, (config.crossing_scenario.mode != ScenarioMode::INTERACTIVE_SWARM) ? 1.0f : swarm.arena().config().height * 0.5f, 0.0f};
        camera_.position.x = camera_target_.x + dist * std::cos(v) * std::sin(h);
        camera_.position.y = camera_target_.y + dist * std::sin(v);
        camera_.position.z = camera_target_.z + dist * std::cos(v) * std::cos(h);
        camera_.target = camera_target_;
        camera_.up = Vector3{0.0f, 1.0f, 0.0f};

        if (IsMouseButtonPressed(MOUSE_BUTTON_LEFT) || IsMouseButtonPressed(MOUSE_BUTTON_RIGHT) ||
            IsKeyPressed(KEY_SPACE) || IsKeyPressed(KEY_ENTER)) {
            if (intro_elapsed_ < 1.85f) {
                intro_elapsed_ = 1.85f;
            } else {
                intro_active_ = false;
            }
        }
        return;
    }

    if (config.replay.active && replay_player_.is_loaded()) {
        float prev_t = config.replay.current_time;
        if (config.replay.playing && config.replay.duration > 0.0f) {
            float step_dt = std::min(GetFrameTime(), 0.05f) * config.replay.playback_speed;
            config.replay.current_time += step_dt;
            if (config.replay.current_time > config.replay.duration) {
                config.replay.current_time = 0.0f;
                const_cast<Swarm&>(swarm).clear_particles();
            } else if (config.display.show_particles) {
                const_cast<Swarm&>(swarm).update_particles(step_dt);
            }
        }
        if (config.replay.current_time < prev_t) {
            const_cast<Swarm&>(swarm).clear_particles();
        }
        replay_player_.apply_at_time(config.replay.current_time, const_cast<Swarm&>(swarm), config);
    }

    if (config.display.show_settings_modal || config.display.show_replay_modal || show_save_csv_modal_) {
        return;
    }

    if (IsKeyPressed(KEY_B)) {
        config.bridge.enabled = !config.bridge.enabled;
        if (config.bridge.enabled) {
            launch_interactive_bridge_terminal();
            config.state.export_status_msg = "HIL UDP LIVE — BRIDGE TERMINAL LAUNCHED";
        } else {
            config.state.export_status_msg = "UDP HIL BRIDGE STOPPED";
        }
        config.state.export_status_timer = 3.0f;
    }
    if (IsKeyPressed(KEY_T)) {
        config.state.is_paused = false;
        config.bridge.hil_cmd = HILFlightCommand::FLY;
        config.bridge.hil_cmd_seq++;
        if (config.display.auto_record_on_launch && !config.state.is_recording_log) {
            start_csv_recording(config, swarm, "TAKE OFF + REC ON: ");
        } else {
            config.state.export_status_msg = "TAKE OFF: DRONES LAUNCHING";
            config.state.export_status_timer = 3.0f;
        }
    }
    if (IsKeyPressed(KEY_X)) {
        config.state.is_paused = false;
        config.bridge.hil_cmd = HILFlightCommand::LAND;
        config.bridge.hil_cmd_seq++;
        config.state.export_status_msg = "LAND: DRONES DESCENDING";
        config.state.export_status_timer = 3.0f;
    }
    if (IsKeyPressed(KEY_E)) {
        config.state.is_paused = false;
        config.bridge.hil_cmd = HILFlightCommand::ESTOP;
        config.bridge.hil_cmd_seq++;
        config.state.export_status_msg = "E-STOP: MOTORS CUT IMMEDIATELY!";
        config.state.export_status_timer = 4.0f;
    }
    if (IsKeyPressed(KEY_A)) {
        config.leader.is_anchored = !config.leader.is_anchored;
    }
    if (IsKeyPressed(KEY_H)) {
        config.display.waypoint_mode = WaypointMode::MANUAL_CLICK;
        const_cast<Swarm&>(swarm).set_manual_waypoint(Vec3{0.0f, swarm.arena().config().height * 0.55f, 0.0f});
    }
    if (IsKeyPressed(KEY_SPACE)) {
        config.state.is_paused = !config.state.is_paused;
        if (!config.state.is_paused && !config.bridge.enabled && config.display.auto_record_on_launch) {
            start_csv_recording(config, swarm, "AUTO-REC ON: ");
        }
    }
    if (IsKeyPressed(KEY_R)) {
        if (config.crossing_scenario.mode != ScenarioMode::INTERACTIVE_SWARM) {
            const_cast<Swarm&>(swarm).setup_crossing_pair(
                idx_to_type(config.crossing_scenario.leader_type_idx),
                idx_to_type(config.crossing_scenario.follower_type_idx),
                config
            );
        } else {
            const_cast<Swarm&>(swarm).reset(config);
        }
        config.state.active_downwash_incursions = 0;
        config.state.export_status_msg = "SIMULATION RESET";
        config.state.export_status_timer = 2.0f;
    }
    if (IsKeyPressed(KEY_W)) {
        config.display.show_wake_cones = !config.display.show_wake_cones;
    }
    if (IsKeyPressed(KEY_P)) {
        config.display.show_particles = !config.display.show_particles;
    }
    if (IsKeyPressed(KEY_C)) {
        config.display.show_safety_radii = !config.display.show_safety_radii;
    }
    if (IsKeyPressed(KEY_F11)) {
        config.display.show_hud = !config.display.show_hud;
        config.state.export_status_msg = config.display.show_hud ? "UI RESTORED" : "PRESENTATION MODE (F11 TO RESTORE UI)";
        config.state.export_status_timer = 2.0f;
    }
    if (IsKeyPressed(KEY_V)) {
        int next_c = (static_cast<int>(config.display.camera_preset) + 1) % 4;
        config.display.camera_preset = static_cast<CameraPreset>(next_c);
    }
    if (IsKeyPressed(KEY_G)) {
        config.state.gust_timer = 2.0f;
        config.state.gust_force_x = 1.6f;
        config.state.gust_force_z = 0.4f;
        config.state.export_status_msg = "WIND GUST TRIGGERED (1.6 N)";
        config.state.export_status_timer = 2.5f;
    }
    if (IsKeyPressed(KEY_O)) {
        config.obstacle.enabled = !config.obstacle.enabled;
        config.state.export_status_msg = config.obstacle.enabled ? "OBSTACLE PILLAR: ACTIVE" : "OBSTACLE PILLAR: DISABLED";
        config.state.export_status_timer = 2.5f;
    }
    if (IsKeyPressed(KEY_V)) {
        config.virtual_obstacle.enabled = !config.virtual_obstacle.enabled;
        config.state.export_status_msg = config.virtual_obstacle.enabled ? "VIRTUAL TITAN ON TRIPOD: ACTIVE" : "VIRTUAL TITAN ON TRIPOD: OFF";
        config.state.export_status_timer = 2.5f;
    }
    if (IsKeyPressed(KEY_K)) {
        if (config.arena.cage_preset == CagePreset::STANDARD_ROOM) {
            config.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
            config.arena.width = 4.6f;
            config.arena.length = 3.46f;
            config.arena.height = 1.9f;
            const_cast<Swarm&>(swarm).arena().set_config(config.arena);
            config.state.export_status_msg = "CAGE: INDOOR FLIGHT CAGE (4.6m x 3.46m x 1.9m)";
        } else {
            config.arena.cage_preset = CagePreset::STANDARD_ROOM;
            config.arena.width = 3.0f;
            config.arena.length = 3.0f;
            config.arena.height = 3.0f;
            const_cast<Swarm&>(swarm).arena().set_config(config.arena);
            config.state.export_status_msg = "CAGE: STANDARD 3x3x3 ROOM";
        }
        config.state.export_status_timer = 3.0f;
    }
    if (IsKeyPressed(KEY_LEFT_BRACKET)) {
        if (config.state.time_scale > 0.55f) config.state.time_scale = 0.5f;
        else if (config.state.time_scale > 0.28f) config.state.time_scale = 0.25f;
        config.state.export_status_msg = TextFormat("SPEED: %.2fx (SLOW MOTION)", config.state.time_scale);
        config.state.export_status_timer = 2.0f;
    }
    if (IsKeyPressed(KEY_RIGHT_BRACKET)) {
        if (config.state.time_scale < 0.45f) config.state.time_scale = 0.5f;
        else if (config.state.time_scale < 0.95f) config.state.time_scale = 1.0f;
        else if (config.state.time_scale < 1.95f) config.state.time_scale = 2.0f;
        config.state.export_status_msg = TextFormat("SPEED: %.2fx", config.state.time_scale);
        config.state.export_status_timer = 2.0f;
    }

    // Optional Keyboard Shortcuts (Keys 1-7 & L)
    if (IsKeyPressed(KEY_ONE)) {
        config.crossing_scenario.mode = ScenarioMode::INTERACTIVE_SWARM;
        config.flocking.aerodynamic_avoidance_weight = 0.0f;
        config.flocking.formation_mode = FormationMode::ESCORT_RING;
        config.display.ui_tab = 0;
        const_cast<Swarm&>(swarm).reset(config);
        config.state.export_status_msg = "CLOSE-PROXIMITY HAZARD (Avoidance OFF)";
        config.state.export_status_timer = 3.0f;
    }
    if (IsKeyPressed(KEY_TWO)) {
        config.crossing_scenario.mode = ScenarioMode::INTERACTIVE_SWARM;
        config.flocking.aerodynamic_avoidance_weight = 4.5f;
        config.flocking.formation_mode = FormationMode::ESCORT_RING;
        config.display.ui_tab = 0;
        const_cast<Swarm&>(swarm).reset(config);
        config.state.export_status_msg = "ACTIVE DOWNWASH AVOIDANCE";
        config.state.export_status_timer = 3.0f;
    }
    if (IsKeyPressed(KEY_THREE)) {
        config.crossing_scenario.mode = ScenarioMode::INTERACTIVE_SWARM;
        config.fleet.num_heavy_quad = 1;
        config.fleet.num_bolt = 1;
        config.fleet.num_crazyflie = 4;
        const_cast<Swarm&>(swarm).set_fleet_counts(1, 1, 4);
        config.flocking.aerodynamic_avoidance_weight = 4.5f;
        config.flocking.formation_mode = FormationMode::ESCORT_RING;
        config.display.ui_tab = 0;
        config.state.export_status_msg = "3-TIER HETEROGENEOUS FLEET";
        config.state.export_status_timer = 3.0f;
    }
    if (IsKeyPressed(KEY_FOUR)) {
        config.crossing_scenario.mode = ScenarioMode::INTERACTIVE_SWARM;
        config.flocking.formation_mode = FormationMode::V_FORMATION;
        config.display.ui_tab = 0;
        config.state.export_status_msg = "DYNAMIC V-FORMATION";
        config.state.export_status_timer = 3.0f;
    }
    if (IsKeyPressed(KEY_FIVE)) {
        config.crossing_scenario.mode = ScenarioMode::CROSSING_VERTICAL_CROSSING_1M;
        config.crossing_scenario.leader_altitude_m = 1.0f;
        config.crossing_scenario.leader_type_idx = 1;
        config.crossing_scenario.follower_type_idx = 0;
        config.crossing_scenario.delta_z_m = -0.20f;
        config.crossing_scenario.both_moving_cross = true;
        config.leader.is_anchored = false;
        config.display.show_particles = true;
        config.display.ui_tab = 0;
        const_cast<Swarm&>(swarm).setup_crossing_pair(
            idx_to_type(config.crossing_scenario.leader_type_idx),
            idx_to_type(config.crossing_scenario.follower_type_idx),
            config
        );
        config.state.export_status_msg = "SCENARIO A: 1M OVER/UNDER CROSSING (No Avoidance)";
        config.state.export_status_timer = 4.0f;
    }
    if (IsKeyPressed(KEY_SIX)) {
        config.crossing_scenario.mode = ScenarioMode::CROSSING_HORIZONTAL_PASS_1M;
        config.crossing_scenario.leader_altitude_m = 1.0f;
        config.crossing_scenario.leader_type_idx = 1;
        config.crossing_scenario.follower_type_idx = 0;
        config.crossing_scenario.delta_x_m = 0.20f;
        config.crossing_scenario.both_moving_cross = true;
        config.leader.is_anchored = false;
        config.display.show_particles = true;
        config.display.ui_tab = 0;
        const_cast<Swarm&>(swarm).setup_crossing_pair(
            idx_to_type(config.crossing_scenario.leader_type_idx),
            idx_to_type(config.crossing_scenario.follower_type_idx),
            config
        );
        config.state.export_status_msg = "SCENARIO B: 1M SIDE-BY-SIDE PASS (No Avoidance)";
        config.state.export_status_timer = 4.0f;
    }
    if (IsKeyPressed(KEY_SEVEN)) {
        config.crossing_scenario.mode = ScenarioMode::INTERACTIVE_SWARM;
        config.flocking.formation_mode = FormationMode::BONNEFOND_VAT;
        config.flocking.use_heterogeneous_avoidance = true;
        config.flocking.aerodynamic_avoidance_weight = 4.5f;
        config.fleet.num_heavy_quad = 1;
        config.fleet.num_bolt = 1;
        config.fleet.num_crazyflie = 3;
        config.display.ui_tab = 0;
        const_cast<Swarm&>(swarm).reset(config);
        config.state.export_status_msg = "BONNEFOND VAT + HETEROGENEOUS AVOIDANCE";
        config.state.export_status_timer = 3.5f;
    }
    if (IsKeyPressed(KEY_L)) {
        config.state.is_recording_log = !config.state.is_recording_log;
        if (config.state.is_recording_log) {
            config.state.active_log_filepath = make_timestamped_export_path("rec");
            const_cast<Swarm&>(swarm).append_timeseries_csv(config.state.active_log_filepath, true);
            const_cast<Swarm&>(swarm).append_timeseries_csv(config.state.active_log_filepath, false);
            config.state.export_status_msg = "REC ON: " + config.state.active_log_filepath;
        } else {
            if (!config.state.active_log_filepath.empty()) {
                const_cast<Swarm&>(swarm).append_timeseries_csv(config.state.active_log_filepath, false);
                pending_csv_path_ = config.state.active_log_filepath;
                csv_name_input_ = std::filesystem::path(pending_csv_path_).stem().string();
                show_save_csv_modal_ = true;
            }
            config.state.export_status_msg = "RECORDING STOPPED — NAME YOUR CSV";
        }
        config.state.export_status_timer = 3.0f;
    }

    handle_mouse_input(const_cast<Swarm&>(swarm), config);

    Vector2 ui_mp = GetUIMousePosition();
    float ui_w = static_cast<float>(screen_width_) / g_ui_scale;
    float ui_h = static_cast<float>(screen_height_) / g_ui_scale;
    Vector2 mouse_delta = GetMouseDelta();
    float wheel = GetMouseWheelMove();
    bool modal_open = config.display.show_settings_modal || config.display.show_replay_modal || show_save_csv_modal_;
    bool over_hil_bar = (ui_mp.x >= 10 && ui_mp.x <= 575 && ui_mp.y >= 52 && ui_mp.y <= 96);
    bool over_replay_bar = config.replay.active && (ui_mp.y > ui_h - 104);
    bool over_ui = modal_open || (ui_mp.x > ui_w - 365) || (ui_mp.y < 54) || (ui_mp.y > ui_h - 54) || over_hil_bar || over_replay_bar;

    // 1. FREE ORBIT CAMERA
    if (config.display.camera_preset == CameraPreset::FREE_ORBIT) {
        if (!over_ui && drag_target_ == DragTarget::NONE) {
            if (IsMouseButtonDown(MOUSE_BUTTON_LEFT) || IsMouseButtonDown(MOUSE_BUTTON_RIGHT)) {
                camera_angle_h_ -= mouse_delta.x * 0.005f;
                camera_angle_v_ += mouse_delta.y * 0.005f;
                camera_angle_v_ = std::clamp(camera_angle_v_, 0.05f, 1.50f);
            }
            camera_dist_ -= wheel * 0.8f;
            camera_dist_ = std::clamp(camera_dist_, 2.2f, 40.0f);
        }

        if (config.display.camera_orbit_auto) {
            camera_angle_h_ += 0.003f;
        }

        camera_target_ = Vector3{0.0f, (config.crossing_scenario.mode != ScenarioMode::INTERACTIVE_SWARM) ? 1.0f : swarm.arena().config().height * 0.5f, 0.0f};
        camera_.position.x = camera_target_.x + camera_dist_ * std::cos(camera_angle_v_) * std::sin(camera_angle_h_);
        camera_.position.y = camera_target_.y + camera_dist_ * std::sin(camera_angle_v_);
        camera_.position.z = camera_target_.z + camera_dist_ * std::cos(camera_angle_v_) * std::cos(camera_angle_h_);
        camera_.target = camera_target_;
        camera_.up = Vector3{0.0f, 1.0f, 0.0f};
    }
    // 2. TOP-DOWN ORTHOGRAPHIC / PLAN VIEW
    else if (config.display.camera_preset == CameraPreset::TOP_DOWN) {
        if (!over_ui) {
            camera_dist_ -= wheel * 0.8f;
            camera_dist_ = std::clamp(camera_dist_, 4.0f, 35.0f);
        }
        camera_.position = Vector3{0.0f, camera_dist_, 0.0001f};
        camera_.target = Vector3{0.0f, 0.0f, 0.0f};
        camera_.up = Vector3{0.0f, 0.0f, -1.0f};
    }
    // 3. CHASE CAMERA (SELECTED LEADER)
    else if (config.display.camera_preset == CameraPreset::CHASE_HEAVY_QUAD) {
        const Drone* leader = nullptr;
        int chase_id = (config.flocking.formation_mode == FormationMode::ESCORT_RING ||
                        config.flocking.formation_mode == FormationMode::V_FORMATION)
                           ? config.display.leader_drone_id
                           : config.display.selected_drone_id;
        for (const auto& d : swarm.drones()) {
            if (d.id() == chase_id) { leader = &d; break; }
        }
        if (!leader) {
            for (const auto& d : swarm.drones()) {
                if (d.type() == DroneType::HEAVY_QUAD) { leader = &d; break; }
            }
        }
        if (!leader && !swarm.drones().empty()) leader = &swarm.drones().front();

        if (leader) {
            Vec3 fwd = leader->velocity().normalized();
            if (fwd.length_sq() < 0.1f) fwd = Vec3{1.0f, 0.0f, 0.0f};

            float cam_back = (leader->type() == DroneType::HEAVY_QUAD) ? 2.4f : 1.3f;
            float cam_up = (leader->type() == DroneType::HEAVY_QUAD) ? 0.85f : 0.50f;
            Vec3 cam_pos = leader->position() - fwd * cam_back + Vec3{0.0f, cam_up, 0.0f};
            Vec3 cam_tgt = leader->position() + fwd * 1.5f;

            camera_.position.x += (cam_pos.x - camera_.position.x) * 0.15f;
            camera_.position.y += (cam_pos.y - camera_.position.y) * 0.15f;
            camera_.position.z += (cam_pos.z - camera_.position.z) * 0.15f;

            camera_.target.x += (cam_tgt.x - camera_.target.x) * 0.20f;
            camera_.target.y += (cam_tgt.y - camera_.target.y) * 0.20f;
            camera_.target.z += (cam_tgt.z - camera_.target.z) * 0.20f;
            camera_.up = Vector3{0.0f, 1.0f, 0.0f};
        }
    }
    // 4. CHASE CAMERA (CRAZYFLIE SCOUT)
    else if (config.display.camera_preset == CameraPreset::CHASE_SCOUT) {
        const Drone* scout = nullptr;
        for (const auto& d : swarm.drones()) {
            if (d.type() == DroneType::CRAZYFLIE) { scout = &d; break; }
        }

        if (scout) {
            Vec3 fwd = scout->velocity().normalized();
            if (fwd.length_sq() < 0.1f) fwd = Vec3{1.0f, 0.0f, 0.0f};

            Vec3 cam_pos = scout->position() - fwd * 0.9f + Vec3{0.0f, 0.35f, 0.0f};
            Vec3 cam_tgt = scout->position() + fwd * 1.2f;

            camera_.position.x += (cam_pos.x - camera_.position.x) * 0.20f;
            camera_.position.y += (cam_pos.y - camera_.position.y) * 0.20f;
            camera_.position.z += (cam_pos.z - camera_.position.z) * 0.20f;

            camera_.target.x += (cam_tgt.x - camera_.target.x) * 0.25f;
            camera_.target.y += (cam_tgt.y - camera_.target.y) * 0.25f;
            camera_.target.z += (cam_tgt.z - camera_.target.z) * 0.25f;
            camera_.up = Vector3{0.0f, 1.0f, 0.0f};
        }
    }

    if (config.state.export_status_timer > 0.0f) {
        config.state.export_status_timer -= GetFrameTime();
    }
}

void Renderer3D::draw_arena(const Arena& arena) {
    float w = arena.config().width;
    float l = arena.config().length;
    float h = arena.config().height;

    DrawGrid(static_cast<int>(std::max(w, l)) + 2, 1.0f);

    Vector3 center{0.0f, h * 0.5f, 0.0f};
    DrawCube(Vector3{0.0f, 0.01f, 0.0f}, w, 0.02f, l, Color{25, 30, 42, 130});
    DrawCubeWires(center, w, h, l, Color{45, 120, 220, 180});

    float x2 = w * 0.5f;
    float z2 = l * 0.5f;
    Color post_col{0, 210, 255, 230};
    DrawLine3D(Vector3{-x2, 0.0f, -z2}, Vector3{-x2, h, -z2}, post_col);
    DrawLine3D(Vector3{ x2, 0.0f, -z2}, Vector3{ x2, h, -z2}, post_col);
    DrawLine3D(Vector3{-x2, 0.0f,  z2}, Vector3{-x2, h,  z2}, post_col);
    DrawLine3D(Vector3{ x2, 0.0f,  z2}, Vector3{ x2, h,  z2}, post_col);

    DrawLine3D(Vector3{-x2, h, -z2}, Vector3{ x2, h, -z2}, post_col);
    DrawLine3D(Vector3{ x2, h, -z2}, Vector3{ x2, h,  z2}, post_col);
    DrawLine3D(Vector3{ x2, h,  z2}, Vector3{-x2, h,  z2}, post_col);
    DrawLine3D(Vector3{-x2, h,  z2}, Vector3{-x2, h, -z2}, post_col);
}

void Renderer3D::draw_safety_envelope(const Drone& drone, const SimulationConfig& config) {
    const auto& prof = drone.profile();
    Vector3 pos = drone.position();
    float kappa = std::clamp(config.flocking.envelope_scale, 0.00f, 2.00f);
    float w_ratio = std::clamp(config.flocking.aerodynamic_avoidance_weight / 4.5f, 0.0f, 2.5f);
    float eff_scale = (config.flocking.aerodynamic_avoidance_weight <= 0.01f) ? 0.0f : (kappa * (0.55f + 0.45f * w_ratio));

    // Inner Propeller Core (rendered against a CF neighbor for intuitive visual floor)
    float r_core_xy = std::max(0.16f, (prof.arm_length + prof.prop_radius) + 0.0685f + 0.04f);
    float z_core = std::min((drone.type() == DroneType::HEAVY_QUAD) ? 0.16f : 0.11f, pos.y);
    DrawCircle3D(pos, r_core_xy, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, Color{255, 75, 75, 110});

    float r_wake_xy   = config.flocking.use_heterogeneous_avoidance ? prof.avoid_radius_xy  : 0.32f;
    float z_wake_down = config.flocking.use_heterogeneous_avoidance ? prof.avoid_depth_down : 0.32f;
    float z_wake_up   = config.flocking.use_heterogeneous_avoidance ? prof.avoid_height_up  : 0.32f;

    float r_xy = r_core_xy + eff_scale * std::max(0.08f, (r_wake_xy * 1.35f) - r_core_xy);
    float z_down = std::min(z_core + eff_scale * std::max(0.08f, z_wake_down - z_core), pos.y);
    float z_up = z_core + eff_scale * std::max(0.05f, z_wake_up - z_core);

    Color env_col = (drone.type() == DroneType::HEAVY_QUAD) ? Color{255, 130, 40, 140} :
                    (drone.type() == DroneType::BOLT)  ? Color{50, 210, 255, 130} :
                                                         Color{110, 250, 140, 120};

    // Lateral wind-bubble ring, upper aspiration cap ring, and lower downwash avoidance boundary
    DrawCircle3D(pos, r_xy, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, env_col);
    DrawCircle3D(Vector3{pos.x, pos.y + z_up, pos.z}, r_xy * 0.85f, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, env_col);
    float r_bot = r_xy + z_down * prof.downwash_expansion_tan * eff_scale;
    DrawCircle3D(Vector3{pos.x, pos.y - z_down, pos.z}, r_bot, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, env_col);
}

void Renderer3D::draw_wake_cone(const Drone& drone, const Arena& arena, const SimulationConfig& config) {
    (void)arena;
    const auto& prof = drone.profile();
    if (prof.downwash_reach <= 0.0f) return;
    if (prof.hover_omega_rad_s > 1e-3f && drone.propeller_omega_rad_s() < prof.hover_omega_rad_s * 0.25f) return;

    float kappa = std::clamp(config.flocking.envelope_scale, 0.00f, 2.00f);
    float w_ratio = std::clamp(config.flocking.aerodynamic_avoidance_weight / 4.5f, 0.0f, 2.5f);
    float eff_scale = (config.flocking.aerodynamic_avoidance_weight <= 0.01f) ? 0.20f : (kappa * (0.55f + 0.45f * w_ratio));
    float r_core_xy = std::max(0.16f, (prof.arm_length + prof.prop_radius) + 0.0685f + 0.04f);
    float r_wake_xy = config.flocking.use_heterogeneous_avoidance ? prof.avoid_radius_xy : 0.32f;
    float r_rep_xy  = r_core_xy + eff_scale * std::max(0.08f, (r_wake_xy * 1.35f) - r_core_xy);
    float reach_scale = std::clamp(0.45f + 0.55f * eff_scale, 0.30f, 1.75f);
    float exp_tan = prof.downwash_expansion_tan * std::clamp(0.50f + 0.50f * eff_scale, 0.35f, 1.65f);

    Vector3 pos = drone.position();
    float reach = prof.downwash_reach * reach_scale;
    float r_top = std::max(prof.downwash_radius_top, r_rep_xy * 0.72f);

    float max_depth = std::min(reach, pos.y);
    float r_actual_bottom = r_top + max_depth * exp_tan;
    Vector3 bottom_pos = Vector3{pos.x, pos.y - max_depth, pos.z};

    Color base_col = (drone.type() == DroneType::HEAVY_QUAD) ? Color{240, 50, 50, 30} :
                     (drone.type() == DroneType::BOLT)  ? Color{40, 190, 255, 25} :
                                                          Color{100, 240, 140, 20};
    Color wire_col = (drone.type() == DroneType::HEAVY_QUAD) ? Color{255, 60, 60, 130} :
                     (drone.type() == DroneType::BOLT)  ? Color{50, 200, 255, 115} :
                                                          Color{100, 240, 140, 95};

    // Draw the 4 individual rotor slipstream tubes under the 4 propellers ("windmills")
    auto rotors = drone.visual_rotor_positions();
    float rotor_rad = prof.visual_radius * 0.72f;
    float merge_depth = std::min(max_depth, prof.visual_radius * 2.5f);
    for (int m = 0; m < 4; ++m) {
        Vector3 r_top_pos = rotors[m];
        Vector3 r_merge_pos{
            (r_top_pos.x + pos.x) * 0.5f,
            r_top_pos.y - merge_depth,
            (r_top_pos.z + pos.z) * 0.5f
        };
        DrawCircle3D(Vector3{r_top_pos.x, r_top_pos.y - 0.02f, r_top_pos.z}, rotor_rad, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, wire_col);
        DrawLine3D(r_top_pos, r_merge_pos, wire_col);
    }

    // raylib DrawCylinder grows +Y from its position: start at the cone bottom so the solid wake hangs below the drone
    DrawCylinder(bottom_pos, r_top, r_actual_bottom, max_depth, 16, base_col);

    int num_rings = 4;
    for (int i = 1; i <= num_rings; ++i) {
        float f = static_cast<float>(i) / static_cast<float>(num_rings);
        float ring_depth = f * max_depth;
        float r_ring = r_top + ring_depth * exp_tan;
        Vector3 ring_center = Vector3{pos.x, pos.y - ring_depth, pos.z};
        DrawCircle3D(ring_center, r_ring, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, wire_col);
    }

    for (int a = 0; a < 4; ++a) {
        float ang = a * (3.14159f * 0.5f) + 0.785398f;
        Vector3 p1 = rotors[a];
        Vector3 p2{pos.x + std::cos(ang) * r_actual_bottom, bottom_pos.y, pos.z + std::sin(ang) * r_actual_bottom};
        DrawLine3D(p1, p2, wire_col);
    }

    if (pos.y <= reach + 0.1f) {
        float blast_r = r_top + pos.y * exp_tan * 1.35f;
        float blast_pulse = 0.03f * std::sin(static_cast<float>(GetTime()) * 8.0f);
        Color blast_col = (drone.type() == DroneType::HEAVY_QUAD) ? Color{255, 70, 30, 85} : Color{50, 190, 255, 70};
        DrawCircle3D(Vector3{pos.x, 0.025f, pos.z}, blast_r + blast_pulse, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, blast_col);
    }
}

void Renderer3D::draw_drone(const Drone& drone, const SimulationConfig& config) {
    Vector3 pos = drone.position();
    const auto& prof = drone.profile();
    const auto& disp_cfg = config.display;

    float shadow_radius = prof.visual_radius * (1.0f + 0.3f * pos.y);
    Color shadow_col{10, 12, 18, static_cast<unsigned char>(std::clamp(180 - static_cast<int>(pos.y * 25), 30, 180))};
    DrawCircle3D(Vector3{pos.x, 0.02f, pos.z}, shadow_radius, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, shadow_col);

    if (disp_cfg.show_trajectories && drone.trail().size() > 1) {
        Color trail_col = (drone.type() == DroneType::HEAVY_QUAD) ? Color{255, 100, 30, 180} :
                          (drone.type() == DroneType::BOLT)  ? Color{50, 180, 255, 160} :
                                                               Color{100, 255, 120, 130};
        const auto& tr = drone.trail();
        for (size_t i = 0; i + 1 < tr.size(); ++i) {
            float alpha = static_cast<float>(i) / static_cast<float>(tr.size());
            Color seg_col = trail_col;
            seg_col.a = static_cast<unsigned char>(alpha * trail_col.a);
            DrawLine3D(tr[i], tr[i + 1], seg_col);
        }
    }

    Color body_col, arm_col, rotor_col, blade_col;
    if (drone.type() == DroneType::HEAVY_QUAD) {
        body_col = Color{35, 35, 42, 255};
        arm_col = Color{255, 110, 20, 255};
        rotor_col = Color{255, 150, 70, 185};
        blade_col = Color{240, 240, 245, 220};
    } else if (drone.type() == DroneType::BOLT) {
        body_col = Color{60, 70, 85, 255};
        arm_col = Color{0, 200, 240, 255};
        rotor_col = Color{90, 225, 255, 185};
        blade_col = Color{220, 245, 255, 220};
    } else {
        body_col = Color{30, 30, 30, 255};
        arm_col = Color{80, 240, 90, 255};
        rotor_col = Color{130, 255, 150, 185};
        blade_col = Color{220, 255, 225, 220};
    }

    if (drone.is_crashed()) {
        body_col = Color{90, 20, 20, 255};
        arm_col = Color{255, 45, 45, 255};
        rotor_col = Color{110, 40, 40, 140};
        blade_col = Color{180, 60, 60, 160};
        DrawSphereWires(pos, prof.visual_radius * 1.9f, 6, 6, Color{255, 35, 35, 235});
        float xr = prof.visual_radius * 1.7f;
        DrawLine3D(Vector3{pos.x - xr, pos.y + 0.03f, pos.z - xr}, Vector3{pos.x + xr, pos.y + 0.03f, pos.z + xr}, RED);
        DrawLine3D(Vector3{pos.x - xr, pos.y + 0.03f, pos.z + xr}, Vector3{pos.x + xr, pos.y + 0.03f, pos.z - xr}, RED);
    } else if (drone.is_in_wake()) {
        body_col = Color{255, 70, 30, 255};
        float pulse = 0.04f * std::sin(static_cast<float>(GetTime()) * 16.0f);
        DrawSphereWires(pos, prof.visual_radius * 2.0f + pulse, 8, 8, Color{255, 50, 40, 240});
        DrawCircle3D(pos, prof.visual_radius * 2.4f + pulse, Vector3{0, 1, 0}, 0.0f, Color{255, 80, 20, 200});
    }

    bool has_leader_role = (config.crossing_scenario.mode == ScenarioMode::INTERACTIVE_SWARM) &&
                           (config.flocking.formation_mode == FormationMode::ESCORT_RING ||
                            config.flocking.formation_mode == FormationMode::V_FORMATION) &&
                           !(config.virtual_obstacle.enabled && config.virtual_obstacle.is_leader);
    bool is_leader = has_leader_role && (drone.id() == disp_cfg.leader_drone_id);
    bool is_selected = (drone.id() == disp_cfg.selected_drone_id);
    if (is_leader) {
        Color ring_col = config.leader.is_anchored ? Color{255, 120, 30, 180} : Color{255, 215, 0, 160};
        Color ring2_col = config.leader.is_anchored ? Color{255, 160, 50, 230} : Color{255, 240, 80, 220};
        Color reticle_col = config.leader.is_anchored ? Color{255, 130, 40, 220} : Color{255, 215, 0, 210};

        DrawCircle3D(Vector3{pos.x, 0.03f, pos.z}, prof.visual_radius * 2.8f, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, ring_col);
        DrawCircle3D(Vector3{pos.x, 0.03f, pos.z}, prof.visual_radius * 1.6f, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, ring2_col);
        DrawCircle3D(Vector3{pos.x, pos.y - 0.03f, pos.z}, prof.visual_radius * 2.0f, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, reticle_col);
    }
    if (is_selected && !is_leader) {
        Color sel_col = Color{0, 225, 255, 190};
        Color sel2_col = Color{90, 240, 255, 235};
        DrawCircle3D(Vector3{pos.x, 0.03f, pos.z}, prof.visual_radius * 2.3f, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, sel_col);
        DrawCircle3D(Vector3{pos.x, pos.y - 0.03f, pos.z}, prof.visual_radius * 1.8f, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, sel2_col);
    }

    DrawSphere(pos, prof.visual_radius * 0.85f, body_col);

    // Draw the 4 arms and spinning propellers ("windmills") using the true 6-DOF orientation quaternion!
    auto rotors = drone.visual_rotor_positions();
    float rotor_rad = prof.visual_radius * 0.82f;
    float spin_rad = drone.rotor_angle() * 0.01745329f;

    for (int i = 0; i < 4; ++i) {
        Vector3 motor_pos = rotors[i];

        DrawLine3D(pos, motor_pos, arm_col);
        DrawSphere(motor_pos, prof.visual_radius * 0.26f, Color{22, 24, 30, 255});

        Vector3 prop_center{motor_pos.x, motor_pos.y + 0.015f, motor_pos.z};
        DrawCircle3D(prop_center, rotor_rad, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, rotor_col);

        float dir = (i % 2 == 0) ? 1.0f : -1.0f;
        float b_ang1 = spin_rad * dir + i * 0.785f;
        float b_ang2 = b_ang1 + 1.570796f;

        Vector3 b1_a{prop_center.x + std::cos(b_ang1) * rotor_rad * 0.92f, prop_center.y, prop_center.z + std::sin(b_ang1) * rotor_rad * 0.92f};
        Vector3 b1_b{prop_center.x - std::cos(b_ang1) * rotor_rad * 0.92f, prop_center.y, prop_center.z - std::sin(b_ang1) * rotor_rad * 0.92f};
        DrawLine3D(b1_a, b1_b, blade_col);

        Vector3 b2_a{prop_center.x + std::cos(b_ang2) * rotor_rad * 0.85f, prop_center.y, prop_center.z + std::sin(b_ang2) * rotor_rad * 0.85f};
        Vector3 b2_b{prop_center.x - std::cos(b_ang2) * rotor_rad * 0.85f, prop_center.y, prop_center.z - std::sin(b_ang2) * rotor_rad * 0.85f};
        DrawLine3D(b2_a, b2_b, rotor_col);
    }
}

void Renderer3D::draw_telemetry_graph(int x, int y, int w, int h, const Swarm& swarm, int graph_mode) {
    DrawRectangleRounded(Rectangle{static_cast<float>(x), static_cast<float>(y), static_cast<float>(w), static_cast<float>(h)}, 0.08f, 4, Color{18, 23, 33, 255});
    DrawRectangleRoundedLines(Rectangle{static_cast<float>(x), static_cast<float>(y), static_cast<float>(w), static_cast<float>(h)}, 0.08f, 4, 1.0f, Color{50, 68, 96, 200});

    const int margin_left = 32;
    const int margin_right = 8;
    const int margin_top = 18;
    const int margin_bottom = 16;

    int px = x + margin_left;
    int py = y + margin_top;
    int pw = w - margin_left - margin_right;
    int ph = h - margin_top - margin_bottom;

    DrawLine(px, py + ph, px + pw, py + ph, Color{55, 70, 95, 180});
    DrawUIText("-20s", px - 2, py + ph + 3, 9, Color{120, 140, 165, 200});
    DrawUIText("-10s", px + pw / 2 - 10, py + ph + 3, 9, Color{120, 140, 165, 200});
    DrawUIText("now", px + pw - 18, py + ph + 3, 9, Color{120, 140, 165, 200});

    if (graph_mode == 0) {
        const float max_spd = 6.0f;
        for (int v = 0; v <= 6; v += 2) {
            float gy = (py + ph) - (static_cast<float>(v) / max_spd) * ph;
            DrawLine(px, gy, px + pw, gy, Color{35, 46, 66, 160});
            DrawUIText(TextFormat("%d", v), x + 8, gy - 5, 9, Color{130, 155, 185, 220});
        }
        DrawUIText("m/s", x + 5, y + 4, 9, Color{0, 210, 255, 200});
        DrawUIText("Vel (m/s)", px, y + 4, 10, Color{0, 220, 255, 255});
        DrawUIText("Order Phi", px + 68, y + 4, 10, Color{255, 210, 70, 255});
        DrawUIText("Incursions", px + pw - 60, y + 4, 10, Color{255, 80, 80, 255});

        const auto& inc_hist = swarm.incursion_history();
        if (!inc_hist.empty()) {
            float dx = static_cast<float>(pw) / static_cast<float>(inc_hist.size());
            for (size_t i = 0; i < inc_hist.size(); ++i) {
                if (inc_hist[i] > 0) {
                    float bar_h = std::min(static_cast<float>(ph), inc_hist[i] * 11.0f);
                    DrawRectangle(px + i * dx, py + ph - bar_h, std::max(2.0f, dx), bar_h, Color{255, 60, 60, 160});
                }
            }
        }

        const auto& spd_hist = swarm.speed_history();
        if (spd_hist.size() >= 2) {
            float dx = static_cast<float>(pw) / static_cast<float>(spd_hist.size() - 1);
            for (size_t i = 0; i + 1 < spd_hist.size(); ++i) {
                float y1 = (py + ph) - std::clamp(spd_hist[i] / max_spd, 0.0f, 1.0f) * ph;
                float y2 = (py + ph) - std::clamp(spd_hist[i + 1] / max_spd, 0.0f, 1.0f) * ph;
                DrawLine(px + i * dx, y1, px + (i + 1) * dx, y2, Color{0, 220, 255, 240});
            }
            float last_y = (py + ph) - std::clamp(spd_hist.back() / max_spd, 0.0f, 1.0f) * ph;
            DrawCircle(px + pw, last_y, 2.8f, Color{0, 240, 255, 255});
        }

        const auto& pol_hist = swarm.polarization_history();
        if (pol_hist.size() >= 2) {
            float dx = static_cast<float>(pw) / static_cast<float>(pol_hist.size() - 1);
            for (size_t i = 0; i + 1 < pol_hist.size(); ++i) {
                float y1 = (py + ph) - std::clamp(pol_hist[i], 0.0f, 1.0f) * ph;
                float y2 = (py + ph) - std::clamp(pol_hist[i + 1], 0.0f, 1.0f) * ph;
                DrawLine(px + i * dx, y1, px + (i + 1) * dx, y2, Color{255, 210, 70, 220});
            }
            float last_py = (py + ph) - std::clamp(pol_hist.back(), 0.0f, 1.0f) * ph;
            DrawCircle(px + pw, last_py, 2.5f, Color{255, 220, 90, 255});
        }
    } else {
        const float max_dist = 2.5f;
        const float safe_thresh = 0.5f;

        for (float d = 0.0f; d <= 2.5f; d += 0.5f) {
            float gy = (py + ph) - (d / max_dist) * ph;
            Color line_col = (std::abs(d - safe_thresh) < 0.01f) ? Color{255, 100, 70, 180} : Color{35, 46, 66, 160};
            DrawLine(px, gy, px + pw, gy, line_col);

            if (std::abs(d - safe_thresh) < 0.01f) {
                DrawUIText("0.5", x + 5, gy - 5, 9, Color{255, 110, 80, 240});
                DrawUIText("0.5m REF", px + pw - 52, gy - 10, 8, Color{255, 110, 80, 200});
            } else if (d > 0.01f) {
                DrawUIText(TextFormat("%.1f", d), x + 5, gy - 5, 9, Color{130, 155, 185, 220});
            } else {
                DrawUIText("0m", x + 8, gy - 5, 9, Color{130, 155, 185, 220});
            }
        }
        DrawUIText("dist", x + 5, y + 4, 9, Color{100, 240, 140, 200});

        float cur_min = swarm.min_inter_drone_distance();
        Color title_col = (cur_min < safe_thresh) ? Color{255, 110, 70, 255} : Color{100, 240, 140, 255};
        const char* title_msg = (cur_min < safe_thresh) ? "Min 3D Separation (Close Interaction <0.5m)" : "Min 3D Inter-Drone Separation (m)";
        DrawUIText(title_msg, px, y + 4, 10, title_col);

        const auto& dist_hist = swarm.min_dist_history();
        if (dist_hist.size() >= 2) {
            float dx = static_cast<float>(pw) / static_cast<float>(dist_hist.size() - 1);
            for (size_t i = 0; i + 1 < dist_hist.size(); ++i) {
                float y1 = (py + ph) - std::clamp(dist_hist[i] / max_dist, 0.0f, 1.0f) * ph;
                float y2 = (py + ph) - std::clamp(dist_hist[i + 1] / max_dist, 0.0f, 1.0f) * ph;
                Color seg_col = (dist_hist[i + 1] < safe_thresh) ? Color{255, 95, 65, 240} : Color{80, 240, 140, 240};
                DrawLine(px + i * dx, y1, px + (i + 1) * dx, y2, seg_col);
            }
            float last_y = (py + ph) - std::clamp(dist_hist.back() / max_dist, 0.0f, 1.0f) * ph;
            Color dot_col = (dist_hist.back() < safe_thresh) ? Color{255, 80, 60, 255} : Color{80, 255, 140, 255};
            DrawCircle(px + pw, last_y, 2.8f, dot_col);
        }
    }
}

void Renderer3D::draw_top_transport_bar(SimulationConfig& config, Swarm& swarm) {
    float bar_h = 46.0f;
    DrawRectangle(0, 0, screen_width_, static_cast<int>(bar_h), Color{15, 20, 30, 248});
    DrawLine(0, static_cast<int>(bar_h), screen_width_, static_cast<int>(bar_h), Color{55, 78, 110, 220});

    float bx = 12.0f;
    float by = 8.0f;
    float bh = 30.0f;

    // 1. Playback & Speed Transport Controls (Left)
    const char* pause_lbl = config.state.is_paused ? "RESUME" : "PAUSE";
    Color pause_col = config.state.is_paused ? Color{35, 145, 70, 255} : Color{185, 85, 30, 255};
    if (DrawButton(Rectangle{bx, by, 78.0f, bh}, pause_lbl, pause_col, 12)) {
        config.state.is_paused = !config.state.is_paused;
        if (!config.state.is_paused && !config.bridge.enabled && config.display.auto_record_on_launch) {
            start_csv_recording(config, swarm, "AUTO-REC ON: ");
        }
    }
    bx += 84.0f;

    if (DrawButton(Rectangle{bx, by, 68.0f, bh}, "RESET", Color{50, 65, 90, 255}, 12)) {
        if (config.crossing_scenario.mode != ScenarioMode::INTERACTIVE_SWARM) {
            swarm.setup_crossing_pair(idx_to_type(config.crossing_scenario.leader_type_idx),
                                 idx_to_type(config.crossing_scenario.follower_type_idx), config);
        } else {
            swarm.reset(config);
        }
        config.state.export_status_msg = "SIMULATION RESET";
        config.state.export_status_timer = 2.0f;
    }
    bx += 78.0f;

    // Speed Segmented Pills
    float speeds[4] = {0.25f, 0.5f, 1.0f, 2.0f};
    const char* spd_lbls[4] = {"0.25x", "0.5x", "1.0x", "2.0x"};
    for (int i = 0; i < 4; ++i) {
        bool active_spd = (std::abs(config.state.time_scale - speeds[i]) < 0.05f);
        Color s_col = active_spd ? Color{0, 145, 215, 255} : Color{35, 44, 60, 255};
        if (DrawButton(Rectangle{bx, by + 2.0f, 44.0f, bh - 4.0f}, spd_lbls[i], s_col, 11)) {
            config.state.time_scale = speeds[i];
        }
        bx += 47.0f;
    }

    // 2. Center Workspace Mode Switchers + Replay / Settings Utilities
    bool is_lab_mode = (config.crossing_scenario.mode != ScenarioMode::INTERACTIVE_SWARM);
    float rx = static_cast<float>(screen_width_ - 355);
    float avail_c = std::max(250.0f, rx - 8.0f - (bx + 8.0f));
    float c_scale = std::min(1.0f, avail_c / 618.0f);
    float w_lab = 210.0f * c_scale;
    float w_swm = 210.0f * c_scale;
    float w_rpl = 92.0f * c_scale;
    float w_set = 84.0f * c_scale;
    float g1 = 6.0f * c_scale;
    float g2 = 10.0f * c_scale;
    float total_cw = w_lab + g1 + w_swm + g2 + w_rpl + g1 + w_set;
    float center_x = std::clamp((screen_width_ - 360) * 0.5f - total_cw * 0.5f, bx + 8.0f, std::max(bx + 8.0f, rx - 8.0f - total_cw));
    const char* lab_lbl = (w_lab >= 190.0f) ? "LAB EXPERIMENTS: SCEN A & B" : (w_lab >= 125.0f) ? "LAB: SCEN A & B" : "LAB TESTS";
    const char* swm_lbl = (w_swm >= 190.0f) ? "SWARM FLOCKING: VAT & ESCORT" : (w_swm >= 125.0f) ? "SWARM FLOCKING" : "SWARM";
    const char* rpl_lbl = (w_rpl >= 80.0f) ? "REPLAY CSV" : "REPLAY";
    const char* set_lbl = (w_set >= 72.0f) ? "SETTINGS" : "SETUP";

    Color lab_col = is_lab_mode ? Color{225, 95, 25, 255} : Color{38, 46, 64, 255};
    Color lab_bdr = is_lab_mode ? Color{255, 185, 80, 255} : Color{70, 85, 110, 160};
    if (DrawButton(Rectangle{center_x, by, w_lab, bh}, lab_lbl, lab_col, 11, lab_bdr)) {
        config.replay.active = false;
        if (!is_lab_mode) {
            config.crossing_scenario.mode = ScenarioMode::CROSSING_VERTICAL_CROSSING_1M;
            config.crossing_scenario.leader_altitude_m = 1.0f;
            config.crossing_scenario.delta_z_m = -0.20f;
            config.crossing_scenario.both_moving_cross = true;
            config.display.show_particles = true;
            swarm.setup_crossing_pair(idx_to_type(config.crossing_scenario.leader_type_idx),
                                 idx_to_type(config.crossing_scenario.follower_type_idx), config);
        }
        config.display.ui_tab = 0;
    }

    Color swm_col = !is_lab_mode ? Color{15, 145, 205, 255} : Color{38, 46, 64, 255};
    Color swm_bdr = !is_lab_mode ? Color{100, 225, 255, 255} : Color{70, 85, 110, 160};
    if (DrawButton(Rectangle{center_x + w_lab + g1, by, w_swm, bh}, swm_lbl, swm_col, 11, swm_bdr)) {
        config.replay.active = false;
        if (is_lab_mode) {
            config.crossing_scenario.mode = ScenarioMode::INTERACTIVE_SWARM;
            swarm.reset(config);
        }
        config.display.ui_tab = 0;
    }

    Color rpl_col = (config.replay.active || config.display.show_replay_modal) ? Color{145, 65, 215, 255} : Color{42, 52, 72, 255};
    if (DrawButton(Rectangle{center_x + w_lab + g1 + w_swm + g2, by, w_rpl, bh}, rpl_lbl, rpl_col, 11)) {
        config.display.show_replay_modal = !config.display.show_replay_modal;
        config.display.show_settings_modal = false;
        if (config.display.show_replay_modal) {
            if (config.state.is_recording_log) {
                config.state.is_recording_log = false;
                if (!config.state.active_log_filepath.empty()) {
                    swarm.append_timeseries_csv(config.state.active_log_filepath, false);
                }
            }
            const char* ad = GetApplicationDirectory();
            replay_files_ = FlightReplayPlayer::discover_csv_files(ad ? ad : "");
            replay_page_ = 0;
        }
    }

    Color set_col = config.display.show_settings_modal ? Color{0, 155, 215, 255} : Color{42, 52, 72, 255};
    if (DrawButton(Rectangle{center_x + w_lab + g1 + w_swm + g2 + w_rpl + g1, by, w_set, bh}, set_lbl, set_col, 11)) {
        config.display.show_settings_modal = !config.display.show_settings_modal;
        config.display.show_replay_modal = false;
    }

    // 3. Right Side Status & Recording Controls (aligned over the right inspector panel)
    const char* rec_lbl = config.state.is_recording_log ? "REC CSV: ON" : "REC 6-DOF CSV";
    Color rec_col = config.state.is_recording_log ? Color{210, 40, 40, 255} : Color{45, 58, 78, 255};
    if (DrawButton(Rectangle{rx, by, 112.0f, bh}, rec_lbl, rec_col, 11)) {
        if (!config.state.is_recording_log) {
            start_csv_recording(config, swarm, "REC ON: ");
        } else {
            config.state.is_recording_log = false;
            if (!config.state.active_log_filepath.empty()) {
                swarm.append_timeseries_csv(config.state.active_log_filepath, false);
                pending_csv_path_ = config.state.active_log_filepath;
                csv_name_input_ = std::filesystem::path(pending_csv_path_).stem().string();
                show_save_csv_modal_ = true;
            }
            config.state.export_status_msg = "RECORDING STOPPED — NAME YOUR CSV";
            config.state.export_status_timer = 4.0f;
        }
    }

    if (DrawButton(Rectangle{rx + 118.0f, by, 98.0f, bh}, "SNAPSHOT CSV", Color{40, 115, 70, 255}, 11)) {
        std::string snap_path = make_timestamped_export_path("snapshot");
        if (swarm.export_csv(snap_path)) {
            download_csv_in_browser(snap_path);
            config.state.export_status_msg = "Snapshot saved: " + snap_path;
            config.state.export_status_timer = 3.5f;
        }
    }

#if defined(__EMSCRIPTEN__)
    if (DrawButton(Rectangle{rx + 222.0f, by, 122.0f, bh}, "HIL: DESKTOP APP", Color{36, 48, 66, 255}, 10)) {
        config.state.export_status_msg = "CRAZYFLIE RADIO / LIGHTHOUSE HIL REQUIRES DESKTOP BUILD";
        config.state.export_status_timer = 3.5f;
    }
#else
    const char* br_lbl = config.bridge.enabled ? "Transfer: LIVE" : "Transfer: OFF";
    Color br_col = config.bridge.enabled ? Color{0, 165, 115, 255} : Color{45, 58, 78, 255};
    if (DrawButton(Rectangle{rx + 222.0f, by, 122.0f, bh}, br_lbl, br_col, 11)) {
        config.bridge.enabled = !config.bridge.enabled;
        if (config.bridge.enabled) {
            if (!config.bridge.hardware_synced) {
                launch_interactive_bridge_terminal();
                config.state.export_status_msg = "Transfer LIVE — BRIDGE TERMINAL LAUNCHED";
            } else {
                config.state.export_status_msg = "Transfer LIVE — CONNECTED TO ACTIVE BRIDGE";
            }
        } else {
            config.state.export_status_msg = "Transfer STOPPED";
        }
        config.state.export_status_timer = 3.0f;
    }
#endif
}

void Renderer3D::draw_hardware_flight_bar(SimulationConfig& config, Swarm& swarm) {
    float bx = 12.0f;
    float by = 54.0f;
    float bw = 556.0f;
    float bh = 38.0f;

    DrawRectangleRounded(Rectangle{bx, by, bw, bh}, 0.28f, 6, Color{15, 20, 30, 238});
    DrawRectangleRoundedLines(Rectangle{bx, by, bw, bh}, 0.28f, 6, 1.2f, Color{58, 82, 118, 210});

    bool is_flying  = (config.bridge.hil_cmd == HILFlightCommand::FLY);
    bool is_landing = (config.bridge.hil_cmd == HILFlightCommand::LAND);
    bool is_estop   = (config.bridge.hil_cmd == HILFlightCommand::ESTOP);

    const char* st_txt = is_estop   ? "E-STOP ACTIVE!" :
                         (is_flying && config.bridge.mirror_stream) ? "FLYING: MIRROR" :
                         is_flying  ? "FLEET: FLYING" :
                         config.bridge.hardware_synced ? TextFormat("SYNCED (%d OK)", config.bridge.synced_drone_count) :
                         is_landing ? "FLEET: LANDED" : "FLEET: GROUNDED";
    Color st_col = is_estop   ? Color{255, 70, 70, 255} :
                   is_flying  ? Color{90, 245, 145, 255} :
                   config.bridge.hardware_synced ? Color{0, 225, 255, 255} :
                   is_landing ? Color{255, 185, 70, 255} : Color{170, 190, 215, 240};
    DrawUIText(st_txt, static_cast<int>(bx + 12), static_cast<int>(by + 13), 11, st_col);

    Color to_col = is_flying ? Color{30, 175, 95, 255} : Color{35, 130, 75, 255};
    if (DrawButton(Rectangle{bx + 154.0f, by + 5.0f, 92.0f, 28.0f}, "TAKE OFF", to_col, 11)) {
        config.state.is_paused = false;
        config.bridge.hil_cmd = HILFlightCommand::FLY;
        config.bridge.hil_cmd_seq++;
        if (config.bridge.enabled && config.display.auto_record_on_launch && !config.state.is_recording_log) {
            start_csv_recording(config, swarm, "TAKE OFF + REC ON: ");
        } else {
            config.state.export_status_msg = "TAKE OFF: DRONES LAUNCHING";
            config.state.export_status_timer = 3.0f;
        }
    }

    Color ld_col = is_landing ? Color{215, 115, 35, 255} : Color{175, 85, 35, 255};
    if (DrawButton(Rectangle{bx + 252.0f, by + 5.0f, 78.0f, 28.0f}, "LAND", ld_col, 11)) {
        config.state.is_paused = false;
        config.bridge.hil_cmd = HILFlightCommand::LAND;
        config.bridge.hil_cmd_seq++;
        config.state.export_status_msg = "LAND: DRONES DESCENDING";
        config.state.export_status_timer = 3.0f;
    }

    Color es_col = is_estop ? Color{235, 35, 35, 255} : Color{165, 28, 32, 255};
    if (DrawButton(Rectangle{bx + 336.0f, by + 5.0f, 86.0f, 28.0f}, "E-STOP", es_col, 11, Color{255, 110, 110, 200})) {
        config.state.is_paused = false;
        config.bridge.hil_cmd = HILFlightCommand::ESTOP;
        config.bridge.hil_cmd_seq++;
        config.state.export_status_msg = "E-STOP: MOTORS CUT IMMEDIATELY!";
        config.state.export_status_timer = 4.0f;
    }

#if defined(__EMSCRIPTEN__)
    if (DrawButton(Rectangle{bx + 428.0f, by + 5.0f, 118.0f, 28.0f}, "HIL: DESKTOP ONLY", Color{34, 46, 64, 255}, 10, Color{85, 120, 165, 160})) {
        config.state.export_status_msg = "CRAZYFLIE RADIO / LIGHTHOUSE HIL REQUIRES DESKTOP BUILD";
        config.state.export_status_timer = 3.5f;
    }
#else
    if (DrawButton(Rectangle{bx + 428.0f, by + 5.0f, 118.0f, 28.0f}, "RESTART BRIDGE", Color{35, 92, 145, 255}, 10, Color{95, 185, 255, 200})) {
        config.bridge.enabled = true;
        config.bridge.hil_cmd = HILFlightCommand::GROUND;
        config.bridge.restart_requested = true;
        config.bridge.hardware_synced = false;
        config.bridge.synced_drone_count = 0;
        swarm.clear_hardware_ground_poses();
        launch_interactive_bridge_terminal();
        config.state.export_status_msg = "BRIDGE RESTARTING — EDIT FLEET (add / rem) IN TERMINAL";
        config.state.export_status_timer = 4.0f;
    }
#endif
}

void Renderer3D::draw_preflight_checklist(const SimulationConfig& config, const Swarm& swarm) {
    float dt = std::min(GetFrameTime(), 0.1f);
    bool show_context = (config.bridge.hil_cmd != HILFlightCommand::FLY);

    struct CheckItem {
        std::string text;
        bool critical;
    };
    std::vector<CheckItem> items;

    if (show_context) {
        const auto& drones = swarm.drones();
        bool any_hw = false;
        for (const auto& d : drones) {
            if (!swarm.hardware_label_for(d.id()).empty()) {
                any_hw = true;
                break;
            }
        }

        if (any_hw) {
            for (const auto& d : drones) {
                std::string lbl = swarm.hardware_label_for(d.id());
                if (lbl.empty()) continue;
                float vb = swarm.hardware_vbat_for(d.id());
                bool lh_ok = swarm.hardware_lh_ok_for(d.id());

                // 1. Battery check (resting < 3.65V risks sagging below 3.00V forced-landing threshold)
                if (vb > 0.5f && vb < 3.45f) {
                    items.push_back({TextFormat("CRITICAL BATTERY #%d (%s): %.2fV - SWAP NOW", d.id(), lbl.c_str(), vb), true});
                } else if (vb > 0.5f && vb < 3.70f) {
                    items.push_back({TextFormat("Low battery #%d (%s): %.2fV (<3.70V risks force-land)", d.id(), lbl.c_str(), vb), false});
                }

                // 2. Lighthouse lock check (bridge blocks blind takeoff)
                if (!lh_ok) {
                    items.push_back({TextFormat("No Lighthouse lock on #%d (%s) - place in cage view", d.id(), lbl.c_str()), true});
                }

                // 3. Outer geofence check (bridge auto-lands at |x|>2.25 or |y_lh|>1.68)
                Vec3 p = swarm.has_hardware_real_pose(d.id()) ? swarm.hardware_real_pose_for(d.id()) : d.position();
                if (lh_ok && (std::abs(p.x) > 1.95f || std::abs(p.z) > 1.45f)) {
                    items.push_back({TextFormat("#%d (%s) near cage edge - move toward center", d.id(), lbl.c_str()), true});
                }

                // 4. Too close to Virtual/Real HEAVY_QUAD Tripod
                if (config.virtual_obstacle.enabled && lh_ok) {
                    float d_tr = std::hypot(p.x - config.virtual_obstacle.x, p.z - config.virtual_obstacle.z);
                    if (d_tr < 0.62f) {
                        items.push_back({TextFormat("Move #%d (%s) away from Titan Tripod (%.2fm)", d.id(), lbl.c_str(), d_tr), false});
                    }
                }
            }

            // 5. Pairwise floor spacing check (prevents prop-wash flips on takeoff)
            for (size_t i = 0; i < drones.size(); ++i) {
                if (swarm.hardware_label_for(drones[i].id()).empty() || !swarm.hardware_lh_ok_for(drones[i].id())) continue;
                Vec3 pi = swarm.has_hardware_real_pose(drones[i].id()) ? swarm.hardware_real_pose_for(drones[i].id()) : drones[i].position();
                for (size_t j = i + 1; j < drones.size(); ++j) {
                    if (swarm.hardware_label_for(drones[j].id()).empty() || !swarm.hardware_lh_ok_for(drones[j].id())) continue;
                    Vec3 pj = swarm.has_hardware_real_pose(drones[j].id()) ? swarm.hardware_real_pose_for(drones[j].id()) : drones[j].position();
                    float min_sep = (drones[i].type() == DroneType::BOLT || drones[j].type() == DroneType::BOLT) ? 0.52f : 0.36f;
                    float d_xy = std::hypot(pi.x - pj.x, pi.z - pj.z);
                    if (d_xy < min_sep) {
                        items.push_back({TextFormat("Separate #%d (%s) & #%d (%s) on floor (%.2fm < %.2fm)",
                                                    drones[i].id(), swarm.hardware_label_for(drones[i].id()).c_str(),
                                                    drones[j].id(), swarm.hardware_label_for(drones[j].id()).c_str(),
                                                    d_xy, min_sep), false});
                    }
                }
            }
        }
    }

    bool has_issues = !items.empty();
    if (has_issues) {
        checklist_had_issues_ = true;
        checklist_clear_timer_ = 0.0f;
        checklist_anim_alpha_ = std::min(1.0f, checklist_anim_alpha_ + dt * 5.0f);
    } else if (checklist_had_issues_ && show_context) {
        checklist_clear_timer_ += dt;
        if (checklist_clear_timer_ < 1.35f) {
            checklist_anim_alpha_ = std::min(1.0f, checklist_anim_alpha_ + dt * 6.0f);
        } else {
            checklist_anim_alpha_ = std::max(0.0f, checklist_anim_alpha_ - dt * 3.2f);
            if (checklist_anim_alpha_ <= 0.001f) {
                checklist_had_issues_ = false;
                checklist_clear_timer_ = 0.0f;
            }
        }
    } else {
        checklist_anim_alpha_ = std::max(0.0f, checklist_anim_alpha_ - dt * 4.5f);
        if (checklist_anim_alpha_ <= 0.001f) checklist_had_issues_ = false;
    }

    if (checklist_anim_alpha_ <= 0.01f) return;

    float ease = checklist_anim_alpha_ * checklist_anim_alpha_ * (3.0f - 2.0f * checklist_anim_alpha_);
    unsigned char a_bg = static_cast<unsigned char>(235.0f * ease);
    unsigned char a_fg = static_cast<unsigned char>(255.0f * ease);
    float slide_y = (1.0f - ease) * -18.0f;

    float cx = 12.0f;
    float cy = 98.0f + slide_y;
    float cw = 395.0f;

    if (!has_issues) {
        // Celebration "ALL CLEAR" banner before sliding away
        float ch = 36.0f;
        DrawRectangleRounded(Rectangle{cx, cy, cw, ch}, 0.22f, 6, Color{16, 62, 40, a_bg});
        DrawRectangleRoundedLines(Rectangle{cx, cy, cw, ch}, 0.22f, 6, 1.4f, Color{70, 245, 145, a_fg});
        DrawUIText("[OK] ALL PRE-FLIGHT CHECKS PASSED — READY FOR TAKEOFF!", static_cast<int>(cx + 14), static_cast<int>(cy + 12), 11, Color{150, 255, 195, a_fg});
        return;
    }

    int max_show = std::min(static_cast<int>(items.size()), 7);
    float ch = 30.0f + static_cast<float>(max_show) * 20.0f + 8.0f;
    DrawRectangleRounded(Rectangle{cx, cy, cw, ch}, 0.14f, 6, Color{24, 18, 26, a_bg});
    DrawRectangleRoundedLines(Rectangle{cx, cy, cw, ch}, 0.14f, 6, 1.3f, Color{245, 130, 45, a_fg});

    DrawUIText(TextFormat("PRE-FLIGHT TO-DO LIST (%d ISSUE%s)", static_cast<int>(items.size()), items.size() == 1 ? "" : "S"),
               static_cast<int>(cx + 12), static_cast<int>(cy + 8), 11, Color{255, 190, 65, a_fg});
    DrawLine(static_cast<int>(cx + 10), static_cast<int>(cy + 24), static_cast<int>(cx + cw - 10), static_cast<int>(cy + 24), Color{120, 65, 45, a_bg});

    float iy = cy + 30.0f;
    for (int k = 0; k < max_show; ++k) {
        Color box_col = items[k].critical ? Color{245, 65, 65, a_fg} : Color{245, 175, 45, a_fg};
        Color txt_col = items[k].critical ? Color{255, 195, 195, a_fg} : Color{255, 230, 175, a_fg};
        DrawRectangleLines(static_cast<int>(cx + 12), static_cast<int>(iy + 2), 10, 10, box_col);
        DrawUIText(items[k].text.c_str(), static_cast<int>(cx + 28), static_cast<int>(iy + 1), 10, txt_col);
        iy += 20.0f;
    }
}

void Renderer3D::draw_bottom_viewport_dock(SimulationConfig& config, Swarm& swarm) {
    (void)swarm;
    int viewport_w = screen_width_ - 360;
    float dock_w = std::min(static_cast<float>(viewport_w - 20), 1040.0f);
    float dock_h = 38.0f;
    float dock_x = (viewport_w - dock_w) * 0.5f;
    float dock_y = static_cast<float>(screen_height_) - dock_h - 10.0f;

    DrawRectangleRounded(Rectangle{dock_x, dock_y, dock_w, dock_h}, 0.35f, 6, Color{15, 20, 30, 238});
    DrawRectangleRoundedLines(Rectangle{dock_x, dock_y, dock_w, dock_h}, 0.35f, 6, 1.2f, Color{58, 82, 118, 210});

    int num_btns = 9;
    float pad = 5.0f;
    float btn_w = (dock_w - pad * (num_btns + 1)) / static_cast<float>(num_btns);
    float btn_h = dock_h - 10.0f;
    float bx = dock_x + pad;
    float by = dock_y + 5.0f;

    // 1. Camera Preset
    const char* cam_lbl = (config.display.camera_preset == CameraPreset::FREE_ORBIT) ? "CAM: ORBIT" :
                          (config.display.camera_preset == CameraPreset::TOP_DOWN)   ? "CAM: TOP-DOWN" :
                          (config.display.camera_preset == CameraPreset::CHASE_HEAVY_QUAD)? "CAM: CHASE 0" : "CAM: CHASE CF";
    if (DrawButton(Rectangle{bx, by, btn_w, btn_h}, cam_lbl, Color{35, 78, 105, 255}, 10)) {
        int next_c = (static_cast<int>(config.display.camera_preset) + 1) % 4;
        config.display.camera_preset = static_cast<CameraPreset>(next_c);
    }
    bx += btn_w + pad;

    // 2. 4-Rotor Wind Particles
    if (DrawButton(Rectangle{bx, by, btn_w, btn_h},
                   config.display.show_particles ? "ROTOR WIND: ON" : "ROTOR WIND: OFF",
                   config.display.show_particles ? Color{0, 155, 215, 255} : Color{42, 50, 66, 255}, 10)) {
        config.display.show_particles = !config.display.show_particles;
    }
    bx += btn_w + pad;

    // 3. Wake Cones
    if (DrawButton(Rectangle{bx, by, btn_w, btn_h},
                   config.display.show_wake_cones ? "WAKE CONES: ON" : "WAKE CONES: OFF",
                   config.display.show_wake_cones ? Color{185, 55, 45, 255} : Color{42, 50, 66, 255}, 10)) {
        config.display.show_wake_cones = !config.display.show_wake_cones;
    }
    bx += btn_w + pad;

    // 4. Motion Trails
    if (DrawButton(Rectangle{bx, by, btn_w, btn_h},
                   config.display.show_trajectories ? "TRAILS: ON" : "TRAILS: OFF",
                   config.display.show_trajectories ? Color{40, 125, 185, 255} : Color{42, 50, 66, 255}, 10)) {
        config.display.show_trajectories = !config.display.show_trajectories;
    }
    bx += btn_w + pad;

    // 5. Safety / Avoidance Envelopes
    if (DrawButton(Rectangle{bx, by, btn_w, btn_h},
                   config.display.show_safety_radii ? "ENVELOPES: ON" : "ENVELOPES: OFF",
                   config.display.show_safety_radii ? Color{40, 145, 95, 255} : Color{42, 50, 66, 255}, 10)) {
        config.display.show_safety_radii = !config.display.show_safety_radii;
    }
    bx += btn_w + pad;

    // 6. Digital Twin Overlay Toggle
    if (DrawButton(Rectangle{bx, by, btn_w, btn_h},
                   config.display.show_twin_overlay ? "TWIN: ON" : "TWIN: OFF",
                   config.display.show_twin_overlay ? Color{155, 55, 175, 255} : Color{42, 50, 66, 255}, 10)) {
        config.display.show_twin_overlay = !config.display.show_twin_overlay;
    }
    bx += btn_w + pad;

    // 7. Obstacle Pillar
    if (DrawButton(Rectangle{bx, by, btn_w, btn_h},
                   config.obstacle.enabled ? "PILLAR: ON" : "PILLAR: OFF",
                   config.obstacle.enabled ? Color{155, 95, 30, 255} : Color{42, 50, 66, 255}, 10)) {
        config.obstacle.enabled = !config.obstacle.enabled;
    }
    bx += btn_w + pad;

    // 8. Virtual Heavy Quad on Tripod Obstacle
    if (DrawButton(Rectangle{bx, by, btn_w, btn_h},
                   config.virtual_obstacle.enabled ? "TITAN TRIPOD: ON" : "TITAN TRIPOD: OFF",
                   config.virtual_obstacle.enabled ? Color{205, 105, 25, 255} : Color{42, 50, 66, 255}, 10)) {
        config.virtual_obstacle.enabled = !config.virtual_obstacle.enabled;
        config.state.export_status_msg = config.virtual_obstacle.enabled ? "VIRTUAL TITAN ON TRIPOD: ACTIVE" : "VIRTUAL TITAN ON TRIPOD: OFF";
        config.state.export_status_timer = 2.5f;
    }
    bx += btn_w + pad;

    // 9. Wind Gust Trigger
    if (DrawButton(Rectangle{bx, by, btn_w, btn_h},
                   (config.state.gust_timer > 0.0f) ? "GUST ACTIVE!" : "WIND GUST (1.6N)",
                   (config.state.gust_timer > 0.0f) ? Color{0, 185, 235, 255} : Color{55, 68, 92, 255}, 10)) {
        config.state.gust_timer = 2.0f;
        config.state.gust_force_x = 1.6f;
        config.state.gust_force_z = 0.4f;
    }
}

void Renderer3D::draw_drone_inspector_card(int x, int y, int w, int h, SimulationConfig& config, const Swarm& swarm) {
    DrawRectangleRounded(Rectangle{static_cast<float>(x), static_cast<float>(y), static_cast<float>(w), static_cast<float>(h)},
                         0.06f, 4, Color{20, 27, 40, 255});
    DrawRectangleRoundedLines(Rectangle{static_cast<float>(x), static_cast<float>(y), static_cast<float>(w), static_cast<float>(h)},
                              0.06f, 4, 1.2f, Color{65, 95, 135, 220});

    const auto& drones = swarm.drones();
    if (drones.empty()) {
        DrawUIText("No active drones in arena.", x + 12, y + 14, 12, Color{160, 175, 195, 255});
        return;
    }

    int sel_idx = 0;
    for (size_t i = 0; i < drones.size(); ++i) {
        if (drones[i].id() == config.display.selected_drone_id) {
            sel_idx = static_cast<int>(i);
            break;
        }
    }
    config.display.selected_drone_id = drones[sel_idx].id();
    const Drone& d = drones[sel_idx];
    const auto& prof = d.profile();

    // Header Row with Prev / Next buttons
    DrawUIText("6-DOF DRONE INSPECTOR (Click Drone)", x + 10, y + 8, 11, Color{255, 195, 50, 255});
    if (DrawButton(Rectangle{static_cast<float>(x + w - 64), static_cast<float>(y + 5), 25.0f, 19.0f}, "<", Color{45, 58, 80, 255}, 11)) {
        int prev_i = (sel_idx - 1 + static_cast<int>(drones.size())) % static_cast<int>(drones.size());
        config.display.selected_drone_id = drones[prev_i].id();
    }
    if (DrawButton(Rectangle{static_cast<float>(x + w - 34), static_cast<float>(y + 5), 25.0f, 19.0f}, ">", Color{45, 58, 80, 255}, 11)) {
        int next_i = (sel_idx + 1) % static_cast<int>(drones.size());
        config.display.selected_drone_id = drones[next_i].id();
    }

    int iy = y + 28;
    const char* t_name = (d.type() == DroneType::HEAVY_QUAD) ? "Titan (2.0kg, 18cm props)" :
                         (d.type() == DroneType::BOLT)  ? "Crazyflie Bolt (350g, 7.5cm props)" :
                                                          "Crazyflie 2.1 (27g, 4.5cm props)";
    Color badge_col = (d.type() == DroneType::HEAVY_QUAD) ? Color{255, 130, 50, 255} :
                      (d.type() == DroneType::BOLT)  ? Color{50, 210, 255, 255} :
                                                       Color{110, 250, 140, 255};
    DrawUIText(TextFormat("Drone #%d: %s", d.id(), t_name), x + 10, iy, 12, badge_col);
    iy += 17;

    DrawUIText(TextFormat("URDF: %s | Ixx=%.2e", prof.urdf_file, prof.ixx), x + 10, iy, 9, Color{150, 170, 195, 230});
    iy += 16;

    // Position & Trajectory Deviation
    float dev_cm = d.position().distance_to(d.reference_position()) * 100.0f;
    DrawUIText(TextFormat("Pos (X,Y,Z): (%+.2f, %+.2f, %.2f) m | Dev: %.1f cm",
                        d.position().x, d.position().z, d.position().y, dev_cm),
             x + 10, iy, 11, Color{220, 230, 245, 255});
    iy += 16;

    // Quaternion & Euler Roll/Pitch
    const Quat& q = d.orientation();
    Vec3 eul = d.euler_deg();
    DrawUIText(TextFormat("Quat q: [%.2f, %+.2f, %+.2f, %+.2f] | R:%+.1f P:%+.1f deg",
                        q.w, q.x, q.y, q.z, eul.x, eul.y),
             x + 10, iy, 11, Color{190, 225, 255, 255});
    iy += 16;

    // Propeller Speed omega_p, Induced Velocity v_0, and Local Wind |W|
    float wind_spd = d.local_wind_velocity().length();
    Color w_col = d.is_in_wake() ? Color{255, 95, 75, 255} : Color{110, 245, 160, 255};
    DrawUIText(TextFormat("%.0f RPM (%.0f rad/s) | v0: %.1f | W: %.2f m/s",
                        d.propeller_rpm(), d.propeller_omega_rad_s(), d.induced_velocity_v0(), wind_spd),
             x + 10, iy, 10, w_col);
    iy += 16;

    std::string hw_lbl = swarm.hardware_label_for(d.id());
    if (!hw_lbl.empty()) {
        bool lh_ok = swarm.hardware_lh_ok_for(d.id());
        float vbat = swarm.hardware_vbat_for(d.id());
        Color bat_col = (vbat >= 3.60f) ? Color{90, 245, 160, 255} :
                        (vbat >= 3.25f) ? Color{255, 195, 65, 255} : Color{255, 85, 85, 255};
        if (!lh_ok) bat_col = Color{255, 175, 60, 255};
        DrawUIText(TextFormat("Real: %s | %s | Bat: %.2fV", hw_lbl.c_str(), lh_ok ? "LH OK" : "NO LH", vbat),
                 x + 10, iy, 11, bat_col);
        if (config.bridge.hil_cmd == HILFlightCommand::FLY) {
            if (DrawButton(Rectangle{static_cast<float>(x + w - 104), static_cast<float>(iy - 4), 94.0f, 20.0f},
                           TextFormat("LAND %s", hw_lbl.c_str()), Color{195, 95, 30, 255}, 10)) {
                config.bridge.land_single_hw_label = hw_lbl;
                config.bridge.land_single_seq++;
                config.state.export_status_msg = "SINGLE LAND: LANDING ONLY " + hw_lbl;
                config.state.export_status_timer = 4.0f;
            }
        }
    } else {
        DrawUIText("Hardware: Virtual Only (unpaired)", x + 10, iy, 10, Color{135, 150, 175, 220});
    }
}

void Renderer3D::draw_ui_panel(SimulationConfig& config, Swarm& swarm) {
    int panel_w = 350;
    int panel_x = screen_width_ - panel_w - 8;
    int panel_y = 54;
    int panel_h = screen_height_ - 62;

    DrawRectangleRounded(Rectangle{static_cast<float>(panel_x), static_cast<float>(panel_y), static_cast<float>(panel_w), static_cast<float>(panel_h)},
                         0.03f, 4, Color{15, 20, 30, 244});
    DrawRectangleRoundedLines(Rectangle{static_cast<float>(panel_x), static_cast<float>(panel_y), static_cast<float>(panel_w), static_cast<float>(panel_h)},
                              0.03f, 4, 1.0f, Color{58, 80, 112, 195});

    int cx = panel_x + 14;
    int cy = panel_y + 10;
    int inner_w = panel_w - 28;
    int sl_w = inner_w - 72;

    // 1. TOP 3-TAB NAVIGATION BAR INSIDE RIGHT PANEL:
    //    [ 1. SCENARIO ]   [ 2. ARENA & FLEET ]   [ 3. TELEMETRY ]
    float tab_w = (inner_w - 10.0f) / 3.0f;
    const char* tab_names[3] = {"1. SCENARIO", "2. ARENA & FLEET", "3. TELEMETRY"};
    for (int t = 0; t < 3; ++t) {
        bool active = (config.display.ui_tab == t);
        Color t_col = active ? Color{0, 150, 220, 255} : Color{34, 42, 58, 255};
        Color t_bdr = active ? Color{110, 225, 255, 255} : Color{60, 75, 100, 140};
        Rectangle trec{cx + t * (tab_w + 5.0f), static_cast<float>(cy), tab_w, 28.0f};
        if (DrawButton(trec, tab_names[t], t_col, 11, t_bdr)) {
            config.display.ui_tab = t;
        }
    }
    cy += 36;
    DrawLine(cx, cy, cx + inner_w, cy, Color{50, 68, 95, 180});
    cy += 10;

    int insp_h = 138;
    int insp_y = panel_y + panel_h - insp_h - 10;
    int content_top = cy;
    int content_h = std::max(60, insp_y - content_top - 6);
    static float s_panel_scroll[3] = {0.0f, 0.0f, 0.0f};
    static float s_panel_content_h[3] = {0.0f, 0.0f, 0.0f};
    int tab_idx = std::clamp(config.display.ui_tab, 0, 2);
    float max_scroll = std::max(0.0f, s_panel_content_h[tab_idx] - static_cast<float>(content_h));
    if (!g_modal_block_input) {
        Vector2 um = GetUIMousePosition();
        if (um.x >= static_cast<float>(panel_x) && um.x <= static_cast<float>(panel_x + panel_w) &&
            um.y >= static_cast<float>(content_top) && um.y <= static_cast<float>(insp_y)) {
            float wheel = GetMouseWheelMove();
            if (std::abs(wheel) > 1e-4f) {
                s_panel_scroll[tab_idx] -= wheel * 34.0f;
            }
        }
    }
    s_panel_scroll[tab_idx] = std::clamp(s_panel_scroll[tab_idx], 0.0f, max_scroll);
    int content_start_cy = content_top - static_cast<int>(std::round(s_panel_scroll[tab_idx]));
    cy = content_start_cy;

    // Clip scrollable tab body cleanly above the pinned 6-DOF Drone Inspector card
    g_ui_clip_active = true;
    g_ui_clip_rec = Rectangle{static_cast<float>(panel_x), static_cast<float>(content_top),
                              static_cast<float>(panel_w), static_cast<float>(content_h)};
    BeginScissorMode(static_cast<int>(std::floor(panel_x * g_ui_scale)),
                     static_cast<int>(std::floor(content_top * g_ui_scale)),
                     static_cast<int>(std::ceil(panel_w * g_ui_scale)),
                     static_cast<int>(std::ceil(content_h * g_ui_scale)));

    // =========================================================================
    // TAB 0: SCENARIO CONTROLS (Contextual to Lab Experiments vs Swarm Flocking)
    // =========================================================================
    if (config.display.ui_tab == 0) {
        if (config.crossing_scenario.mode != ScenarioMode::INTERACTIVE_SWARM) {
            // WORKSPACE A: CLOSE-PROXIMITY LAB EXPERIMENTS (SCENARIO A & B)
            DrawUIText("CLOSE-PROXIMITY WIND TESTS (1.0m)", cx, cy, 13, Color{255, 190, 50, 255});
            cy += 17;
            DrawUIText("Zero avoidance: drones fly straight reference paths", cx, cy, 11, Color{175, 198, 225, 240});
            cy += 13;
            DrawUIText("so you can observe their real physical wind reaction.", cx, cy, 11, Color{175, 198, 225, 240});
            cy += 18;

            // Scenario A vs Scenario B Switcher Cards
            bool is_scen_a = (config.crossing_scenario.mode == ScenarioMode::CROSSING_VERTICAL_CROSSING_1M);
            float half_w = (inner_w - 6.0f) * 0.5f;
            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_w, 30.0f},
                           "SCENARIO A: OVER / UNDER",
                           is_scen_a ? Color{225, 95, 25, 255} : Color{38, 46, 64, 255}, 11)) {
                config.crossing_scenario.mode = ScenarioMode::CROSSING_VERTICAL_CROSSING_1M;
                config.crossing_scenario.leader_altitude_m = 1.0f;
                config.crossing_scenario.delta_z_m = -0.20f;
                swarm.setup_crossing_pair(idx_to_type(config.crossing_scenario.leader_type_idx),
                                     idx_to_type(config.crossing_scenario.follower_type_idx), config);
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + half_w + 6.0f, static_cast<float>(cy), half_w, 30.0f},
                           "SCENARIO B: SIDE-BY-SIDE",
                           !is_scen_a ? Color{225, 95, 25, 255} : Color{38, 46, 64, 255}, 11)) {
                config.crossing_scenario.mode = ScenarioMode::CROSSING_HORIZONTAL_PASS_1M;
                config.crossing_scenario.leader_altitude_m = 1.0f;
                config.crossing_scenario.delta_x_m = 0.20f;
                swarm.setup_crossing_pair(idx_to_type(config.crossing_scenario.leader_type_idx),
                                     idx_to_type(config.crossing_scenario.follower_type_idx), config);
            }
            cy += 38;

            // Drone Pair Selection (2x2 clean grid)
            DrawUIText("1. SELECT INTERACTING DRONE PAIR:", cx, cy, 11, Color{110, 215, 255, 255});
            cy += 16;

            int l_idx = config.crossing_scenario.leader_type_idx;
            int f_idx = config.crossing_scenario.follower_type_idx;
            bool p_cf_cf   = (l_idx == 0 && f_idx == 0);
            bool p_bolt_cf = (l_idx == 1 && f_idx == 0);
            bool p_dio_cf  = (l_idx == 2 && f_idx == 0);
            bool p_dio_blt = (l_idx == 2 && f_idx == 1);

            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_w, 25.0f},
                           "CF (27g) vs CF (27g)", p_cf_cf ? Color{40, 155, 85, 255} : Color{40, 48, 66, 255}, 11)) {
                config.crossing_scenario.leader_type_idx = 0;
                config.crossing_scenario.follower_type_idx = 0;
                swarm.setup_crossing_pair(DroneType::CRAZYFLIE, DroneType::CRAZYFLIE, config);
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + half_w + 6.0f, static_cast<float>(cy), half_w, 25.0f},
                           "Bolt (350g) vs CF (27g)", p_bolt_cf ? Color{0, 155, 215, 255} : Color{40, 48, 66, 255}, 11)) {
                config.crossing_scenario.leader_type_idx = 1;
                config.crossing_scenario.follower_type_idx = 0;
                swarm.setup_crossing_pair(DroneType::BOLT, DroneType::CRAZYFLIE, config);
            }
            cy += 29;

            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_w, 25.0f},
                           "Titan (2kg) vs CF (27g)", p_dio_cf ? Color{215, 90, 30, 255} : Color{40, 48, 66, 255}, 11)) {
                config.crossing_scenario.leader_type_idx = 2;
                config.crossing_scenario.follower_type_idx = 0;
                swarm.setup_crossing_pair(DroneType::HEAVY_QUAD, DroneType::CRAZYFLIE, config);
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + half_w + 6.0f, static_cast<float>(cy), half_w, 25.0f},
                           "Titan (2kg) vs Bolt", p_dio_blt ? Color{155, 75, 190, 255} : Color{40, 48, 66, 255}, 11)) {
                config.crossing_scenario.leader_type_idx = 2;
                config.crossing_scenario.follower_type_idx = 1;
                swarm.setup_crossing_pair(DroneType::HEAVY_QUAD, DroneType::BOLT, config);
            }
            cy += 33;

            // Trajectory Crossing Mode
            DrawUIText("2. FLIGHT CROSSING PROTOCOL:", cx, cy, 11, Color{110, 215, 255, 255});
            cy += 16;
            bool both_mov = config.crossing_scenario.both_moving_cross;
            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_w, 25.0f},
                           "Both Crossing (Opposite)", both_mov ? Color{130, 60, 175, 255} : Color{40, 48, 66, 255}, 11)) {
                config.crossing_scenario.both_moving_cross = true;
                swarm.setup_crossing_pair(idx_to_type(config.crossing_scenario.leader_type_idx),
                                     idx_to_type(config.crossing_scenario.follower_type_idx), config);
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + half_w + 6.0f, static_cast<float>(cy), half_w, 25.0f},
                           "1 Hover + 1 Sweeping", !both_mov ? Color{130, 60, 175, 255} : Color{40, 48, 66, 255}, 11)) {
                config.crossing_scenario.both_moving_cross = false;
                swarm.setup_crossing_pair(idx_to_type(config.crossing_scenario.leader_type_idx),
                                     idx_to_type(config.crossing_scenario.follower_type_idx), config);
            }
            cy += 33;

            // Closeness Sliders & 1-Click Presets
            DrawUIText("3. PROXIMITY SEPARATION & SPEED:", cx, cy, 11, Color{110, 215, 255, 255});
            cy += 16;

            float third_w = (inner_w - 10.0f) / 3.0f;
            if (is_scen_a) {
                DrawSlider(cx, cy, sl_w, 9, "Vertical Offset dz (-Under / +Over)", &config.crossing_scenario.delta_z_m, -0.65f, 0.40f, "%+.2fm");
                cy += 33;
                if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), third_w, 23.0f}, "Under -20cm", Color{40, 95, 150, 255}, 11)) {
                    config.crossing_scenario.delta_z_m = -0.20f;
                }
                if (DrawButton(Rectangle{static_cast<float>(cx) + third_w + 5.0f, static_cast<float>(cy), third_w, 23.0f}, "Over +15cm", Color{40, 130, 95, 255}, 11)) {
                    config.crossing_scenario.delta_z_m = 0.15f;
                }
                if (DrawButton(Rectangle{static_cast<float>(cx) + 2.0f * (third_w + 5.0f), static_cast<float>(cy), third_w, 23.0f}, "Suction +9cm", Color{180, 50, 45, 255}, 11)) {
                    config.crossing_scenario.delta_z_m = 0.09f;
                }
                cy += 30;
            } else {
                DrawSlider(cx, cy, sl_w, 9, "Lateral Separation dx (meters)", &config.crossing_scenario.delta_x_m, 0.12f, 0.70f, "%.2fm");
                cy += 33;
                if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), third_w, 23.0f}, "Close 16cm", Color{180, 50, 45, 255}, 11)) {
                    config.crossing_scenario.delta_x_m = 0.16f;
                }
                if (DrawButton(Rectangle{static_cast<float>(cx) + third_w + 5.0f, static_cast<float>(cy), third_w, 23.0f}, "Mid 22cm", Color{185, 115, 35, 255}, 11)) {
                    config.crossing_scenario.delta_x_m = 0.22f;
                }
                if (DrawButton(Rectangle{static_cast<float>(cx) + 2.0f * (third_w + 5.0f), static_cast<float>(cy), third_w, 23.0f}, "Safe 40cm", Color{40, 130, 95, 255}, 11)) {
                    config.crossing_scenario.delta_x_m = 0.40f;
                }
                cy += 30;
            }

            DrawSlider(cx, cy, sl_w, 9, "Crossing Speed (m/s)", &config.crossing_scenario.sweep_speed_mps, 0.15f, 0.80f, "%.2fm/s");
            cy += 36;

            // Live Physical Disturbance Readout Box
            DrawRectangleRounded(Rectangle{static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(inner_w), 72.0f},
                                 0.08f, 4, Color{22, 30, 44, 255});
            DrawRectangleRoundedLines(Rectangle{static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(inner_w), 72.0f},
                                      0.08f, 4, 1.0f, Color{70, 100, 140, 200});
            DrawUIText("LIVE CLOSE-PROXIMITY REACTION:", cx + 10, cy + 7, 11, Color{255, 205, 60, 255});
            if (swarm.drones().size() >= 2) {
                const Drone& d0 = swarm.drones()[0];
                const Drone& d1 = swarm.drones()[1];
                float sep_3d = d0.position().distance_to(d1.position());
                float dev1_cm = d1.position().distance_to(d1.reference_position()) * 100.0f;
                Vec3 eul1 = d1.euler_deg();
                float tilt1 = std::sqrt(eul1.x * eul1.x + eul1.y * eul1.y);
                float wind1 = d1.local_wind_velocity().length();

                DrawUIText(TextFormat("3D Separation: %.2f m | Follower Dev: %.1f cm", sep_3d, dev1_cm),
                         cx + 10, cy + 26, 11, (dev1_cm > 10.0f) ? Color{255, 105, 85, 255} : Color{210, 235, 255, 255});
                DrawUIText(TextFormat("Follower Attitude Tilt: %.1f deg | Wind |W|: %.2f m/s", tilt1, wind1),
                         cx + 10, cy + 46, 11, (wind1 > 0.8f) ? Color{255, 165, 70, 255} : Color{120, 240, 160, 255});
            }
        } else {
            // WORKSPACE B: MULTI-DRONE SWARM FLOCKING & HETEROGENEOUS AVOIDANCE
            DrawUIText("MULTI-DRONE SWARM FLOCKING", cx, cy, 13, Color{80, 225, 255, 255});
            cy += 17;

            // One-Click Jury Demo Presets
            float p3_w = (inner_w - 8.0f) / 3.0f;
            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), p3_w, 21.0f},
                           "Tripod Escort", Color{165, 88, 25, 255}, 10)) {
                config.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
                config.arena.width = 4.6f; config.arena.length = 3.46f; config.arena.height = 1.9f;
                swarm.arena().set_config(config.arena);
                config.virtual_obstacle.enabled = true;
                config.virtual_obstacle.is_leader = true;
                config.virtual_obstacle.motors_on = true;
                config.virtual_obstacle.x = 0.0f; config.virtual_obstacle.y = 1.00f; config.virtual_obstacle.z = 0.0f;
                config.line_patrols.clear();
                config.flocking.formation_mode = FormationMode::ESCORT_RING;
                config.flocking.use_heterogeneous_avoidance = true;
                config.flocking.aerodynamic_avoidance_weight = 4.5f;
                config.flocking.envelope_scale = 1.30f;
                config.state.export_status_msg = "PRESET: TRIPOD TITAN LEADER + SAFE ESCORT RING";
                config.state.export_status_timer = 3.0f;
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + p3_w + 4.0f, static_cast<float>(cy), p3_w, 21.0f},
                           "Cross-Lines", Color{25, 115, 155, 255}, 10)) {
                config.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
                config.arena.width = 4.6f; config.arena.length = 3.46f; config.arena.height = 1.9f;
                swarm.arena().set_config(config.arena);
                config.virtual_obstacle.enabled = true;
                config.virtual_obstacle.is_leader = false;
                config.virtual_obstacle.motors_on = true;
                config.flocking.use_heterogeneous_avoidance = true;
                config.flocking.aerodynamic_avoidance_weight = 4.5f;
                config.line_patrols.clear();
                const float angs[3] = {0.0f, 90.0f, 45.0f};
                const float alts[3] = {1.10f, 0.85f, 1.30f};
                for (size_t k = 0; k < swarm.drones().size() && k < 3; ++k) {
                    DroneLinePatrol lp;
                    lp.drone_id = swarm.drones()[k].id();
                    lp.active = true;
                    lp.x = (k == 0) ? 0.65f : ((k == 1) ? 0.0f : -0.65f);
                    lp.z = (k == 1) ? 0.55f : 0.0f;
                    lp.y = alts[k];
                    lp.angle_deg = angs[k];
                    lp.span_m = 1.05f;
                    lp.speed_mps = 0.30f;
                    config.line_patrols.push_back(lp);
                }
                config.state.export_status_msg = "PRESET: CROSSING 3D LINES AROUND TRIPOD";
                config.state.export_status_timer = 3.0f;
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + 2.0f * (p3_w + 4.0f), static_cast<float>(cy), p3_w, 21.0f},
                           "VAT Swarm", Color{105, 50, 155, 255}, 10)) {
                config.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
                config.arena.width = 4.6f; config.arena.length = 3.46f; config.arena.height = 1.9f;
                swarm.arena().set_config(config.arena);
                config.virtual_obstacle.is_leader = false;
                config.line_patrols.clear();
                config.flocking.formation_mode = FormationMode::BONNEFOND_VAT;
                config.flocking.use_heterogeneous_avoidance = true;
                config.flocking.aerodynamic_avoidance_weight = 4.5f;
                config.flocking.envelope_scale = 1.00f;
                config.display.waypoint_mode = WaypointMode::FIGURE_8;
                config.state.export_status_msg = "PRESET: AUTO-SPACING VAT SWARM (FIGURE-8)";
                config.state.export_status_timer = 3.0f;
            }
            cy += 24;

            float half_m_w = (inner_w - 6.0f) * 0.5f;
            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_m_w, 20.0f},
                           "Save Mission JSON", Color{36, 82, 118, 255}, 10)) {
                std::string mp_path = MissionManager::default_mission_path();
                if (MissionManager::save_mission(config, mp_path)) {
                    config.state.export_status_msg = "MISSION SAVED: " + mp_path;
                    config.state.export_status_timer = 3.5f;
                }
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + half_m_w + 6.0f, static_cast<float>(cy), half_m_w, 20.0f},
                           "Load Mission JSON", Color{42, 92, 72, 255}, 10)) {
                std::string mp_path = MissionManager::default_mission_path();
                if (MissionManager::load_mission(config, mp_path)) {
                    swarm.arena().set_config(config.arena);
                    config.state.export_status_msg = "MISSION LOADED: " + mp_path;
                    config.state.export_status_timer = 3.5f;
                } else {
                    config.state.export_status_msg = "NO SAVED MISSION FOUND YET";
                    config.state.export_status_timer = 3.0f;
                }
            }
            cy += 24;

            DrawUIText("1. FLIGHT FORMATION MODE:", cx, cy, 11, Color{255, 195, 50, 255});
            cy += 16;

            float half_w = (inner_w - 6.0f) * 0.5f;
            auto fm = config.flocking.formation_mode;

            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_w, 28.0f},
                           "Auto-Spacing Swarm (VAT)", fm == FormationMode::BONNEFOND_VAT ? Color{125, 55, 175, 255} : Color{38, 46, 64, 255}, 11)) {
                config.flocking.formation_mode = FormationMode::BONNEFOND_VAT;
                config.leader.is_anchored = false;
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + half_w + 6.0f, static_cast<float>(cy), half_w, 28.0f},
                           "Circle Around Leader", fm == FormationMode::ESCORT_RING ? Color{210, 130, 20, 255} : Color{38, 46, 64, 255}, 11)) {
                config.flocking.formation_mode = FormationMode::ESCORT_RING;
            }
            cy += 33;

            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_w, 28.0f},
                           "V-Shape Behind Leader", fm == FormationMode::V_FORMATION ? Color{0, 150, 215, 255} : Color{38, 46, 64, 255}, 11)) {
                config.flocking.formation_mode = FormationMode::V_FORMATION;
                config.leader.is_anchored = false;
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + half_w + 6.0f, static_cast<float>(cy), half_w, 28.0f},
                           "Loose Group (No Slots)", fm == FormationMode::FREE_FLOCKING ? Color{35, 155, 115, 255} : Color{38, 46, 64, 255}, 11)) {
                config.flocking.formation_mode = FormationMode::FREE_FLOCKING;
                config.leader.is_anchored = false;
            }
            cy += 31;

            const char* mode_desc = (fm == FormationMode::BONNEFOND_VAT) ? "Drones self-organize & dodge downwash automatically" :
                                    (fm == FormationMode::ESCORT_RING)   ? "Followers orbit in a ring around the leader drone" :
                                    (fm == FormationMode::V_FORMATION)   ? "Followers line up in a V-shape behind the leader" :
                                                                           "All drones fly together as a loose group to target";
            DrawUIText(mode_desc, cx + 2, cy, 10, Color{155, 205, 245, 235});
            cy += 18;

            // Section 2: Wake Avoidance Policy
            DrawUIText("2. WIND AVOIDANCE MODE:", cx, cy, 11, Color{255, 195, 50, 255});
            cy += 16;

            bool av_off   = (config.flocking.aerodynamic_avoidance_weight <= 0.05f);
            bool av_het   = (!av_off && config.flocking.use_heterogeneous_avoidance);
            bool av_homo  = (!av_off && !config.flocking.use_heterogeneous_avoidance);

            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(inner_w), 26.0f},
                           "Smart Wind Shield (Sized per Drone Type)",
                           av_het ? Color{30, 145, 85, 255} : Color{38, 46, 64, 255}, 11)) {
                config.flocking.aerodynamic_avoidance_weight = 4.5f;
                config.flocking.use_heterogeneous_avoidance = true;
            }
            cy += 30;

            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_w, 25.0f},
                           "Simple Sphere (Same Size)",
                           av_homo ? Color{180, 120, 30, 255} : Color{38, 46, 64, 255}, 11)) {
                config.flocking.aerodynamic_avoidance_weight = 4.5f;
                config.flocking.use_heterogeneous_avoidance = false;
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + half_w + 6.0f, static_cast<float>(cy), half_w, 25.0f},
                           "Avoidance OFF (Crash Test)",
                           av_off ? Color{185, 45, 45, 255} : Color{38, 46, 64, 255}, 11)) {
                config.flocking.aerodynamic_avoidance_weight = 0.0f;
            }
            cy += 32;

            DrawSlider(cx, cy, sl_w, 9, "Wake Avoidance Gain Weight", &config.flocking.aerodynamic_avoidance_weight, 0.0f, 8.0f, "%.1f");
            cy += 33;

            DrawSlider(cx, cy, sl_w, 9, "Wind Bubble Scale (0x Core <-> 1.5x Safe)", &config.flocking.envelope_scale, 0.00f, 1.50f, "%.2fx");
            cy += 32;

            float third_env_w = (inner_w - 10.0f) / 3.0f;
            bool is_tight = (config.flocking.envelope_scale <= 0.65f);
            bool is_cal   = (config.flocking.envelope_scale > 0.65f && config.flocking.envelope_scale < 1.15f);
            bool is_safe  = (config.flocking.envelope_scale >= 1.15f);
            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), third_env_w, 23.0f},
                           "Core 0.25x", is_tight ? Color{195, 85, 35, 255} : Color{38, 46, 64, 255}, 11)) {
                config.flocking.envelope_scale = 0.25f;
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + third_env_w + 5.0f, static_cast<float>(cy), third_env_w, 23.0f},
                           "Calib 1.00x", is_cal ? Color{35, 145, 85, 255} : Color{38, 46, 64, 255}, 11)) {
                config.flocking.envelope_scale = 1.00f;
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + 2.0f * (third_env_w + 5.0f), static_cast<float>(cy), third_env_w, 23.0f},
                           "Safe 1.30x", is_safe ? Color{0, 145, 200, 255} : Color{38, 46, 64, 255}, 11)) {
                config.flocking.envelope_scale = 1.30f;
            }
            cy += 32;

            // Section 3: Waypoint Trajectory Pattern
            DrawUIText("3. NAVIGATION TRAJECTORY / TARGET:", cx, cy, 11, Color{255, 195, 50, 255});
            cy += 16;

            float third_w = (inner_w - 10.0f) / 3.0f;
            auto wm = config.display.waypoint_mode;
            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), third_w, 25.0f},
                           "Figure-8", (!config.leader.is_anchored && wm == WaypointMode::FIGURE_8) ? Color{0, 155, 215, 255} : Color{38, 46, 64, 255}, 11)) {
                config.display.waypoint_mode = WaypointMode::FIGURE_8;
                config.leader.is_anchored = false;
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + third_w + 5.0f, static_cast<float>(cy), third_w, 25.0f},
                           "Circle Orbit", (!config.leader.is_anchored && wm == WaypointMode::CIRCLE) ? Color{0, 155, 215, 255} : Color{38, 46, 64, 255}, 11)) {
                config.display.waypoint_mode = WaypointMode::CIRCLE;
                config.leader.is_anchored = false;
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + 2.0f * (third_w + 5.0f), static_cast<float>(cy), third_w, 25.0f},
                           "Click in 3D", wm == WaypointMode::MANUAL_CLICK ? Color{0, 155, 215, 255} : Color{38, 46, 64, 255}, 11)) {
                config.display.waypoint_mode = WaypointMode::MANUAL_CLICK;
            }
            cy += 31;

            if (fm == FormationMode::ESCORT_RING || fm == FormationMode::V_FORMATION) {
                bool tripod_lead = (config.virtual_obstacle.enabled && config.virtual_obstacle.is_leader);
                int cur_lead = config.display.leader_drone_id;
                int cur_sel = config.display.selected_drone_id;
                const char* pick_lbl = config.display.pick_leader_mode ? "CLICK DRONE IN 3D..." : "Pick New Leader";
                Color pick_col = config.display.pick_leader_mode ? Color{225, 155, 20, 255} : Color{52, 68, 96, 255};
                if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_w, 24.0f}, pick_lbl, pick_col, 10)) {
                    config.display.pick_leader_mode = !config.display.pick_leader_mode;
                }
                bool sel_is_lead = (!tripod_lead && cur_sel == cur_lead);
                const char* promote_lbl = sel_is_lead ? TextFormat("Leader: #%d", cur_lead)
                                                      : TextFormat("Make #%d Leader", cur_sel);
                Color promote_col = sel_is_lead ? Color{195, 145, 25, 255} : Color{40, 56, 82, 255};
                if (DrawButton(Rectangle{static_cast<float>(cx) + half_w + 6.0f, static_cast<float>(cy), half_w, 24.0f},
                               promote_lbl, promote_col, 10)) {
                    config.display.leader_drone_id = cur_sel;
                    config.virtual_obstacle.is_leader = false;
                    config.display.pick_leader_mode = false;
                    config.state.export_status_msg = TextFormat("DRONE #%d IS NOW THE SWARM LEADER!", cur_sel);
                    config.state.export_status_timer = 3.0f;
                }
                cy += 29;
            }

            if (fm == FormationMode::ESCORT_RING) {
                if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_w, 24.0f},
                               "Leader: Mobile", !config.leader.is_anchored ? Color{35, 125, 180, 255} : Color{38, 46, 64, 255}, 11)) {
                    config.leader.is_anchored = false;
                }
                if (DrawButton(Rectangle{static_cast<float>(cx) + half_w + 6.0f, static_cast<float>(cy), half_w, 24.0f},
                               "Leader: Anchored", config.leader.is_anchored ? Color{215, 95, 30, 255} : Color{38, 46, 64, 255}, 11)) {
                    config.leader.is_anchored = true;
                }
                cy += 29;
                if (config.leader.is_anchored) {
                    DrawSlider(cx, cy, sl_w, 9, "Leader Anchor Altitude (m)", &config.leader.anchor_height, 0.25f, 2.2f, "%.2fm");
                    cy += 30;
                }
            }

            // Section 4: Per-Drone Custom Line Sweep (click any drone in 3D, assign line in any direction & elevation)
            DrawLine(cx, cy, cx + inner_w, cy, Color{50, 68, 95, 180});
            cy += 8;
            int sel_id = config.display.selected_drone_id;
            int active_line_cnt = 0;
            DroneLinePatrol* sel_lp = nullptr;
            for (auto& lp : config.line_patrols) {
                if (lp.active) {
                    active_line_cnt++;
                    if (lp.drone_id == sel_id) sel_lp = &lp;
                }
            }
            DrawUIText(TextFormat("4. CUSTOM LINE SWEEP (SELECTED: #%d | %d ACTIVE):", sel_id, active_line_cnt),
                       cx, cy, 10, Color{0, 225, 255, 255});
            cy += 15;

            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_w, 24.0f},
                           sel_lp ? TextFormat("LINE #%d: ON", sel_id) : TextFormat("+ ADD LINE (#%d)", sel_id),
                           sel_lp ? Color{0, 155, 215, 255} : Color{38, 52, 74, 255}, 10)) {
                if (sel_lp) {
                    sel_lp->active = false;
                } else {
                    Vec3 seed_p{0.0f, 1.00f, 0.0f};
                    for (const auto& d : swarm.drones()) {
                        if (d.id() == sel_id) {
                            seed_p = d.position();
                            seed_p.y = std::clamp(seed_p.y < 0.40f ? 1.00f : seed_p.y, 0.40f, 1.55f);
                            break;
                        }
                    }
                    bool reused = false;
                    for (auto& lp : config.line_patrols) {
                        if (lp.drone_id == sel_id) {
                            lp.active = true;
                            lp.x = seed_p.x;
                            lp.y = seed_p.y;
                            lp.z = seed_p.z;
                            reused = true;
                            break;
                        }
                    }
                    if (!reused) {
                        DroneLinePatrol nlp;
                        nlp.drone_id = sel_id;
                        nlp.active = true;
                        nlp.x = seed_p.x;
                        nlp.y = seed_p.y;
                        nlp.z = seed_p.z;
                        nlp.angle_deg = std::fmod(static_cast<float>(active_line_cnt) * 45.0f, 360.0f);
                        config.line_patrols.push_back(nlp);
                    }
                }
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + half_w + 6.0f, static_cast<float>(cy), half_w, 24.0f},
                           active_line_cnt > 0 ? TextFormat("Clear All (%d)", active_line_cnt) : "Click Drone in 3D",
                           active_line_cnt > 0 ? Color{145, 50, 45, 255} : Color{34, 40, 56, 255}, 10)) {
                if (active_line_cnt > 0) {
                    config.line_patrols.clear();
                }
            }
            cy += 29;

            if (sel_lp != nullptr) {
                float max_x = std::max(0.5f, config.arena.width * 0.5f - 0.35f);
                float max_z = std::max(0.5f, config.arena.length * 0.5f - 0.35f);
                DrawSlider(cx, cy, sl_w, 8, "Line Direction (deg)", &sel_lp->angle_deg, 0.0f, 360.0f, "%.0f deg");
                cy += 27;
                DrawSlider(cx, cy, sl_w, 8, "Line Tilt / Pitch (deg)", &sel_lp->pitch_deg, -45.0f, 45.0f, "%+.0f deg");
                cy += 27;
                DrawSlider(cx, cy, sl_w, 8, "Line Elevation (m)", &sel_lp->y, 0.35f, std::max(0.6f, config.arena.height - 0.20f), "%.2fm");
                cy += 27;
                DrawSlider(cx, cy, sl_w, 8, "Line Length / Span (m)", &sel_lp->span_m, 0.30f, 1.80f, "%.2fm");
                cy += 27;
                DrawSlider(cx, cy, sl_w, 8, "Line Speed (m/s)", &sel_lp->speed_mps, 0.15f, 0.65f, "%.2fm/s");
                cy += 27;
                DrawSlider(cx, cy, sl_w, 8, "Line Center X (m)", &sel_lp->x, -max_x, max_x, "%+.2fm");
                cy += 27;
                DrawSlider(cx, cy, sl_w, 8, "Line Center Z (m)", &sel_lp->z, -max_z, max_z, "%+.2fm");
                cy += 27;
            }
        }
    }
    // =========================================================================
    // TAB 1: ARENA & FLEET CONFIGURATION
    // =========================================================================
    else if (config.display.ui_tab == 1) {
        DrawUIText("HETEROGENEOUS FLEET COMPOSITION", cx, cy, 13, Color{255, 190, 45, 255});
        cy += 18;

        int n_heavy_quad = config.fleet.num_heavy_quad;
        int n_bolt = config.fleet.num_bolt;
        int n_cf = config.fleet.num_crazyflie;
        bool fleet_changed = false;

        if (DrawIntStepper(cx, cy, "Titan Quadrotor (2.0kg, 18cm):", &n_heavy_quad, 0, 5, Color{255, 130, 50, 255})) fleet_changed = true;
        cy += 30;
        if (DrawIntStepper(cx, cy, "Crazyflie Bolt (350g, 7.5cm):", &n_bolt, 0, 12, Color{0, 200, 240, 255})) fleet_changed = true;
        cy += 30;
        if (DrawIntStepper(cx, cy, "Crazyflie 2.1 (27g, 4.5cm):", &n_cf, 0, 50, Color{100, 245, 120, 255})) fleet_changed = true;
        cy += 32;

        if (fleet_changed) {
            config.crossing_scenario.mode = ScenarioMode::INTERACTIVE_SWARM;
            config.fleet.num_heavy_quad = n_heavy_quad;
            config.fleet.num_bolt = n_bolt;
            config.fleet.num_crazyflie = n_cf;
            swarm.set_fleet_counts(n_heavy_quad, n_bolt, n_cf);
        }

        // Quick Fleet Presets
        float third_w = (inner_w - 10.0f) / 3.0f;
        if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), third_w, 24.0f}, "1 Titan + 3 CF", Color{45, 65, 95, 255}, 11)) {
            config.crossing_scenario.mode = ScenarioMode::INTERACTIVE_SWARM;
            config.fleet = {1, 0, 3};
            swarm.set_fleet_counts(1, 0, 3);
        }
        if (DrawButton(Rectangle{static_cast<float>(cx) + third_w + 5.0f, static_cast<float>(cy), third_w, 24.0f}, "3-Tier (1+1+4)", Color{45, 85, 125, 255}, 11)) {
            config.crossing_scenario.mode = ScenarioMode::INTERACTIVE_SWARM;
            config.fleet = {1, 1, 4};
            swarm.set_fleet_counts(1, 1, 4);
        }
        if (DrawButton(Rectangle{static_cast<float>(cx) + 2.0f * (third_w + 5.0f), static_cast<float>(cy), third_w, 24.0f}, "6 Crazyflies", Color{40, 115, 85, 255}, 11)) {
            config.crossing_scenario.mode = ScenarioMode::INTERACTIVE_SWARM;
            config.fleet = {0, 0, 6};
            swarm.set_fleet_counts(0, 0, 6);
        }
        cy += 34;

        DrawLine(cx, cy, cx + inner_w, cy, Color{50, 68, 95, 180});
        cy += 10;

        // Arena Dimensions & Cage Presets
        DrawUIText("FLIGHT ARENA & CAGE PRESETS", cx, cy, 13, Color{255, 190, 45, 255});
        cy += 18;

        float half_w = (inner_w - 6.0f) * 0.5f;
        bool is_inria = (config.arena.cage_preset == CagePreset::MOTION_CAPTURE_CAGE);
        if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_w, 26.0f},
                       "Standard 3x3x3m", !is_inria ? Color{0, 150, 215, 255} : Color{38, 46, 64, 255}, 11)) {
            config.arena.cage_preset = CagePreset::STANDARD_ROOM;
            config.arena.width = 3.0f;
            config.arena.length = 3.0f;
            config.arena.height = 3.0f;
            swarm.arena().set_config(config.arena);
        }
        if (DrawButton(Rectangle{static_cast<float>(cx) + half_w + 6.0f, static_cast<float>(cy), half_w, 26.0f},
                       "Flight Cage (4.6x3.5x1.9)", is_inria ? Color{215, 105, 25, 255} : Color{38, 46, 64, 255}, 11)) {
            config.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
            config.arena.width = 4.6f;
            config.arena.length = 3.46f;
            config.arena.height = 1.9f;
            swarm.arena().set_config(config.arena);
        }
        cy += 32;

        float w = swarm.arena().config().width;
        float l = swarm.arena().config().length;
        float h = swarm.arena().config().height;
        bool arena_changed = false;
        if (DrawSlider(cx, cy, sl_w, 9, "Width X (meters)", &w, 2.0f, 30.0f, "%.1fm")) arena_changed = true;
        cy += 32;
        if (DrawSlider(cx, cy, sl_w, 9, "Length Z (meters)", &l, 2.0f, 30.0f, "%.1fm")) arena_changed = true;
        cy += 32;
        if (DrawSlider(cx, cy, sl_w, 9, "Height Y (meters)", &h, 2.0f, 15.0f, "%.1fm")) arena_changed = true;
        cy += 36;

        if (arena_changed) {
            config.arena.width = w;
            config.arena.length = l;
            config.arena.height = h;
            swarm.arena().set_config(config.arena);
        }

        DrawLine(cx, cy, cx + inner_w, cy, Color{50, 68, 95, 180});
        cy += 10;

        // Obstacle Pillar Configuration
        DrawUIText("OBSTACLE PILLAR (BONNEFOND 2021)", cx, cy, 12, Color{255, 190, 45, 255});
        cy += 16;
        if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(inner_w), 24.0f},
                       config.obstacle.enabled ? "Obstacle Pillar: ACTIVE" : "Obstacle Pillar: DISABLED",
                       config.obstacle.enabled ? Color{175, 95, 30, 255} : Color{40, 48, 66, 255}, 11)) {
            config.obstacle.enabled = !config.obstacle.enabled;
        }
        cy += 28;
        if (config.obstacle.enabled) {
            DrawSlider(cx, cy, sl_w, 9, "Pillar Repulsion Range (m)", &config.obstacle.repulsion_dist, 0.25f, 1.50f, "%.2fm");
            cy += 32;
        }

        DrawLine(cx, cy, cx + inner_w, cy, Color{50, 68, 95, 180});
        cy += 8;

        // Virtual Drone Obstacle (HEAVY_QUAD on a Tripod)
        DrawUIText("VIRTUAL TITAN ON TRIPOD (OBSTACLE)", cx, cy, 12, Color{255, 155, 45, 255});
        cy += 16;
        float half_bw = (static_cast<float>(inner_w) - 6.0f) * 0.5f;
        if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_bw, 24.0f},
                       config.virtual_obstacle.enabled ? "Tripod Titan: ON" : "Tripod Titan: OFF",
                       config.virtual_obstacle.enabled ? Color{205, 105, 25, 255} : Color{40, 48, 66, 255}, 10)) {
            config.virtual_obstacle.enabled = !config.virtual_obstacle.enabled;
        }
        if (DrawButton(Rectangle{static_cast<float>(cx) + half_bw + 6.0f, static_cast<float>(cy), half_bw, 24.0f},
                       config.virtual_obstacle.motors_on ? "Wake Cone: ON" : "Static Only",
                       config.virtual_obstacle.motors_on ? Color{185, 65, 40, 255} : Color{48, 56, 74, 255}, 10)) {
            config.virtual_obstacle.motors_on = !config.virtual_obstacle.motors_on;
        }
        cy += 30;
        if (config.virtual_obstacle.enabled) {
            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_bw, 23.0f},
                           config.virtual_obstacle.is_leader ? "Leader: ON" : "Make Leader",
                           config.virtual_obstacle.is_leader ? Color{215, 165, 25, 255} : Color{42, 54, 78, 255}, 10)) {
                config.virtual_obstacle.is_leader = !config.virtual_obstacle.is_leader;
                config.state.export_status_msg = config.virtual_obstacle.is_leader
                    ? "TRIPOD TITAN IS NOW THE SWARM LEADER!"
                    : "TRIPOD TITAN RETURNED TO OBSTACLE MODE";
                config.state.export_status_timer = 3.0f;
            }
            if (DrawButton(Rectangle{static_cast<float>(cx) + half_bw + 6.0f, static_cast<float>(cy), half_bw, 23.0f},
                           config.bridge.return_to_home_land ? "Land Home: ON" : "Land Home: OFF",
                           config.bridge.return_to_home_land ? Color{35, 135, 90, 255} : Color{45, 54, 72, 255}, 10)) {
                config.bridge.return_to_home_land = !config.bridge.return_to_home_land;
            }
            cy += 27;
            float max_x = std::max(0.5f, config.arena.width * 0.5f - 0.45f);
            float max_z = std::max(0.5f, config.arena.length * 0.5f - 0.45f);
            DrawSlider(cx, cy, sl_w, 8, "Tripod X (m) [or Drag 3D]", &config.virtual_obstacle.x, -max_x, max_x, "%+.2fm");
            cy += 27;
            DrawSlider(cx, cy, sl_w, 8, "Tripod Z (m) [Shift=Y]", &config.virtual_obstacle.z, -max_z, max_z, "%+.2fm");
            cy += 27;
            DrawSlider(cx, cy, sl_w, 8, "Tripod Height (m)", &config.virtual_obstacle.y, 0.40f, 1.55f, "%.2fm");
            cy += 27;
            DrawSlider(cx, cy, sl_w, 8, "Safety Clearance (m)", &config.virtual_obstacle.clearance_m, 0.25f, 1.20f, "%.2fm");
            cy += 27;
            DrawSlider(cx, cy, sl_w, 8, "Live Tripod Thrust (A3)", &config.virtual_obstacle.tripod_thrust, 0.0f, 38000.0f, "%.0f");
            cy += 27;
        } else {
            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(inner_w), 23.0f},
                           config.bridge.return_to_home_land ? "Safe Return-to-Home Landing Pads: ON" : "Safe Return-to-Home Landing Pads: OFF",
                           config.bridge.return_to_home_land ? Color{35, 135, 90, 255} : Color{45, 54, 72, 255}, 10)) {
                config.bridge.return_to_home_land = !config.bridge.return_to_home_land;
            }
            cy += 27;
        }
    }
    // =========================================================================
    // TAB 2: LIVE TELEMETRY & STATISTICAL GRAPHS
    // =========================================================================
    else {
        DrawUIText("REAL-TIME SWARM TELEMETRY GRAPHS", cx, cy, 13, Color{255, 190, 45, 255});
        cy += 18;

        // Show BOTH graphs simultaneously cleanly scaled for 720p+
        draw_telemetry_graph(cx, cy, inner_w, 118, swarm, 0);
        cy += 126;
        draw_telemetry_graph(cx, cy, inner_w, 118, swarm, 1);
        cy += 126;

        // Expanded Paper-Ready Summary Statistics Box
        DrawRectangleRounded(Rectangle{static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(inner_w), 132.0f},
                             0.06f, 4, Color{20, 26, 38, 255});
        DrawRectangleRoundedLines(Rectangle{static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(inner_w), 132.0f},
                                  0.06f, 4, 1.0f, Color{58, 82, 115, 200});

        int sy = cy + 8;
        DrawUIText(TextFormat("Rate: %d FPS | Drones: %zu | t: %.1fs", GetFPS(), swarm.drones().size(), swarm.total_sim_time()),
                 cx + 10, sy, 11, Color{190, 210, 235, 255});
        sy += 18;

        int incursions = swarm.active_incursions();
        int core_viol = swarm.active_core_violations();
        Color inc_col = (core_viol > 0) ? Color{255, 65, 65, 255} :
                        (incursions > 0) ? Color{255, 165, 65, 255} : Color{100, 240, 130, 255};
        DrawUIText(TextFormat("Wake: %d (%.2fs) | Core Clash: %d (%.2fs)",
                            incursions, swarm.cumulative_incursion_time(),
                            core_viol, swarm.cumulative_core_violation_time()),
                 cx + 10, sy, 11, inc_col);
        sy += 18;

        float min_d = swarm.min_inter_drone_distance();
        float min_xy = swarm.min_horiz_distance();
        Color dist_col = (min_d < 0.35f) ? Color{255, 95, 65, 255} : Color{100, 240, 130, 255};
        DrawUIText(TextFormat("Min 3D/XY: %.2f/%.2fm | Mean Spread: %.2fm",
                            min_d, min_xy, swarm.mean_inter_drone_distance()),
                 cx + 10, sy, 11, dist_col);
        sy += 18;

        DrawUIText(TextFormat("Order Phi: %.2f | Control Effort: %.1f",
                            swarm.polarization(), swarm.cumulative_control_effort()),
                 cx + 10, sy, 11, Color{255, 215, 85, 255});
        sy += 18;

        DrawUIText(TextFormat("Avg Speed: %.2f m/s | Peak Thrust: %.0f%%",
                            swarm.average_speed(), swarm.max_thrust_demand() * 100.0f),
                 cx + 10, sy, 11, Color{80, 225, 255, 255});
        sy += 18;

        DrawUIText(TextFormat("UDP HIL Bridge: %s (%llu pkts sent)",
                            config.bridge.enabled ? "LIVE 30Hz" : "Standby", config.bridge.packets_sent),
                 cx + 10, sy, 11, Color{150, 175, 205, 230});
        cy += 140;
    }

    s_panel_content_h[tab_idx] = static_cast<float>(cy - content_start_cy + 12);
    EndScissorMode();
    g_ui_clip_active = false;

    // Subtle scrollbar indicator when panel content overflows vertically (e.g. high UI zoom)
    if (max_scroll > 2.0f) {
        float vis_ratio = std::clamp(static_cast<float>(content_h) / std::max(1.0f, s_panel_content_h[tab_idx]), 0.12f, 1.0f);
        float sb_h = static_cast<float>(content_h) * vis_ratio;
        float sb_y = static_cast<float>(content_top) + (s_panel_scroll[tab_idx] / max_scroll) * (static_cast<float>(content_h) - sb_h);
        DrawRectangleRounded(Rectangle{static_cast<float>(panel_x + panel_w - 6), sb_y, 3.5f, sb_h}, 0.5f, 3, Color{90, 165, 225, 180});
    }

    // =========================================================================
    // PINNED BOTTOM CARD: LIVE 6-DOF DRONE INSPECTOR (Always visible!)
    // =========================================================================
    draw_drone_inspector_card(cx, insp_y, inner_w, insp_h, config, swarm);
}

void Renderer3D::draw_opening_animation(float dt) {
    if (!intro_active_) return;

    constexpr float kFadeStart = 1.80f;
    constexpr float kTotalDuration = 2.50f;
    intro_elapsed_ += std::clamp(dt, 0.001f, 0.05f);
    if (intro_elapsed_ >= kTotalDuration) {
        intro_active_ = false;
        return;
    }

    const float t = intro_elapsed_;
    auto clamp01 = [](float x) { return std::clamp(x, 0.0f, 1.0f); };
    auto ease_out_cubic = [&](float x) {
        float u = clamp01(x);
        return 1.0f - std::pow(1.0f - u, 3.0f);
    };
    auto ease_out_back = [&](float x) {
        float u = clamp01(x) - 1.0f;
        constexpr float c1 = 1.4f;
        constexpr float c3 = c1 + 1.0f;
        return 1.0f + c3 * u * u * u + c1 * u * u;
    };
    auto smoothstep01 = [&](float a, float b, float x) {
        float u = clamp01((x - a) / (b - a));
        return u * u * (3.0f - 2.0f * u);
    };

    float master_alpha = (t < kFadeStart) ? 1.0f : (1.0f - smoothstep01(kFadeStart, kTotalDuration, t));
    auto with_alpha = [&](unsigned char r, unsigned char g, unsigned char b, float a_f) -> Color {
        int a = std::clamp(static_cast<int>(a_f * master_alpha * 255.0f), 0, 255);
        return Color{r, g, b, static_cast<unsigned char>(a)};
    };

    float w = static_cast<float>(screen_width_);
    float h = static_cast<float>(screen_height_);
    float cx = w * 0.5f;
    float cy = h * 0.43f;

    // 1. Deep navy curtain & technical crosshair framing
    DrawRectangle(0, 0, screen_width_, screen_height_, with_alpha(11, 15, 25, 0.98f));

    float frame_p = ease_out_cubic(t / 0.55f);
    Color grid_col = with_alpha(45, 85, 130, 0.14f * frame_p);
    DrawLine(0, static_cast<int>(cy), screen_width_, static_cast<int>(cy), grid_col);
    DrawLine(static_cast<int>(cx), 0, static_cast<int>(cx), screen_height_, grid_col);

    // Subtle corner brackets framing the launch card
    float bx = 290.0f * frame_p;
    float by = 185.0f * frame_p;
    float arm = 18.0f;
    Color bdr_col = with_alpha(0, 210, 255, 0.35f * frame_p);
    for (int sx : {-1, 1}) {
        for (int sy : {-1, 1}) {
            float px = cx + sx * bx;
            float py = cy + 18.0f + sy * by;
            DrawLineEx(Vector2{px, py}, Vector2{px - sx * arm, py}, 2.0f, bdr_col);
            DrawLineEx(Vector2{px, py}, Vector2{px, py - sy * arm}, 2.0f, bdr_col);
        }
    }

    // 2. Concentric rotor-wake shockwave pulses + orbital calibration arcs
    for (int i = 0; i < 2; ++i) {
        float delay = 0.08f + i * 0.28f;
        float rp = clamp01((t - delay) / 1.35f);
        if (rp > 0.0f) {
            float r = 64.0f + 195.0f * ease_out_cubic(rp);
            float ra = (1.0f - rp) * 0.34f;
            Color rcol = (i == 0) ? with_alpha(0, 215, 255, ra) : with_alpha(255, 135, 40, ra * 0.85f);
            DrawRingLines(Vector2{cx, cy - 36.0f}, r - 1.5f, r, 0.0f, 360.0f, 64, rcol);
        }
    }

    float arc_spin = t * 85.0f;
    float arc_fade = clamp01(t / 0.35f);
    DrawRing(Vector2{cx, cy - 36.0f}, 86.0f, 89.0f, arc_spin, arc_spin + 70.0f, 32, with_alpha(0, 215, 255, 0.42f * arc_fade));
    DrawRing(Vector2{cx, cy - 36.0f}, 86.0f, 89.0f, arc_spin + 180.0f, arc_spin + 250.0f, 32, with_alpha(255, 130, 35, 0.42f * arc_fade));

    // 3. SwarmLab Icon Emblem
    float logo_u = clamp01((t - 0.04f) / 0.52f);
    float logo_scale = 0.70f + 0.30f * ease_out_back(logo_u);
    float logo_alpha = clamp01(logo_u * 1.6f);
    float icon_size = 136.0f * logo_scale;
    float icon_cx = cx;
    float icon_cy = cy - 36.0f;

    DrawCircleGradient(static_cast<int>(icon_cx), static_cast<int>(icon_cy), 108.0f * logo_scale,
                       with_alpha(0, 175, 235, 0.20f * logo_alpha), with_alpha(11, 15, 25, 0.0f));

    if (intro_logo_loaded_) {
        Rectangle src{0.0f, 0.0f, static_cast<float>(intro_logo_tex_.width), static_cast<float>(intro_logo_tex_.height)};
        Rectangle dst{icon_cx - icon_size * 0.5f, icon_cy - icon_size * 0.5f, icon_size, icon_size};
        DrawTexturePro(intro_logo_tex_, src, dst, Vector2{0.0f, 0.0f}, 0.0f, with_alpha(255, 255, 255, logo_alpha));
    }

    // 4. Two-tone "SWARMLAB" Wordmark
    float title_u = ease_out_cubic((t - 0.28f) / 0.45f);
    float title_alpha = clamp01((t - 0.28f) / 0.32f);
    float title_y = cy + 68.0f + 16.0f * (1.0f - title_u);
    const char* p1 = "SWARM";
    const char* p2 = "LAB";
    int font_sz = 40;
    int w1 = MeasureUIText(p1, font_sz);
    int w2 = MeasureUIText(p2, font_sz);
    int total_tw = w1 + w2 + 2;
    int tx = static_cast<int>(cx) - total_tw / 2;
    DrawUIText(p1, tx, static_cast<int>(title_y), font_sz, with_alpha(242, 246, 255, title_alpha));
    DrawUIText(p2, tx + w1 + 2, static_cast<int>(title_y), font_sz, with_alpha(0, 212, 255, title_alpha));

    // 5. Animated split-accent progress bar + subtitle
    float line_p = ease_out_cubic((t - 0.42f) / 0.45f);
    float bar_w = 290.0f * line_p;
    float bar_y = cy + 120.0f;
    DrawRectangleRounded(Rectangle{cx - bar_w * 0.5f, bar_y, bar_w, 3.0f}, 0.5f, 4, with_alpha(38, 52, 74, 0.9f));

    float fill_p = ease_out_cubic((t - 0.48f) / 1.15f);
    if (fill_p > 0.0f && bar_w > 4.0f) {
        float fw = bar_w * fill_p;
        DrawRectangleRounded(Rectangle{cx - bar_w * 0.5f, bar_y, fw, 3.0f}, 0.5f, 4, with_alpha(255, 130, 35, 0.95f));
        DrawCircle(static_cast<int>(cx - bar_w * 0.5f + fw), static_cast<int>(bar_y + 1.5f), 4.0f, with_alpha(0, 225, 255, 0.95f));
    }

    float sub_alpha = clamp01((t - 0.55f) / 0.40f);
    const char* subtitle = "HETEROGENEOUS SWARM & WAKE DYNAMICS  |  6-DOF SIMULATOR & HIL";
    int sw = MeasureUIText(subtitle, 12);
    DrawUIText(subtitle, static_cast<int>(cx) - sw / 2, static_cast<int>(cy + 134.0f), 12, with_alpha(158, 184, 216, sub_alpha));

    float hint_alpha = clamp01((t - 0.45f) / 0.40f) * 0.55f;
    const char* hint = "Click or press Space to skip";
    int hw = MeasureUIText(hint, 11);
    DrawUIText(hint, static_cast<int>(cx) - hw / 2, screen_height_ - 34, 11, with_alpha(120, 140, 170, hint_alpha));
}

void Renderer3D::render(Swarm& swarm, SimulationConfig& config) {
#if defined(__EMSCRIPTEN__)
    {
        double css_w = 0.0, css_h = 0.0;
        if (emscripten_get_element_css_size("#stage", &css_w, &css_h) == EMSCRIPTEN_RESULT_SUCCESS && css_w > 1.0 && css_h > 1.0) {
            double dpr = std::clamp(emscripten_get_device_pixel_ratio(), 1.0, 2.0);
            double ss = std::max(dpr, std::min(1.5, 2560.0 / css_w));
            ss = std::clamp(ss, 1.0, 2.0);
            g_web_render_scale = static_cast<float>(ss);
            int tw = std::max(960, static_cast<int>(std::round(css_w * ss)));
            int th = std::max(600, static_cast<int>(std::round(css_h * ss)));
            static bool s_initial_scale_set = false;
            if (tw != GetScreenWidth() || th != GetScreenHeight()) {
                SetWindowSize(tw, th);
                if (!s_initial_scale_set) {
                    s_initial_scale_set = true;
                    if (css_h < 820.0) {
                        config.display.ui_scale = 0.90f;
                    }
                }
            }
        }
    }
#endif
    int real_w = GetScreenWidth();
    int real_h = GetScreenHeight();
    float logical_w = static_cast<float>(real_w) / g_web_render_scale;
    float logical_h = static_cast<float>(real_h) / g_web_render_scale;
    float max_fit_w = logical_w / 960.0f;
    float max_fit_h = logical_h / 560.0f;
    float max_safe_scale = std::max(0.85f, std::min({1.65f, max_fit_w, max_fit_h}));
    g_ui_scale = std::clamp(config.display.ui_scale, 0.85f, max_safe_scale) * g_web_render_scale;

    // Drag-and-drop Lighthouse .yaml config file support anywhere onto SwarmLab
    if (IsFileDropped()) {
        FilePathList dropped = LoadDroppedFiles();
        for (unsigned int i = 0; i < dropped.count; ++i) {
            std::string p(dropped.paths[i]);
            std::string ext = std::filesystem::path(p).extension().string();
            std::transform(ext.begin(), ext.end(), ext.begin(), ::tolower);
            if (ext == ".yaml" || ext == ".yml") {
                lh_flash_config_path_ = p;
                config.display.show_settings_modal = true;
                config.display.show_replay_modal = false;
                config.display.settings_tab = 3; // Jump straight to 4. LH FLASHER tab!
                config.state.export_status_msg = "LOADED LH CONFIG: " + std::filesystem::path(p).filename().string();
                config.state.export_status_timer = 4.0f;
                break;
            }
        }
        UnloadDroppedFiles(dropped);
    }

    BeginDrawing();
    ClearBackground(Color{14, 17, 24, 255});

    BeginMode3D(camera_);

    // 1. Draw 3D Arena
    draw_arena(swarm.arena());

    // 1b. Draw Bitcraze Lighthouse Base Stations (if Indoor Flight Cage Cage)
    if (config.arena.cage_preset == CagePreset::MOTION_CAPTURE_CAGE) {
        float x2 = swarm.arena().config().width * 0.5f;
        float z2 = swarm.arena().config().length * 0.5f;
        float h = swarm.arena().config().height;
        Vector3 lh[4] = {
            Vector3{-x2 + 0.06f, h - 0.06f, -z2 + 0.06f},
            Vector3{ x2 - 0.06f, h - 0.06f, -z2 + 0.06f},
            Vector3{ x2 - 0.06f, h - 0.06f,  z2 - 0.06f},
            Vector3{-x2 + 0.06f, h - 0.06f,  z2 - 0.06f}
        };
        for (int i = 0; i < 4; ++i) {
            DrawCube(lh[i], 0.10f, 0.10f, 0.10f, Color{28, 32, 42, 255});
            DrawCubeWires(lh[i], 0.10f, 0.10f, 0.10f, Color{255, 200, 50, 220});
            DrawSphere(lh[i], 0.025f, Color{255, 60, 40, 255});
            DrawLine3D(lh[i], Vector3{lh[i].x * 0.7f, 0.02f, lh[i].z * 0.7f}, Color{255, 200, 50, 35});
        }
    }

    // 1c. Draw Obstacle Pillar (Bonnefond & Simonin 2021)
    if (config.obstacle.enabled) {
        float h = swarm.arena().config().height;
        Vector3 obs_b{config.obstacle.x, 0.0f, config.obstacle.z};
        DrawCylinder(obs_b, config.obstacle.radius, config.obstacle.radius, h, 20, Color{40, 55, 75, 180});
        DrawCylinderWires(obs_b, config.obstacle.radius, config.obstacle.radius, h, 8, Color{0, 220, 255, 200});
        DrawCircle3D(Vector3{config.obstacle.x, 0.025f, config.obstacle.z}, config.obstacle.radius + config.obstacle.repulsion_dist, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, Color{255, 140, 30, 130});
    }

    // 1d. Draw Virtual Drone Obstacle: Heavy 2.0kg mounted on a 3-legged Tripod
    if (config.virtual_obstacle.enabled) {
        const auto& vo = config.virtual_obstacle;
        Vector3 top_p{vo.x, vo.y - 0.04f, vo.z};
        Vector3 hub_p{vo.x, vo.y * 0.62f, vo.z};

        // Metallic center tripod pole & top mounting plate
        DrawCylinder(Vector3{vo.x, vo.y * 0.55f, vo.z}, 0.018f, 0.018f, vo.y * 0.42f, 10, Color{150, 162, 178, 255});
        DrawCylinder(Vector3{vo.x, vo.y - 0.055f, vo.z}, 0.065f, 0.055f, 0.025f, 12, Color{85, 95, 112, 255});

        // 3 Tripod legs splayed out to the floor
        float leg_spread = 0.28f;
        for (int k = 0; k < 3; ++k) {
            float ang = static_cast<float>(k) * (2.0f * 3.14159265f / 3.0f) + 0.52f;
            Vector3 foot{vo.x + std::cos(ang) * leg_spread, 0.005f, vo.z + std::sin(ang) * leg_spread};
            DrawCylinderEx(foot, hub_p, 0.014f, 0.016f, 8, Color{120, 132, 148, 255});
            DrawSphere(foot, 0.022f, Color{220, 140, 35, 255});
        }
        DrawSphere(hub_p, 0.032f, Color{95, 108, 126, 255});

        // Ground clearance safety ring
        float safe_r = 0.34f + std::max(0.25f, vo.clearance_m);
        DrawCircle3D(Vector3{vo.x, 0.022f, vo.z}, safe_r, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, Color{255, 125, 30, 165});
        DrawCircle3D(Vector3{vo.x, vo.y, vo.z}, safe_r, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, Color{255, 160, 45, 95});

        // Draw the Heavy 2.0kg quadrotor sitting on top of the tripod
        Drone virtual_heavy_quad(-1, DroneType::HEAVY_QUAD, Vec3{vo.x, vo.y, vo.z});
        float thr_scale = (vo.motors_on && config.bridge.hil_cmd == HILFlightCommand::FLY)
            ? std::sqrt(std::clamp(vo.tripod_thrust, 0.0f, 38000.0f) / 20000.0f)
            : 0.0f;
        virtual_heavy_quad.set_propeller_omega_rad_s(virtual_heavy_quad.profile().hover_omega_rad_s * thr_scale);
        if (thr_scale > 0.05f && !config.state.is_paused) {
            virtual_heavy_quad.spin_rotor_visual(static_cast<float>(std::fmod(GetTime() * 16.0, 6.2831853)));
        }
        draw_drone(virtual_heavy_quad, config);
        if (vo.motors_on) {
            draw_wake_cone(virtual_heavy_quad, swarm.arena(), config);
            if (config.display.show_safety_radii) {
                draw_safety_envelope(virtual_heavy_quad, config);
            }
        }
    }

    // 1e. Draw Custom Per-Drone Line Sweep Paths (Interactive Swarm mode)
    if (config.crossing_scenario.mode == ScenarioMode::INTERACTIVE_SWARM && !config.line_patrols.empty()) {
        float hx = swarm.arena().config().width * 0.5f - 0.30f;
        float hz = swarm.arena().config().length * 0.5f - 0.30f;
        float max_y = swarm.arena().config().height - 0.18f;
        for (const auto& lp : config.line_patrols) {
            if (!lp.active) continue;
            float rad = lp.angle_deg * (3.14159265f / 180.0f);
            float prad = lp.pitch_deg * (3.14159265f / 180.0f);
            float cos_p = std::cos(prad);
            float sin_p = std::sin(prad);
            float dx = std::sin(rad) * cos_p * lp.span_m;
            float dy = sin_p * lp.span_m;
            float dz = std::cos(rad) * cos_p * lp.span_m;
            float y = std::clamp(lp.y, 0.30f, max_y);
            Vector3 p0{std::clamp(lp.x - dx, -hx, hx), std::clamp(y - dy, 0.30f, max_y), std::clamp(lp.z - dz, -hz, hz)};
            Vector3 p1{std::clamp(lp.x + dx, -hx, hx), std::clamp(y + dy, 0.30f, max_y), std::clamp(lp.z + dz, -hz, hz)};
            bool is_sel = (lp.drone_id == config.display.selected_drone_id);
            Color lcol = is_sel ? Color{255, 225, 60, 230} : Color{0, 215, 255, 185};
            DrawLine3D(p0, p1, lcol);
            DrawSphere(p0, is_sel ? 0.045f : 0.032f, lcol);
            DrawSphere(p1, is_sel ? 0.045f : 0.032f, lcol);

            // Directional 3D arrow showing current travel direction along the line
            float span = std::max(0.15f, lp.span_m);
            float v_sw = std::max(0.05f, lp.speed_mps);
            float period = (2.0f * span) / v_sw;
            float t_cycle = std::fmod(swarm.total_sim_time(), 2.0f * period);
            float dir_sign = (t_cycle <= period) ? 1.0f : -1.0f;
            Vector3 seg{ (p1.x - p0.x) * dir_sign, (p1.y - p0.y) * dir_sign, (p1.z - p0.z) * dir_sign };
            float seg_len = std::sqrt(seg.x * seg.x + seg.y * seg.y + seg.z * seg.z);
            if (seg_len > 0.20f) {
                Vector3 udir{ seg.x / seg_len, seg.y / seg_len, seg.z / seg_len };
                Vector3 center{ (p0.x + p1.x) * 0.5f, (p0.y + p1.y) * 0.5f, (p0.z + p1.z) * 0.5f };
                float arrow_off = std::min(0.28f, seg_len * 0.25f);
                Vector3 tip_end{ center.x + udir.x * (arrow_off + 0.08f), center.y + udir.y * (arrow_off + 0.08f), center.z + udir.z * (arrow_off + 0.08f) };
                Vector3 tip_base{ center.x + udir.x * (arrow_off - 0.08f), center.y + udir.y * (arrow_off - 0.08f), center.z + udir.z * (arrow_off - 0.08f) };
                DrawCylinderEx(tip_base, tip_end, is_sel ? 0.055f : 0.042f, 0.0f, 8, lcol);
            }

            DrawLine3D(Vector3{lp.x, 0.02f, lp.z}, Vector3{lp.x, y, lp.z}, Color{lcol.r, lcol.g, lcol.b, 65});
            DrawCircle3D(Vector3{lp.x, 0.02f, lp.z}, 0.08f, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, Color{lcol.r, lcol.g, lcol.b, 95});
        }
    }

    // 2. Draw Moving Waypoint OR Scenario A / B Reference Lines & Close-Proximity Perturbation Vectors
    if (config.crossing_scenario.mode != ScenarioMode::INTERACTIVE_SWARM) {
        float h_lead = config.crossing_scenario.leader_altitude_m;
        float span = config.crossing_scenario.sweep_span_m;

        float x0 = (config.crossing_scenario.mode == ScenarioMode::CROSSING_HORIZONTAL_PASS_1M && config.crossing_scenario.both_moving_cross) ?
                   (-0.5f * config.crossing_scenario.delta_x_m) : 0.0f;
        if (config.crossing_scenario.both_moving_cross) {
            DrawLine3D(Vector3{x0, h_lead, -span}, Vector3{x0, h_lead, span}, Color{0, 210, 255, 130});
        } else {
            DrawCircle3D(Vector3{0.0f, h_lead, 0.0f}, 0.14f, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, Color{0, 210, 255, 170});
        }

        float y1 = (config.crossing_scenario.mode == ScenarioMode::CROSSING_VERTICAL_CROSSING_1M) ?
                   std::clamp(h_lead + config.crossing_scenario.delta_z_m, 0.15f, swarm.arena().config().height - 0.1f) : h_lead;
        float x1 = (config.crossing_scenario.mode == ScenarioMode::CROSSING_HORIZONTAL_PASS_1M) ?
                   (config.crossing_scenario.both_moving_cross ? (+0.5f * config.crossing_scenario.delta_x_m) : config.crossing_scenario.delta_x_m) : 0.0f;
        DrawLine3D(Vector3{x1, y1, -span}, Vector3{x1, y1, span}, Color{255, 230, 50, 150});

        for (const auto& d : swarm.drones()) {
            Vec3 ref = d.reference_position();
            DrawSphereWires(ref, 0.045f, 6, 6, Color{255, 240, 80, 170});
            float err = d.position().distance_to(ref);
            if (err > 0.015f) {
                DrawLine3D(ref, d.position(), Color{255, 65, 55, 240});
            }
        }
    } else if ((config.flocking.formation_mode != FormationMode::ESCORT_RING &&
                config.flocking.formation_mode != FormationMode::V_FORMATION) ||
               config.display.waypoint_mode == WaypointMode::MANUAL_CLICK) {
        Vec3 wp = swarm.current_waypoint();
        DrawCircle3D(Vector3{wp.x, 0.02f, wp.z}, 0.32f, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, Color{255, 215, 0, 140});
        DrawCircle3D(Vector3{wp.x, 0.02f, wp.z}, 0.18f, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, Color{255, 240, 80, 200});
        DrawLine3D(Vector3{wp.x, 0.02f, wp.z}, wp, Color{255, 220, 50, 110});

        DrawSphere(wp, 0.17f, Color{255, 215, 0, 235});
        DrawSphereWires(wp, 0.26f, 8, 8, Color{255, 245, 90, 190});
    }

    // 3. Draw Aerodynamic Wake Cones
    if (config.display.show_wake_cones) {
        for (const auto& d : swarm.drones()) {
            draw_wake_cone(d, swarm.arena(), config);
        }
    }

    // 3b. Draw 3D Safety / Avoidance Envelopes
    if (config.display.show_safety_radii) {
        for (const auto& d : swarm.drones()) {
            draw_safety_envelope(d, config);
        }
    }

    // 4. Draw Airflow Streamlines & Downwash Particles (from the 4 propellers)
    if (config.display.show_particles) {
        swarm.particle_system().render();
    }

    // 5. Draw 3D Drones + Live Real-vs-Sim Ghost Overlay when airborne
    for (const auto& d : swarm.drones()) {
        draw_drone(d, config);
        if (config.display.show_twin_overlay &&
            (config.bridge.hil_cmd == HILFlightCommand::FLY || config.replay.active) &&
            swarm.has_hardware_real_pose(d.id())) {
            Vec3 rpos = swarm.hardware_real_pose_for(d.id());
            float rrad = d.profile().visual_radius * 0.95f;
            DrawSphere(rpos, rrad, Color{255, 70, 230, 85});
            DrawSphereWires(rpos, rrad * 1.15f, 8, 8, Color{255, 110, 245, 235});
            DrawCircle3D(Vector3{rpos.x, 0.025f, rpos.z}, rrad * 1.6f, Vector3{1.0f, 0.0f, 0.0f}, 90.0f, Color{255, 110, 245, 180});
            DrawLine3D(d.position(), rpos, Color{255, 90, 235, 220});
        }
    }

    EndMode3D();

    // Enter uniformly scaled 2D HUD camera so text, buttons, sliders, panels, and modals scale together cleanly
    Camera2D hud_cam{};
    hud_cam.zoom = g_ui_scale;
    BeginMode2D(hud_cam);
    screen_width_  = static_cast<int>(std::round(static_cast<float>(real_w) / g_ui_scale));
    screen_height_ = static_cast<int>(std::round(static_cast<float>(real_h) / g_ui_scale));

    // 6. Draw 2D Floating Viewport Tags
    if (config.crossing_scenario.mode != ScenarioMode::INTERACTIVE_SWARM) {
        for (const auto& d : swarm.drones()) {
            Vector2 tag_pos = GetWorldToScreen(Vector3{d.position().x, d.position().y + d.profile().visual_radius * 1.9f + 0.15f, d.position().z}, camera_);
            tag_pos.x /= g_ui_scale;
            tag_pos.y /= g_ui_scale;
            if (tag_pos.x > 50 && tag_pos.x < screen_width_ - 370 && tag_pos.y > 60 && tag_pos.y < screen_height_ - 65) {
                const char* type_str = (d.type() == DroneType::HEAVY_QUAD) ? "Titan 2kg" :
                                       (d.type() == DroneType::BOLT)  ? "Bolt 350g" : "CF 27g";
                float err_cm = d.position().distance_to(d.reference_position()) * 100.0f;
                Vec3 eul = d.euler_deg();
                float tilt_deg = std::sqrt(eul.x * eul.x + eul.y * eul.y);
                float wind_mps = d.local_wind_velocity().length();

                const char* tag_text = TextFormat("#%d [%s] | Dev: %.1fcm | Tilt: %.1f deg | Wind: %.1f m/s",
                                                  d.id(), type_str, err_cm, tilt_deg, wind_mps);
                int tw = MeasureUIText(tag_text, 11);
                Color border_col = d.is_in_wake() ? Color{255, 70, 50, 245} : Color{0, 210, 255, 210};
                Color txt_col    = d.is_in_wake() ? Color{255, 190, 170, 255} : Color{210, 240, 255, 255};
                DrawRectangleRounded(Rectangle{tag_pos.x - (tw / 2) - 6, tag_pos.y - 12, static_cast<float>(tw + 12), 20.0f}, 0.3f, 4, Color{16, 22, 34, 230});
                DrawRectangleRoundedLines(Rectangle{tag_pos.x - (tw / 2) - 6, tag_pos.y - 12, static_cast<float>(tw + 12), 20.0f}, 0.3f, 4, 1.0f, border_col);
                DrawUIText(tag_text, tag_pos.x - (tw / 2), tag_pos.y - 8, 11, txt_col);
            }
        }
    } else {
        bool has_leader_mode = (config.crossing_scenario.mode == ScenarioMode::INTERACTIVE_SWARM) &&
                               (config.flocking.formation_mode == FormationMode::ESCORT_RING ||
                                config.flocking.formation_mode == FormationMode::V_FORMATION) &&
                               !(config.virtual_obstacle.enabled && config.virtual_obstacle.is_leader);
        for (const auto& d : swarm.drones()) {
            std::string hw_lbl = swarm.hardware_label_for(d.id());
            bool has_hw = !hw_lbl.empty();
            bool is_sel = (d.id() == config.display.selected_drone_id);
            bool is_lead = has_leader_mode && (d.id() == config.display.leader_drone_id);
            if (!is_sel && !is_lead && !has_hw) continue;

            Vector2 tag_pos = GetWorldToScreen(Vector3{d.position().x, d.position().y + d.profile().visual_radius * 2.0f + 0.18f, d.position().z}, camera_);
            tag_pos.x /= g_ui_scale;
            tag_pos.y /= g_ui_scale;
            if (tag_pos.x > 50 && tag_pos.x < screen_width_ - 370 && tag_pos.y > 60 && tag_pos.y < screen_height_ - 65) {
                bool lh_ok = swarm.hardware_lh_ok_for(d.id());
                float vbat = swarm.hardware_vbat_for(d.id());
                const char* type_str = (d.type() == DroneType::HEAVY_QUAD) ? "Titan 2.0kg" :
                                       (d.type() == DroneType::BOLT)  ? "Bolt 350g" : "Crazyflie 27g";
                const char* tag_text = has_hw
                    ? TextFormat("%s#%d -> %s (%s %.2fV)", is_lead ? "LEADER " : "", d.id(), hw_lbl.c_str(), lh_ok ? "LH OK" : "NO LH", vbat)
                    : (is_lead && is_sel) ? TextFormat("LEADER & SELECTED #%d [%s]", d.id(), type_str)
                    : is_lead             ? TextFormat("LEADER #%d [%s]", d.id(), type_str)
                                          : TextFormat("SELECTED #%d [%s]", d.id(), type_str);
                Color bdr_col = has_hw ? (lh_ok ? Color{0, 225, 255, 235} : Color{255, 165, 45, 235})
                                       : is_lead ? Color{255, 215, 0, 230} : Color{0, 225, 255, 220};
                Color txt_col = has_hw ? (lh_ok ? Color{140, 245, 255, 255} : Color{255, 200, 95, 255})
                                       : is_lead ? Color{255, 225, 40, 255} : Color{140, 245, 255, 255};
                int tw = MeasureUIText(tag_text, 11);
                DrawRectangleRounded(Rectangle{tag_pos.x - (tw / 2) - 6, tag_pos.y - 12, static_cast<float>(tw + 12), 20.0f}, 0.3f, 4, Color{18, 24, 36, 235});
                DrawRectangleRoundedLines(Rectangle{tag_pos.x - (tw / 2) - 6, tag_pos.y - 12, static_cast<float>(tw + 12), 20.0f}, 0.3f, 4, 1.0f, bdr_col);
                DrawUIText(tag_text, tag_pos.x - (tw / 2), tag_pos.y - 8, 11, txt_col);
            }
        }
    }

    // 6b. Billboard tag for Virtual Heavy Quad on Tripod Obstacle
    if (config.virtual_obstacle.enabled) {
        const auto& vo = config.virtual_obstacle;
        Vector2 vtag = GetWorldToScreen(Vector3{vo.x, vo.y + 0.36f, vo.z}, camera_);
        vtag.x /= g_ui_scale;
        vtag.y /= g_ui_scale;
        if (vtag.x > 50 && vtag.x < screen_width_ - 370 && vtag.y > 60 && vtag.y < screen_height_ - 65) {
            const char* lbl = vo.is_leader
                ? (vo.motors_on ? "LEADER: TITAN ON TRIPOD (+WAKE)" : "LEADER: TITAN ON TRIPOD")
                : (vo.motors_on ? "VIRTUAL TITAN (TRIPOD + WAKE)" : "VIRTUAL TITAN (STATIC TRIPOD)");
            int tw = MeasureUIText(lbl, 11);
            Color bdr = vo.is_leader ? Color{255, 215, 45, 255} : Color{255, 145, 35, 240};
            Color txt = vo.is_leader ? Color{255, 235, 120, 255} : Color{255, 205, 130, 255};
            DrawRectangleRounded(Rectangle{vtag.x - (tw / 2) - 6, vtag.y - 12, static_cast<float>(tw + 12), 20.0f}, 0.3f, 4, Color{42, 22, 12, 235});
            DrawRectangleRoundedLines(Rectangle{vtag.x - (tw / 2) - 6, vtag.y - 12, static_cast<float>(tw + 12), 20.0f}, 0.3f, 4, 1.4f, bdr);
            DrawUIText(lbl, vtag.x - (tw / 2), vtag.y - 8, 11, txt);
        }
    }

    // 7. Presentation Status & Alert Banners (below top bar)
    int banner_y = 56;
    if (config.display.pick_leader_mode) {
        const char* pick_msg = "PICK LEADER MODE: CLICK ANY DRONE IN 3D TO MAKE IT LEADER (ESC TO CANCEL)";
        int ptw = MeasureUIText(pick_msg, 12);
        int pbx = (screen_width_ - 360) / 2 - (ptw / 2) - 12;
        DrawRectangleRounded(Rectangle{static_cast<float>(pbx), static_cast<float>(banner_y), static_cast<float>(ptw + 24), 24.0f}, 0.35f, 4, Color{95, 65, 12, 242});
        DrawRectangleRoundedLines(Rectangle{static_cast<float>(pbx), static_cast<float>(banner_y), static_cast<float>(ptw + 24), 24.0f}, 0.35f, 4, 1.5f, Color{255, 215, 45, 255});
        DrawUIText(pick_msg, pbx + 12, banner_y + 6, 12, Color{255, 240, 160, 255});
        banner_y += 30;
    }
    int crashed_cnt = 0;
    for (const auto& d : swarm.drones()) {
        if (d.is_crashed()) crashed_cnt++;
    }
    if (crashed_cnt > 0) {
        const char* crash_msg = TextFormat("CRASH DETECTED: %d DRONE(S) DOWN — PRESS RESET", crashed_cnt);
        int ctw = MeasureUIText(crash_msg, 12);
        int cbx = (screen_width_ - 360) / 2 - (ctw / 2) - 12;
        DrawRectangleRounded(Rectangle{static_cast<float>(cbx), static_cast<float>(banner_y), static_cast<float>(ctw + 24), 24.0f}, 0.35f, 4, Color{120, 15, 15, 242});
        DrawRectangleRoundedLines(Rectangle{static_cast<float>(cbx), static_cast<float>(banner_y), static_cast<float>(ctw + 24), 24.0f}, 0.35f, 4, 1.5f, Color{255, 70, 70, 255});
        DrawUIText(crash_msg, cbx + 12, banner_y + 6, 12, WHITE);
        banner_y += 30;
    }
    if (swarm.active_incursions() > 0) {
        const char* alert_msg = (config.crossing_scenario.mode != ScenarioMode::INTERACTIVE_SWARM) ?
            TextFormat("CLOSE-PROXIMITY ROTOR WAKE INTERACTION ACTIVE (%d DRONE IN JET)", swarm.active_incursions()) :
            TextFormat("WAKE HAZARD: %d DRONE(S) INSIDE DOWNWASH CONE!", swarm.active_incursions());
        int atw = MeasureUIText(alert_msg, 12);
        int abx = (screen_width_ - 360) / 2 - (atw / 2) - 12;
        DrawRectangleRounded(Rectangle{static_cast<float>(abx), static_cast<float>(banner_y), static_cast<float>(atw + 24), 24.0f}, 0.35f, 4, Color{70, 15, 15, 230});
        DrawRectangleRoundedLines(Rectangle{static_cast<float>(abx), static_cast<float>(banner_y), static_cast<float>(atw + 24), 24.0f}, 0.35f, 4, 1.5f, Color{255, 50, 50, 255});
        DrawUIText(alert_msg, abx + 12, banner_y + 6, 12, Color{255, 220, 220, 255});
        banner_y += 30;
    }

    if (config.state.export_status_timer > 0.0f && !config.state.export_status_msg.empty()) {
        int stw = MeasureUIText(config.state.export_status_msg.c_str(), 12);
        int sbx = (screen_width_ - 360) / 2 - (stw / 2) - 12;
        DrawRectangleRounded(Rectangle{static_cast<float>(sbx), static_cast<float>(banner_y), static_cast<float>(stw + 24), 24.0f}, 0.35f, 4, Color{15, 55, 40, 235});
        DrawRectangleRoundedLines(Rectangle{static_cast<float>(sbx), static_cast<float>(banner_y), static_cast<float>(stw + 24), 24.0f}, 0.35f, 4, 1.2f, Color{70, 240, 140, 230});
        DrawUIText(config.state.export_status_msg.c_str(), sbx + 12, banner_y + 6, 12, Color{130, 255, 175, 255});
    }

    // 8. Draw Top Transport Bar, Hardware Flight Control Pill, Bottom Viewport Dock, and 3-Tab Right Inspector Panel
    bool any_modal = config.display.show_settings_modal || config.display.show_replay_modal || show_save_csv_modal_;
    g_modal_block_input = any_modal;
    if (config.display.show_hud) {
        draw_top_transport_bar(config, swarm);
        draw_hardware_flight_bar(config, swarm);
        draw_preflight_checklist(config, swarm);
        draw_bottom_viewport_dock(config, swarm);
        draw_ui_panel(config, swarm);
        if (config.replay.active) {
            draw_replay_timeline_bar(config, swarm);
        }
    } else {
        if (DrawButton(Rectangle{12.0f, 12.0f, 128.0f, 24.0f}, "F11: SHOW UI", Color{20, 28, 42, 190}, 10, Color{80, 140, 200, 150})) {
            config.display.show_hud = true;
        }
    }
    g_modal_block_input = false;

    if (show_save_csv_modal_) {
        draw_save_csv_modal(config);
    } else if (config.display.show_settings_modal) {
        draw_settings_modal(config, swarm);
    } else if (config.display.show_replay_modal) {
        draw_replay_modal(config, swarm);
    }

    draw_opening_animation(GetFrameTime());

    EndMode2D();
    screen_width_ = real_w;
    screen_height_ = real_h;

    EndDrawing();
}

void Renderer3D::draw_settings_modal(SimulationConfig& config, Swarm& swarm) {
    DrawRectangle(0, 0, screen_width_, screen_height_, Color{6, 10, 18, 180});

    int mw = 620;
    int mh = 470;
    int mx = (screen_width_ - mw) / 2;
    int my = (screen_height_ - mh) / 2;

    DrawRectangleRounded(Rectangle{static_cast<float>(mx), static_cast<float>(my), static_cast<float>(mw), static_cast<float>(mh)},
                         0.03f, 4, Color{16, 22, 34, 252});
    DrawRectangleRoundedLines(Rectangle{static_cast<float>(mx), static_cast<float>(my), static_cast<float>(mw), static_cast<float>(mh)},
                              0.03f, 4, 1.5f, Color{0, 195, 255, 220});

    DrawUIText("SWARMLAB SETTINGS & PERSISTENT CONFIGURATION", mx + 20, my + 16, 16, Color{0, 220, 255, 255});
    DrawUIText("Persisted to swarmlab_settings.json", mx + 20, my + 38, 11, Color{140, 165, 195, 220});
    if (DrawButton(Rectangle{static_cast<float>(mx + mw - 76), static_cast<float>(my + 14), 58.0f, 26.0f}, "CLOSE", Color{65, 45, 55, 255}, 11)) {
        config.display.show_settings_modal = false;
        return;
    }

    int cy = my + 64;
    int cx = mx + 20;
    int inner_w = mw - 40;
    const char* tabs[4] = {"1. VAT GAINS", "2. BRIDGE", "3. PREFS & UI", "4. LH FLASHER"};
    float tw = (inner_w - 24.0f) / 4.0f;
    for (int t = 0; t < 4; ++t) {
        bool act = (config.display.settings_tab == t);
        if (DrawButton(Rectangle{cx + t * (tw + 8.0f), static_cast<float>(cy), tw, 28.0f}, tabs[t],
                       act ? Color{0, 145, 215, 255} : Color{34, 44, 62, 255}, 10)) {
            config.display.settings_tab = t;
        }
    }
    cy += 42;
    DrawLine(cx, cy, cx + inner_w, cy, Color{50, 72, 102, 180});
    cy += 14;

    int sl_w = inner_w - 90;
    if (config.display.settings_tab == 0) {
        DrawSlider(cx, cy, sl_w, 9, "Preferred Cruise Speed v_flock (m/s)", &config.flocking.vat_v_flock, 0.10f, 1.20f, "%.2f");
        cy += 44;
        DrawSlider(cx, cy, sl_w, 9, "Attraction Baseline r0_att (m)", &config.flocking.vat_r0_att, 0.40f, 2.20f, "%.2f");
        cy += 44;
        DrawSlider(cx, cy, sl_w, 9, "Attraction Gain p_att", &config.flocking.vat_p_att, 0.10f, 1.50f, "%.2f");
        cy += 44;
        DrawSlider(cx, cy, sl_w, 9, "Velocity Alignment Gain C_frict", &config.flocking.vat_c_frict, 0.20f, 2.80f, "%.2f");
        cy += 44;
        DrawSlider(cx, cy, sl_w, 9, "Allowed Velocity Slack V_frict (m/s)", &config.flocking.vat_v_frict, 0.04f, 0.50f, "%.2f");
        cy += 44;
        DrawSlider(cx, cy, sl_w, 9, "Braking Distance r0_frict (m)", &config.flocking.vat_r0_frict, 0.20f, 1.20f, "%.2f");
    } else if (config.display.settings_tab == 1) {
        DrawSlider(cx, cy, sl_w, 9, "Leader Anchor Altitude (m)", &config.leader.anchor_height, 0.40f, 2.20f, "%.2fm");
        cy += 46;
        DrawSlider(cx, cy, sl_w, 9, "PIR Crossing Altitude (m)", &config.crossing_scenario.leader_altitude_m, 0.40f, 2.20f, "%.2fm");
        cy += 46;
        DrawSlider(cx, cy, sl_w, 9, "PIR Sweep Half-Span (m)", &config.crossing_scenario.sweep_span_m, 0.50f, 1.80f, "%.2fm");
        cy += 46;
        DrawSlider(cx, cy, sl_w, 9, "HIL UDP Telemetry Rate (Hz)", &config.bridge.broadcast_rate_hz, 10.0f, 60.0f, "%.0f Hz");
        cy += 50;
        DrawIntStepper(cx, cy, "UDP Outbound Port (to Bridge)", &config.bridge.target_port, 1024, 65000, Color{0, 220, 255, 255});
        cy += 38;
        DrawIntStepper(cx, cy, "UDP Feedback Port (from Bridge)", &config.bridge.feedback_port, 1024, 65000, Color{100, 240, 150, 255});
    } else if (config.display.settings_tab == 2) {
        DrawSlider(cx, cy, sl_w, 10, "UI Text & Button Size Scale", &config.display.ui_scale, 0.85f, 1.65f, "%.2fx");
        cy += 34;
        float s3_w = (inner_w - 12.0f) / 3.0f;
        if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), s3_w, 26.0f}, "Normal (1.00x)",
                       std::abs(config.display.ui_scale - 1.00f) < 0.05f ? Color{0, 145, 200, 255} : Color{42, 52, 70, 255}, 10)) {
            config.display.ui_scale = 1.00f;
        }
        if (DrawButton(Rectangle{static_cast<float>(cx) + s3_w + 6.0f, static_cast<float>(cy), s3_w, 26.0f}, "Large (1.25x)",
                       std::abs(config.display.ui_scale - 1.25f) < 0.05f ? Color{0, 145, 200, 255} : Color{42, 52, 70, 255}, 10)) {
            config.display.ui_scale = 1.25f;
        }
        if (DrawButton(Rectangle{static_cast<float>(cx) + 2.0f * (s3_w + 6.0f), static_cast<float>(cy), s3_w, 26.0f}, "XL (1.50x)",
                       std::abs(config.display.ui_scale - 1.50f) < 0.05f ? Color{0, 145, 200, 255} : Color{42, 52, 70, 255}, 10)) {
            config.display.ui_scale = 1.50f;
        }
        cy += 36;

        auto draw_toggle = [&](const char* lbl, bool& flag) {
            Color c = flag ? Color{20, 145, 95, 255} : Color{45, 55, 74, 255};
            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(inner_w), 28.0f},
                           TextFormat("%s: %s", lbl, flag ? "ON" : "OFF"), c, 11)) {
                flag = !flag;
            }
            cy += 34;
        };
        draw_toggle("Auto-Record CSV on Launch", config.display.auto_record_on_launch);
        draw_toggle("Skip Opening Splash Animation", config.display.skip_opening_animation);
        draw_toggle("Show Rotor Wind Streamlines", config.display.show_particles);
        draw_toggle("Show Flight Trajectory Trails", config.display.show_trajectories);
        draw_toggle("Auto-Orbit Camera", config.display.camera_orbit_auto);

        bool inria = (config.arena.cage_preset == CagePreset::MOTION_CAPTURE_CAGE);
        if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(inner_w), 28.0f},
                       TextFormat("Default Arena: %s", inria ? "Indoor Flight Cage (4.6x3.46x1.9m)" : "Standard 3x3x3m Room"),
                       Color{35, 85, 145, 255}, 11)) {
            if (inria) {
                config.arena.cage_preset = CagePreset::STANDARD_ROOM;
                config.arena.width = 3.0f; config.arena.length = 3.0f; config.arena.height = 3.0f;
            } else {
                config.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
                config.arena.width = 4.6f; config.arena.length = 3.46f; config.arena.height = 1.9f;
            }
            swarm.reset(config);
        }
    } else {
        // TAB 4: LIGHTHOUSE CONFIG FLASHER (Drag & Drop .yaml + Scan & Flash by Address)
        namespace fs = std::filesystem;
        if (lh_flash_config_path_.empty()) {
            lh_flash_config_path_ = find_default_lh_config();
        }

        // Drop zone box
        Rectangle drop_box{static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(inner_w), 72.0f};
        DrawRectangleRounded(drop_box, 0.10f, 4, Color{12, 20, 32, 255});
        DrawRectangleRoundedLines(drop_box, 0.10f, 4, 1.5f, Color{0, 195, 245, 190});
        DrawUIText("DRAG & DROP LIGHTHOUSE config.yaml ANYWHERE ONTO SWARMLAB", cx + 14, cy + 12, 11, Color{90, 230, 255, 255});
        std::string cfg_disp = lh_flash_config_path_.empty()
            ? "(No config.yaml loaded — drop a .yaml file onto this window)"
            : ("Active File: " + fs::path(lh_flash_config_path_).filename().string());
        DrawUIText(cfg_disp.c_str(), cx + 14, cy + 36, 12, lh_flash_config_path_.empty() ? Color{255, 165, 70, 255} : Color{110, 245, 165, 255});
        cy += 88;

        // Drone address input box
        DrawUIText("DRONE ADDRESS TO SCAN & FLASH (e.g. b2, b3, 9, 70/9, a3):", cx, cy, 11, Color{255, 195, 55, 255});
        cy += 20;
        int ch = GetCharPressed();
        while (ch > 0) {
            if ((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') || ch == '/' || ch == ':') {
                if (lh_flash_addr_input_.size() < 32) {
                    lh_flash_addr_input_.push_back(static_cast<char>(ch));
                }
            }
            ch = GetCharPressed();
        }
        if (IsKeyPressed(KEY_BACKSPACE) || IsKeyPressedRepeat(KEY_BACKSPACE)) {
            if (!lh_flash_addr_input_.empty()) lh_flash_addr_input_.pop_back();
        }

        Rectangle abox{static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(inner_w - 70), 34.0f};
        DrawRectangleRounded(abox, 0.16f, 4, Color{10, 15, 24, 255});
        DrawRectangleRoundedLines(abox, 0.16f, 4, 1.4f, Color{255, 195, 55, 230});
        bool blink = (std::fmod(GetTime(), 1.0) < 0.55);
        std::string adisp = lh_flash_addr_input_ + (blink ? "|" : "");
        DrawUIText(adisp.c_str(), static_cast<int>(abox.x + 10), static_cast<int>(abox.y + 9), 13, WHITE);
        if (DrawButton(Rectangle{abox.x + abox.width + 6.0f, abox.y, 64.0f, 34.0f}, "CLEAR", Color{55, 65, 85, 255}, 10)) {
            lh_flash_addr_input_.clear();
        }
        cy += 48;

        float half_fw = (inner_w - 10.0f) * 0.5f;
        bool can_flash = !lh_flash_addr_input_.empty() && !lh_flash_config_path_.empty();
        if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_fw, 34.0f},
                       "SCAN & FLASH DRONE",
                       can_flash ? Color{25, 145, 90, 255} : Color{42, 50, 66, 255}, 11) && can_flash) {
            launch_lighthouse_flasher(lh_flash_addr_input_, lh_flash_config_path_, false);
            config.state.export_status_msg = "FLASHING " + lh_flash_addr_input_ + " (SEE FLASHER TERMINAL)";
            config.state.export_status_timer = 4.5f;
        }
        if (DrawButton(Rectangle{static_cast<float>(cx) + half_fw + 10.0f, static_cast<float>(cy), half_fw, 34.0f},
                       "FLASH + MOVE TO CH 80",
                       can_flash ? Color{0, 130, 195, 255} : Color{42, 50, 66, 255}, 11) && can_flash) {
            launch_lighthouse_flasher(lh_flash_addr_input_, lh_flash_config_path_, true);
            config.state.export_status_msg = "FLASHING + MOVING " + lh_flash_addr_input_ + " TO CH 80";
            config.state.export_status_timer = 4.5f;
        }
        cy += 44;
        DrawUIText("Note: Stop the hardware bridge (or close bridge terminal) before flashing so Crazyradio is free.",
                   cx, cy, 10, Color{165, 185, 210, 220});
        cy += 22;

        // Make a config without cfclient: measure the base stations with the drone above, or copy what it stores
        bool has_addr = !lh_flash_addr_input_.empty();
        if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), half_fw, 34.0f},
                       "CREATE CONFIG (MEASURE BASE STATIONS)",
                       has_addr ? Color{120, 85, 175, 255} : Color{42, 50, 66, 255}, 10) && has_addr) {
            launch_lighthouse_geometry_tool("estimate", lh_flash_addr_input_);
            config.state.export_status_msg = "LH GEOMETRY WIZARD FOR " + lh_flash_addr_input_ + " (SEE TERMINAL)";
            config.state.export_status_timer = 4.5f;
        }
        if (DrawButton(Rectangle{static_cast<float>(cx) + half_fw + 10.0f, static_cast<float>(cy), half_fw, 34.0f},
                       "SAVE CONFIG FROM DRONE",
                       has_addr ? Color{95, 75, 140, 255} : Color{42, 50, 66, 255}, 10) && has_addr) {
            launch_lighthouse_geometry_tool("save", lh_flash_addr_input_);
            config.state.export_status_msg = "SAVING LH CONFIG FROM " + lh_flash_addr_input_ + " (SEE TERMINAL)";
            config.state.export_status_timer = 4.5f;
        }
        cy += 40;
        DrawUIText("New files go to hardware/lighthouse_configs/ - drop one here to flash it to other drones.",
                   cx, cy, 10, Color{165, 185, 210, 220});
    }

    int fy = my + mh - 48;
    if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(fy), 195.0f, 32.0f}, "SAVE SETTINGS", Color{25, 140, 85, 255}, 12)) {
        if (SettingsManager::save(config)) {
            config.state.export_status_msg = "Saved settings to swarmlab_settings.json";
        } else {
            config.state.export_status_msg = "Failed to write swarmlab_settings.json";
        }
        config.state.export_status_timer = 3.0f;
        config.display.show_settings_modal = false;
    }
    if (DrawButton(Rectangle{static_cast<float>(cx + 207), static_cast<float>(fy), 185.0f, 32.0f}, "RESET DEFAULTS", Color{110, 65, 40, 255}, 12)) {
        SettingsManager::reset_defaults(config);
        config.state.export_status_msg = "Settings reset to factory defaults";
        config.state.export_status_timer = 2.5f;
    }
    if (DrawButton(Rectangle{static_cast<float>(cx + inner_w - 140), static_cast<float>(fy), 140.0f, 32.0f}, "DONE", Color{45, 58, 80, 255}, 12)) {
        config.display.show_settings_modal = false;
    }
}

void Renderer3D::draw_replay_modal(SimulationConfig& config, Swarm& swarm) {
    DrawRectangle(0, 0, screen_width_, screen_height_, Color{6, 10, 18, 180});

    int mw = 600;
    int mh = 450;
    int mx = (screen_width_ - mw) / 2;
    int my = (screen_height_ - mh) / 2;

    DrawRectangleRounded(Rectangle{static_cast<float>(mx), static_cast<float>(my), static_cast<float>(mw), static_cast<float>(mh)},
                         0.03f, 4, Color{16, 22, 34, 252});
    DrawRectangleRoundedLines(Rectangle{static_cast<float>(mx), static_cast<float>(my), static_cast<float>(mw), static_cast<float>(mh)},
                              0.03f, 4, 1.5f, Color{175, 95, 255, 230});

    DrawUIText("3D CSV FLIGHT REPLAY", mx + 20, my + 16, 16, Color{205, 145, 255, 255});
    DrawUIText("Select any recorded SwarmLab / experiment CSV to scrub in 3D:", mx + 20, my + 38, 11, Color{160, 180, 205, 220});

    if (DrawButton(Rectangle{static_cast<float>(mx + mw - 165), static_cast<float>(my + 14), 78.0f, 26.0f}, "REFRESH", Color{45, 65, 95, 255}, 11)) {
        const char* ad = GetApplicationDirectory();
        replay_files_ = FlightReplayPlayer::discover_csv_files(ad ? ad : "");
        replay_page_ = 0;
    }
    if (DrawButton(Rectangle{static_cast<float>(mx + mw - 78), static_cast<float>(my + 14), 58.0f, 26.0f}, "CLOSE", Color{65, 45, 55, 255}, 11)) {
        config.display.show_replay_modal = false;
        return;
    }

    int cnt_all = static_cast<int>(replay_files_.size());
    int cnt_exp = 0, cnt_vat = 0, cnt_pir = 0;
    for (const auto& p : replay_files_) {
        std::string fn = std::filesystem::path(p).filename().string();
        if (p.find("experiments/") == std::string::npos) cnt_exp++;
        else if (fn.rfind("vat_", 0) == 0) cnt_vat++;
        else cnt_pir++;
    }

    int cx = mx + 20;
    int cy = my + 62;
    int inner_w = mw - 40;

    const char* f_labels[4] = {
        TextFormat("ALL (%d)", cnt_all),
        TextFormat("MY EXPORTS (%d)", cnt_exp),
        TextFormat("VAT (%d)", cnt_vat),
        TextFormat("PIR (%d)", cnt_pir)
    };
    float fw = (inner_w - 18.0f) / 4.0f;
    for (int f = 0; f < 4; ++f) {
        bool act = (replay_filter_ == f);
        if (DrawButton(Rectangle{cx + f * (fw + 6.0f), static_cast<float>(cy), fw, 26.0f}, f_labels[f],
                       act ? Color{125, 65, 195, 255} : Color{32, 40, 58, 255}, 10)) {
            replay_filter_ = f;
            replay_page_ = 0;
        }
    }
    cy += 34;
    DrawLine(cx, cy, cx + inner_w, cy, Color{65, 55, 95, 180});
    cy += 10;

    std::vector<std::string> filtered;
    for (const auto& p : replay_files_) {
        std::string fn = std::filesystem::path(p).filename().string();
        bool is_exp = (p.find("experiments/") == std::string::npos);
        bool is_vat = (!is_exp && fn.rfind("vat_", 0) == 0);
        bool is_pir = (!is_exp && !is_vat);
        if (replay_filter_ == 0 ||
            (replay_filter_ == 1 && is_exp) ||
            (replay_filter_ == 2 && is_vat) ||
            (replay_filter_ == 3 && is_pir)) {
            filtered.push_back(p);
        }
    }

    constexpr int kPerPage = 8;
    int total_pages = std::max(1, static_cast<int>((filtered.size() + kPerPage - 1) / kPerPage));
    replay_page_ = std::clamp(replay_page_, 0, total_pages - 1);
    float wheel = GetMouseWheelMove();
    if (wheel < -0.1f && replay_page_ + 1 < total_pages) replay_page_++;
    if (wheel > 0.1f && replay_page_ > 0) replay_page_--;

    if (filtered.empty()) {
        DrawUIText("No matching CSV recordings in this category.", cx + 10, cy + 24, 12, Color{220, 165, 120, 255});
        DrawUIText("Record your own flight using REC 6-DOF CSV in the top bar.", cx + 10, cy + 48, 11, Color{150, 170, 195, 220});
    } else {
        int start_idx = replay_page_ * kPerPage;
        int end_idx = std::min<int>(static_cast<int>(filtered.size()), start_idx + kPerPage);
        for (int i = start_idx; i < end_idx; ++i) {
            const std::string& fpath = filtered[i];
            std::string fn = std::filesystem::path(fpath).filename().string();
            const char* tag = (fpath.find("experiments/") == std::string::npos) ? "[MY REC] " :
                              (fn.rfind("vat_", 0) == 0) ? "[VAT] " : "[PIR] ";
            std::string label = std::string(tag) + fn;
            bool cur = (config.replay.active && config.replay.loaded_path == fpath);
            Color r_col = cur ? Color{110, 50, 175, 255} : Color{28, 36, 52, 255};
            if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(cy), static_cast<float>(inner_w), 29.0f},
                           label.c_str(), r_col, 11, Color{120, 95, 165, 140})) {
                if (replay_player_.load_csv(fpath)) {
                    config.replay.active = true;
                    config.replay.playing = true;
                    config.replay.current_time = 0.0f;
                    config.replay.duration = replay_player_.duration();
                    config.replay.loaded_path = fpath;
                    config.display.show_replay_modal = false;
                    swarm.clear_particles();
                    swarm.clear_hardware_ground_poses();
                    replay_player_.apply_at_time(0.0f, swarm, config);
                    config.state.export_status_msg = "Replaying: " + fn;
                    config.state.export_status_timer = 3.0f;
                }
            }
            cy += 34;
        }
    }

    int fy = my + mh - 46;
    if (config.replay.active) {
        if (DrawButton(Rectangle{static_cast<float>(cx), static_cast<float>(fy), 185.0f, 30.0f},
                       "EXIT REPLAY -> LIVE", Color{175, 55, 55, 255}, 11)) {
            config.replay.active = false;
            config.display.show_replay_modal = false;
            swarm.reset(config);
        }
    }
    if (total_pages > 1) {
        int px = mx + mw - 235;
        if (DrawButton(Rectangle{static_cast<float>(px), static_cast<float>(fy), 65.0f, 30.0f}, "< PREV", Color{42, 52, 74, 255}, 11)) {
            if (replay_page_ > 0) replay_page_--;
        }
        DrawUIText(TextFormat("%d / %d", replay_page_ + 1, total_pages), px + 76, fy + 8, 12, Color{190, 205, 230, 255});
        if (DrawButton(Rectangle{static_cast<float>(px + 132), static_cast<float>(fy), 65.0f, 30.0f}, "NEXT >", Color{42, 52, 74, 255}, 11)) {
            if (replay_page_ + 1 < total_pages) replay_page_++;
        }
    }
}

void Renderer3D::draw_replay_timeline_bar(SimulationConfig& config, Swarm& swarm) {
    int bar_w = std::min(760, screen_width_ - 390);
    int bar_x = 12;
    int bar_y = screen_height_ - 98;
    int bar_h = 42;

    DrawRectangleRounded(Rectangle{static_cast<float>(bar_x), static_cast<float>(bar_y), static_cast<float>(bar_w), static_cast<float>(bar_h)},
                         0.15f, 4, Color{24, 18, 42, 245});
    DrawRectangleRoundedLines(Rectangle{static_cast<float>(bar_x), static_cast<float>(bar_y), static_cast<float>(bar_w), static_cast<float>(bar_h)},
                              0.15f, 4, 1.2f, Color{175, 95, 255, 235});

    int bx = bar_x + 10;
    int by = bar_y + 7;
    if (DrawButton(Rectangle{static_cast<float>(bx), static_cast<float>(by), 68.0f, 28.0f},
                   config.replay.playing ? "PAUSE" : "PLAY", Color{110, 55, 185, 255}, 11)) {
        config.replay.playing = !config.replay.playing;
    }
    bx += 76;

    float max_t = std::max(0.01f, config.replay.duration);
    int sl_w = std::max(140, bar_w - 310);
    DrawUIText(TextFormat("%.2fs / %.2fs", config.replay.current_time, config.replay.duration),
             bx, bar_y + 5, 10, Color{220, 195, 255, 255});
    Rectangle srec{static_cast<float>(bx), static_cast<float>(bar_y + 20), static_cast<float>(sl_w), 10.0f};
    DrawRectangleRounded(srec, 0.5f, 4, Color{48, 38, 72, 255});
    float norm = std::clamp(config.replay.current_time / max_t, 0.0f, 1.0f);
    DrawRectangleRounded(Rectangle{srec.x, srec.y, srec.width * norm, srec.height}, 0.5f, 4, Color{180, 105, 255, 255});
    DrawCircle(static_cast<int>(srec.x + srec.width * norm), static_cast<int>(srec.y + 5.0f), 6.0f, WHITE);
    Vector2 m = GetUIMousePosition();
    if (!g_modal_block_input && IsMouseButtonDown(MOUSE_BUTTON_LEFT) &&
        CheckCollisionPointRec(m, Rectangle{srec.x - 6, srec.y - 6, srec.width + 12, srec.height + 14})) {
        float u = std::clamp((m.x - srec.x) / srec.width, 0.0f, 1.0f);
        config.replay.current_time = u * max_t;
        replay_player_.apply_at_time(config.replay.current_time, swarm, config);
    }

    int rx = bar_x + bar_w - 220;
    if (DrawButton(Rectangle{static_cast<float>(rx), static_cast<float>(by), 62.0f, 28.0f},
                   TextFormat("%.2gx", config.replay.playback_speed), Color{52, 44, 82, 255}, 11)) {
        config.replay.playback_speed = (config.replay.playback_speed < 0.6f) ? 1.0f :
                                       (config.replay.playback_speed < 1.5f) ? 2.0f : 0.5f;
    }
    if (DrawButton(Rectangle{static_cast<float>(rx + 68), static_cast<float>(by), 140.0f, 28.0f},
                   "EXIT REPLAY -> LIVE", Color{165, 50, 55, 255}, 11)) {
        config.replay.active = false;
        swarm.reset(config);
    }
}

void Renderer3D::draw_save_csv_modal(SimulationConfig& config) {
    namespace fs = std::filesystem;
    DrawRectangle(0, 0, screen_width_, screen_height_, Color{6, 10, 18, 185});

    int mw = 520;
    int mh = 210;
    int mx = (screen_width_ - mw) / 2;
    int my = (screen_height_ - mh) / 2;

    DrawRectangleRounded(Rectangle{static_cast<float>(mx), static_cast<float>(my), static_cast<float>(mw), static_cast<float>(mh)},
                         0.06f, 6, Color{18, 25, 38, 252});
    DrawRectangleRoundedLines(Rectangle{static_cast<float>(mx), static_cast<float>(my), static_cast<float>(mw), static_cast<float>(mh)},
                              0.06f, 6, 1.5f, Color{0, 195, 245, 235});

    DrawUIText("NAME YOUR RECORDED FLIGHT CSV", mx + 20, my + 18, 15, Color{90, 230, 255, 255});
    DrawUIText("Type a descriptive name (e.g. tripod_escort_avoid_ON) and press ENTER:", mx + 20, my + 42, 11, Color{175, 195, 220, 235});

    // Capture keyboard typing directly into csv_name_input_
    int ch = GetCharPressed();
    while (ch > 0) {
        if ((ch >= 'a' && ch <= 'z') || (ch >= 'A' && ch <= 'Z') ||
            (ch >= '0' && ch <= '9') || ch == '_' || ch == '-' || ch == ' ') {
            if (csv_name_input_.size() < 56) {
                csv_name_input_.push_back(ch == ' ' ? '_' : static_cast<char>(ch));
            }
        }
        ch = GetCharPressed();
    }
    if (IsKeyPressed(KEY_BACKSPACE) || IsKeyPressedRepeat(KEY_BACKSPACE)) {
        if (!csv_name_input_.empty()) csv_name_input_.pop_back();
    }

    // Input box + Clear button
    Rectangle box{static_cast<float>(mx + 20), static_cast<float>(my + 68), static_cast<float>(mw - 104), 34.0f};
    DrawRectangleRounded(box, 0.18f, 4, Color{10, 15, 24, 255});
    DrawRectangleRoundedLines(box, 0.18f, 4, 1.4f, Color{0, 210, 255, 240});
    bool blink = (std::fmod(GetTime(), 1.0) < 0.55);
    std::string disp = csv_name_input_ + (blink ? "|" : "");
    DrawUIText(disp.c_str(), static_cast<int>(box.x + 10), static_cast<int>(box.y + 10), 13, Color{240, 248, 255, 255});
    if (DrawButton(Rectangle{box.x + box.width + 6.0f, box.y, 58.0f, 34.0f}, "CLEAR", Color{55, 65, 85, 255}, 10)) {
        csv_name_input_.clear();
    }

    std::string preview = (csv_name_input_.empty() ? "rec_unnamed" : csv_name_input_) + ".csv";
    DrawUIText(TextFormat("File: %s", preview.c_str()), mx + 22, my + 112, 11, Color{140, 235, 175, 225});

    auto do_save = [&]() {
        if (!pending_csv_path_.empty() && fs::exists(pending_csv_path_)) {
            fs::path src(pending_csv_path_);
            std::string clean = csv_name_input_;
            while (!clean.empty() && (clean.front() == '_' || clean.front() == '-')) clean.erase(clean.begin());
            while (!clean.empty() && (clean.back() == '_' || clean.back() == '-')) clean.pop_back();
            if (!clean.empty()) {
                fs::path dst = src.parent_path() / (clean + ".csv");
                if (dst != src) {
                    int suffix = 2;
                    while (fs::exists(dst)) {
                        dst = src.parent_path() / (clean + "_" + std::to_string(suffix++) + ".csv");
                    }
                    std::error_code ec;
                    fs::rename(src, dst, ec);
                    if (!ec) {
                        config.state.active_log_filepath = dst.string();
                    }
                }
            }
            config.state.export_status_msg = "SAVED CSV: " + fs::path(config.state.active_log_filepath).filename().string();
            config.state.export_status_timer = 4.5f;
        }
        show_save_csv_modal_ = false;
        pending_csv_path_.clear();
    };

    float fy = static_cast<float>(my + mh - 50);
    if (DrawButton(Rectangle{static_cast<float>(mx + 20), fy, 118.0f, 32.0f}, "SAVE (ENTER)", Color{30, 145, 85, 255}, 11) ||
        IsKeyPressed(KEY_ENTER) || IsKeyPressed(KEY_KP_ENTER)) {
        do_save();
        return;
    }
#if defined(__EMSCRIPTEN__)
    if (DrawButton(Rectangle{static_cast<float>(mx + 146), fy, 122.0f, 32.0f}, "SAVE & DOWNLOAD", Color{0, 135, 195, 255}, 10)) {
        do_save();
        download_csv_in_browser(config.state.active_log_filepath);
        config.state.export_status_msg = "CSV SAVED & DOWNLOADED TO BROWSER";
        config.state.export_status_timer = 4.5f;
        return;
    }
#else
    if (DrawButton(Rectangle{static_cast<float>(mx + 146), fy, 122.0f, 32.0f}, "SAVE & PLOT", Color{0, 135, 195, 255}, 11)) {
        do_save();
        launch_flight_report_plotter(config.state.active_log_filepath);
        config.state.export_status_msg = "SAVED & GENERATING 4-PANEL PLOT...";
        config.state.export_status_timer = 4.5f;
        return;
    }
#endif
    if (DrawButton(Rectangle{static_cast<float>(mx + 276), fy, 126.0f, 32.0f}, "DEFAULT (ESC)", Color{48, 60, 82, 255}, 11) ||
        IsKeyPressed(KEY_ESCAPE)) {
        config.state.export_status_msg = "SAVED CSV: " + fs::path(pending_csv_path_).filename().string();
        config.state.export_status_timer = 4.0f;
        show_save_csv_modal_ = false;
        pending_csv_path_.clear();
        return;
    }
    if (DrawButton(Rectangle{static_cast<float>(mx + 410), fy, 90.0f, 32.0f}, "DISCARD", Color{155, 42, 42, 255}, 11)) {
        if (!pending_csv_path_.empty()) {
            std::error_code ec;
            fs::remove(pending_csv_path_, ec);
        }
        config.state.export_status_msg = "RECORDING DISCARDED";
        config.state.export_status_timer = 3.0f;
        show_save_csv_modal_ = false;
        pending_csv_path_.clear();
        return;
    }
}

} // namespace swarm
