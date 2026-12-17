#if defined(__EMSCRIPTEN__)
#include "LiveBridge.hpp"
#include "Swarm.hpp"
#include "SimulationConfig.hpp"

namespace swarm {

struct LiveBridge::Impl {};

LiveBridge::LiveBridge() : impl_(std::make_unique<Impl>()) {}
LiveBridge::~LiveBridge() = default;
LiveBridge::LiveBridge(LiveBridge&&) noexcept = default;
LiveBridge& LiveBridge::operator=(LiveBridge&&) noexcept = default;

bool LiveBridge::init(const std::string&, int) { return false; }
void LiveBridge::close() {}
void LiveBridge::broadcast_telemetry(const Swarm&, SimulationConfig&, float) {}
void LiveBridge::poll_hardware_feedback(Swarm&, SimulationConfig&, float) {}
bool LiveBridge::is_active() const { return false; }
uint64_t LiveBridge::packets_sent() const { return 0; }
float LiveBridge::broadcast_rate() const { return 0.0f; }

} // namespace swarm

#else
#if defined(_WIN32)
    #ifndef NOMINMAX
    #define NOMINMAX
    #endif
    #ifndef WIN32_LEAN_AND_MEAN
    #define WIN32_LEAN_AND_MEAN
    #endif
    #ifndef NOGDI
    #define NOGDI
    #endif
    #ifndef NOUSER
    #define NOUSER
    #endif
    #include <winsock2.h>
    #include <ws2tcpip.h>
    #undef Rectangle
    #undef CloseWindow
    #undef ShowCursor
    using SocketType = SOCKET;
    constexpr SocketType INVALID_SOCKET_VAL = INVALID_SOCKET;
#else
    #include <sys/types.h>
    #include <sys/socket.h>
    #include <netinet/in.h>
    #include <arpa/inet.h>
    #include <unistd.h>
    #include <fcntl.h>
    using SocketType = int;
    constexpr SocketType INVALID_SOCKET_VAL = -1;
#endif

#include "LiveBridge.hpp"
#include "Swarm.hpp"
#include "SimulationConfig.hpp"

#include <iostream>
#include <sstream>
#include <iomanip>
#include <cstring>
#include <algorithm>
#include <cmath>

namespace swarm {

struct LiveBridge::Impl {
    SocketType sock = INVALID_SOCKET_VAL;
    sockaddr_in dest_addr{};
    bool initialized = false;
    SocketType fb_sock = INVALID_SOCKET_VAL;
    bool fb_initialized = false;
    float fb_timeout_timer = 0.0f;
    int last_sync_session = -1;
    int last_n_heavy_quad = -1;
    int last_n_bolt = -1;
    int last_n_cf = -1;
    bool tripod_auto_enabled = false;
    uint64_t packets_sent = 0;
    float time_accumulator = 0.0f;
    float rate_calc_timer = 0.0f;
    uint32_t packets_this_second = 0;
    float current_rate = 0.0f;

    Impl() {
#if defined(_WIN32)
        WSADATA wsa;
        WSAStartup(MAKEWORD(2, 2), &wsa);
#endif
    }

    ~Impl() {
        cleanup();
#if defined(_WIN32)
        WSACleanup();
#endif
    }

    void close_tx_sock() {
        if (sock != INVALID_SOCKET_VAL) {
#if defined(_WIN32)
            closesocket(sock);
#else
            ::close(sock);
#endif
            sock = INVALID_SOCKET_VAL;
        }
        initialized = false;
    }

    void cleanup() {
        close_tx_sock();
        if (fb_sock != INVALID_SOCKET_VAL) {
#if defined(_WIN32)
            closesocket(fb_sock);
#else
            ::close(fb_sock);
#endif
            fb_sock = INVALID_SOCKET_VAL;
        }
        fb_initialized = false;
    }
};

LiveBridge::LiveBridge() : impl_(std::make_unique<Impl>()) {}

LiveBridge::~LiveBridge() = default;

LiveBridge::LiveBridge(LiveBridge&&) noexcept = default;
LiveBridge& LiveBridge::operator=(LiveBridge&&) noexcept = default;

bool LiveBridge::init(const std::string& ip, int port) {
    if (!impl_) impl_ = std::make_unique<Impl>();
    impl_->close_tx_sock();

    impl_->sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (impl_->sock == INVALID_SOCKET_VAL) {
        std::cerr << "[LiveBridge] Error: Failed to create UDP socket." << std::endl;
        return false;
    }
#if defined(_WIN32)
    SetHandleInformation(reinterpret_cast<HANDLE>(impl_->sock), HANDLE_FLAG_INHERIT, 0);
#endif

    // Configure non-blocking or standard datagram socket
    std::memset(&impl_->dest_addr, 0, sizeof(impl_->dest_addr));
    impl_->dest_addr.sin_family = AF_INET;
    impl_->dest_addr.sin_port = htons(static_cast<uint16_t>(port));

    if (inet_pton(AF_INET, ip.c_str(), &impl_->dest_addr.sin_addr) <= 0) {
        std::cerr << "[LiveBridge] Error: Invalid IP address: " << ip << std::endl;
        impl_->cleanup();
        return false;
    }

    impl_->initialized = true;
    impl_->packets_sent = 0;
    impl_->time_accumulator = 0.0f;
    std::cout << "[LiveBridge] Initialized UDP broadcast -> " << ip << ":" << port << std::endl;
    return true;
}

void LiveBridge::close() {
    if (impl_) {
        impl_->cleanup();
    }
}

bool LiveBridge::is_active() const {
    return impl_ && impl_->initialized;
}

uint64_t LiveBridge::packets_sent() const {
    return impl_ ? impl_->packets_sent : 0;
}

float LiveBridge::broadcast_rate() const {
    return impl_ ? impl_->current_rate : 0.0f;
}

void LiveBridge::broadcast_telemetry(const Swarm& swarm, SimulationConfig& config, float dt) {
    if (config.bridge.restart_requested) {
        config.bridge.restart_requested = false;
        if (!is_active()) {
            init(config.bridge.target_ip, config.bridge.target_port);
        }
        if (is_active()) {
            std::string rst = "{\"hil_cmd\":\"RESTART\",\"hil_seq\":" + std::to_string(++config.bridge.hil_cmd_seq) + ",\"drones\":[]}\n";
            for (int k = 0; k < 3; ++k) {
                sendto(impl_->sock, rst.c_str(), static_cast<int>(rst.size()), 0,
                       reinterpret_cast<const sockaddr*>(&impl_->dest_addr), sizeof(impl_->dest_addr));
            }
        }
        impl_->last_sync_session = -1;
        config.bridge.hardware_synced = false;
        config.bridge.synced_drone_count = 0;
        config.bridge.hil_cmd = HILFlightCommand::GROUND;
        return;
    }

    if (!config.bridge.enabled) {
        return;
    }

    if (!is_active()) {
        if (!init(config.bridge.target_ip, config.bridge.target_port)) {
            config.bridge.enabled = false;
            return;
        }
    }

    impl_->time_accumulator += dt;
    impl_->rate_calc_timer += dt;
    if (impl_->rate_calc_timer >= 1.0f) {
        impl_->current_rate = static_cast<float>(impl_->packets_this_second) / impl_->rate_calc_timer;
        impl_->packets_this_second = 0;
        impl_->rate_calc_timer = 0.0f;
    }

    float send_interval = 1.0f / std::max(1.0f, config.bridge.broadcast_rate_hz);
    if (impl_->time_accumulator < send_interval) {
        return;
    }
    impl_->time_accumulator -= send_interval;

    // Build compact JSON telemetry packet
    std::ostringstream oss;
    oss << std::fixed << std::setprecision(4);

    const char* hil_cmd_str = (config.bridge.hil_cmd == HILFlightCommand::ESTOP) ? "ESTOP" :
                              (config.bridge.hil_cmd == HILFlightCommand::FLY)   ? "FLY" :
                              (config.bridge.hil_cmd == HILFlightCommand::LAND)  ? "LAND" : "GROUND";

    oss << "{\"t\":" << config.state.current_time
        << ",\"lead_id\":" << config.display.leader_drone_id
        << ",\"mode\":" << static_cast<int>(config.flocking.formation_mode)
        << ",\"hil_cmd\":\"" << hil_cmd_str << "\""
        << ",\"hil_seq\":" << config.bridge.hil_cmd_seq
        << ",\"tripod_thrust\":" << static_cast<int>(std::clamp(config.virtual_obstacle.tripod_thrust, 0.0f, 38000.0f))
        << ",\"rth_land\":" << (config.bridge.return_to_home_land ? 1 : 0)
        << ",\"land_one\":\"" << config.bridge.land_single_hw_label << "\""
        << ",\"land_one_seq\":" << config.bridge.land_single_seq
        << ",\"mirror\":" << (config.bridge.mirror_stream ? 1 : 0)
        << ",\"drones\":[";

    const auto& drones = swarm.drones();
    for (size_t i = 0; i < drones.size(); ++i) {
        const auto& d = drones[i];
        const char* type_str = (d.type() == DroneType::HEAVY_QUAD) ? "HEAVY_QUAD" :
                               (d.type() == DroneType::BOLT)  ? "BOLT" : "CF";

        // Realistic HTC Vive Lighthouse optical tracking noise (sigma ~ 2.0mm)
        // Replicates physical cage sensor data processed by hardware/utils/PositionFilter.py
        float seed = static_cast<float>(d.id() * 100) + static_cast<float>(impl_->packets_sent);
        float j_x = std::sin(seed * 1.37f) * 0.0020f;
        float j_y = std::cos(seed * 2.19f) * 0.0018f;
        float j_z = std::sin(seed * 3.81f) * 0.0020f;

        float out_x = d.position().x + j_x;
        float out_y = d.position().y + j_y;
        float out_z = d.position().z + j_z;

        oss << "{\"id\":" << d.id()
            << ",\"type\":\"" << type_str << "\""
            << ",\"x\":" << out_x
            << ",\"y\":" << out_y
            << ",\"z\":" << out_z
            << ",\"vx\":" << d.velocity().x
            << ",\"vy\":" << d.velocity().y
            << ",\"vz\":" << d.velocity().z
            << ",\"in_wake\":" << (d.is_in_wake() ? 1 : 0);
        if (config.bridge.mirror_stream) {
            // Commanded velocity computed on the mirrored (real) pose; mir=0 tells the bridge to hold that drone
            Vec3 c = swarm.mirror_cmd_velocity(d.id());
            oss << ",\"mir\":" << (swarm.is_mirrored(d.id()) ? 1 : 0)
                << ",\"cvx\":" << c.x
                << ",\"cvy\":" << c.y
                << ",\"cvz\":" << c.z;
        }
        oss << "}";

        if (i + 1 < drones.size()) {
            oss << ",";
        }
    }
    oss << "]}\n";

    std::string payload = oss.str();

    int res = sendto(impl_->sock, payload.c_str(), static_cast<int>(payload.size()), 0,
                     reinterpret_cast<const sockaddr*>(&impl_->dest_addr), sizeof(impl_->dest_addr));

    if (res > 0) {
        impl_->packets_sent++;
        impl_->packets_this_second++;
        config.bridge.packets_sent = impl_->packets_sent;
    }
}


namespace {
bool extract_json_float(const std::string& obj, const char* key, float& out) {
    std::string pat = std::string("\"") + key + "\":";
    size_t pos = obj.find(pat);
    if (pos == std::string::npos) return false;
    pos += pat.size();
    while (pos < obj.size() && (obj[pos] == ' ' || obj[pos] == '\t')) ++pos;
    try {
        size_t consumed = 0;
        out = std::stof(obj.substr(pos), &consumed);
        return consumed > 0;
    } catch (...) {
        return false;
    }
}

bool extract_json_int(const std::string& obj, const char* key, int& out) {
    float f = 0.0f;
    if (!extract_json_float(obj, key, f)) return false;
    out = static_cast<int>(std::lround(f));
    return true;
}

bool extract_json_string(const std::string& obj, const char* key, std::string& out) {
    std::string pat = std::string("\"") + key + "\"";
    size_t pos = obj.find(pat);
    if (pos == std::string::npos) return false;
    pos = obj.find(':', pos + pat.size());
    if (pos == std::string::npos) return false;
    size_t q1 = obj.find('"', pos + 1);
    if (q1 == std::string::npos) return false;
    size_t q2 = obj.find('"', q1 + 1);
    if (q2 == std::string::npos) return false;
    out = obj.substr(q1 + 1, q2 - q1 - 1);
    return true;
}
} // anonymous namespace

void LiveBridge::poll_hardware_feedback(Swarm& swarm, SimulationConfig& config, float dt) {
    if (!impl_) impl_ = std::make_unique<Impl>();

    if (!impl_->fb_initialized) {
        impl_->fb_sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (impl_->fb_sock != INVALID_SOCKET_VAL) {
#if defined(_WIN32)
            SetHandleInformation(reinterpret_cast<HANDLE>(impl_->fb_sock), HANDLE_FLAG_INHERIT, 0);
#else
            int reuse = 1;
            setsockopt(impl_->fb_sock, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&reuse), sizeof(reuse));
#endif
            sockaddr_in bind_addr{};
            bind_addr.sin_family = AF_INET;
            bind_addr.sin_port = htons(static_cast<uint16_t>(config.bridge.feedback_port));
            bind_addr.sin_addr.s_addr = INADDR_ANY;
            int bind_res = bind(impl_->fb_sock, reinterpret_cast<const sockaddr*>(&bind_addr), sizeof(bind_addr));
            if (bind_res != 0 && config.bridge.feedback_port != 9092) {
                config.bridge.feedback_port = 9092;
                bind_addr.sin_port = htons(static_cast<uint16_t>(9092));
                bind_res = bind(impl_->fb_sock, reinterpret_cast<const sockaddr*>(&bind_addr), sizeof(bind_addr));
            }
            if (bind_res == 0) {
#if defined(_WIN32)
                u_long mode = 1;
                ioctlsocket(impl_->fb_sock, FIONBIO, &mode);
#else
                int flags = fcntl(impl_->fb_sock, F_GETFL, 0);
                fcntl(impl_->fb_sock, F_SETFL, flags | O_NONBLOCK);
#endif
                impl_->fb_initialized = true;
            } else {
#if defined(_WIN32)
                closesocket(impl_->fb_sock);
#else
                ::close(impl_->fb_sock);
#endif
                impl_->fb_sock = INVALID_SOCKET_VAL;
            }
        }
    }

    if (impl_->fb_timeout_timer > 0.0f) {
        impl_->fb_timeout_timer -= dt;
        if (impl_->fb_timeout_timer <= 0.0f) {
            config.bridge.hardware_synced = false;
            config.bridge.synced_drone_count = 0;
            config.bridge.hw_taking_off = false;
            impl_->last_sync_session = -1;
        }
    }

    if (!impl_->fb_initialized) return;

    char buf[4096];
    std::string latest_pkt;
    while (true) {
        int n = recvfrom(impl_->fb_sock, buf, sizeof(buf) - 1, 0, nullptr, nullptr);
        if (n <= 0) break;
        buf[n] = '\0';
        latest_pkt.assign(buf, n);
    }

    if (latest_pkt.empty()) return;
    if (latest_pkt.find("\"SYNC_POS\"") == std::string::npos) return;

    std::string phase_str, reason_str;
    extract_json_string(latest_pkt, "phase", phase_str);
    extract_json_string(latest_pkt, "reason", reason_str);
    bool is_ground_phase = (phase_str == "GROUND" || phase_str == "SAFETY_LANDED");
    config.bridge.hw_taking_off = (phase_str == "TAKING_OFF");
    if (phase_str == "SAFETY_LANDED" && config.bridge.hil_cmd == HILFlightCommand::FLY) {
        config.bridge.hil_cmd = HILFlightCommand::LAND;
        config.state.export_status_msg = reason_str.empty()
            ? "BRIDGE AUTO-LANDED (BATTERY / GEOFENCE)"
            : ("AUTO-LAND: " + reason_str);
        config.state.export_status_timer = 8.0f;
    }

    int session_id = 0, n_heavy_quad = 0, n_bolt = 0, n_cf = 0;
    bool has_counts = extract_json_int(latest_pkt, "n_heavy_quad", n_heavy_quad) &&
                      extract_json_int(latest_pkt, "n_bolt", n_bolt) &&
                      extract_json_int(latest_pkt, "n_cf", n_cf);
    extract_json_int(latest_pkt, "session", session_id);

    size_t dr_key = latest_pkt.find("\"drones\"");
    if (dr_key == std::string::npos) return;
    size_t arr_start = latest_pkt.find('[', dr_key);
    if (arr_start == std::string::npos) return;

    // Reset & respawn exact connected drone counts/types when a new bridge session connects or composition changes
    if (has_counts && (session_id != impl_->last_sync_session ||
                       n_heavy_quad != impl_->last_n_heavy_quad ||
                       n_bolt != impl_->last_n_bolt ||
                       n_cf != impl_->last_n_cf)) {
        impl_->last_sync_session = session_id;
        impl_->last_n_heavy_quad = n_heavy_quad;
        impl_->last_n_bolt = n_bolt;
        impl_->last_n_cf = n_cf;

        if (config.arena.cage_preset != CagePreset::MOTION_CAPTURE_CAGE) {
            config.arena.cage_preset = CagePreset::MOTION_CAPTURE_CAGE;
            config.arena.width = 4.6f;
            config.arena.length = 3.46f;
            config.arena.height = 1.9f;
            swarm.arena().set_config(config.arena);
        }

        config.crossing_scenario.mode = ScenarioMode::INTERACTIVE_SWARM;
        config.fleet.num_heavy_quad = n_heavy_quad;
        config.fleet.num_bolt = n_bolt;
        config.fleet.num_crazyflie = n_cf;
        swarm.clear_hardware_ground_poses();
        swarm.set_fleet_counts(n_heavy_quad, n_bolt, n_cf, config.bridge.hil_cmd != HILFlightCommand::FLY);
        if (!swarm.drones().empty()) {
            config.display.selected_drone_id = swarm.drones().front().id();
            config.display.leader_drone_id = swarm.drones().front().id();
        }
        std::ostringstream msg_ss;
        msg_ss << "FLEET SYNCED: " << n_cf << " CF, " << n_bolt << " BOLT, " << n_heavy_quad << " HEAVY_QUAD";
        config.state.export_status_msg = msg_ss.str();
        config.state.export_status_timer = 4.0f;
    }

    int synced_valid = 0;
    size_t pos = arr_start + 1;
    while (true) {
        size_t o_start = latest_pkt.find('{', pos);
        size_t arr_end = latest_pkt.find(']', pos);
        if (o_start == std::string::npos || (arr_end != std::string::npos && o_start > arr_end)) break;
        size_t o_end = latest_pkt.find('}', o_start);
        if (o_end == std::string::npos) break;

        std::string obj = latest_pkt.substr(o_start, o_end - o_start + 1);
        int slot = 0, lh_ok = 0;
        float x = 0.0f, y = 0.05f, z = 0.0f, vbat = 0.0f;
        std::string hw_label, type_str = "CF";

        bool has_pos = extract_json_float(obj, "x", x) &&
                       extract_json_float(obj, "y", y) &&
                       extract_json_float(obj, "z", z);
        extract_json_int(obj, "slot", slot);
        extract_json_int(obj, "lh_ok", lh_ok);
        extract_json_float(obj, "vbat", vbat);
        extract_json_string(obj, "label", hw_label);
        extract_json_string(obj, "type", type_str);

        DroneType dtype = DroneType::CRAZYFLIE;
        if (type_str == "BOLT") dtype = DroneType::BOLT;
        else if (type_str == "HEAVY_QUAD") dtype = DroneType::HEAVY_QUAD;

        if (has_pos) {
            if (lh_ok == 1) synced_valid++;
            bool hold = is_ground_phase && (config.bridge.hil_cmd != HILFlightCommand::FLY);
            swarm.apply_hardware_ground_pose(dtype, slot, Vec3{x, y, z}, hold, hw_label, (lh_ok == 1), vbat);
        }
        pos = o_end + 1;
    }

    // Auto-sync real anchored tripod HEAVY_QUAD (e.g. 0xA3) onto the Virtual Heavy Quad on Tripod obstacle
    size_t tr_key = latest_pkt.find("\"tripod\"");
    if (tr_key != std::string::npos) {
        size_t tr_start = latest_pkt.find('{', tr_key);
        size_t tr_end = (tr_start != std::string::npos) ? latest_pkt.find('}', tr_start) : std::string::npos;
        if (tr_start != std::string::npos && tr_end != std::string::npos) {
            std::string tr_obj = latest_pkt.substr(tr_start, tr_end - tr_start + 1);
            float tx = 0.0f, ty = 1.0f, tz = 0.0f;
            int tr_lh_ok = 0, tr_motors = 0;
            bool has_tr_pos = extract_json_float(tr_obj, "x", tx) &&
                              extract_json_float(tr_obj, "y", ty) &&
                              extract_json_float(tr_obj, "z", tz);
            extract_json_int(tr_obj, "lh_ok", tr_lh_ok);
            extract_json_int(tr_obj, "motors_on", tr_motors);
            if (!impl_->tripod_auto_enabled) {
                config.virtual_obstacle.enabled = true;
                impl_->tripod_auto_enabled = true;
            }
            if (config.virtual_obstacle.enabled) {
                config.virtual_obstacle.motors_on = (tr_motors == 1);
                if (has_tr_pos && tr_lh_ok == 1) {
                    config.virtual_obstacle.x = tx;
                    config.virtual_obstacle.y = std::clamp(ty, 0.40f, 1.55f);
                    config.virtual_obstacle.z = tz;
                }
            }
        }
    }

    config.bridge.hardware_synced = (synced_valid > 0);
    config.bridge.synced_drone_count = synced_valid;
    impl_->fb_timeout_timer = 2.0f;
}

} // namespace swarm
#endif // __EMSCRIPTEN__