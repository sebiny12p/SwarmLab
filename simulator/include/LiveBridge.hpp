#pragma once

#include <string>
#include <memory>
#include <cstdint>

namespace swarm {

class Swarm;
struct SimulationConfig;

/**
 * @brief Manages non-blocking UDP telemetry streaming for Hardware-in-the-Loop (HIL)
 *        or external digital-twin visualization.
 * 
 * Uses standard BSD/Winsock UDP sockets with zero external dependencies.
 * Streams drone positions, velocities, lead status, and aerodynamic wake alerts.
 */
class LiveBridge {
public:
    LiveBridge();
    ~LiveBridge();

    // Non-copyable, movable
    LiveBridge(const LiveBridge&) = delete;
    LiveBridge& operator=(const LiveBridge&) = delete;
    LiveBridge(LiveBridge&&) noexcept;
    LiveBridge& operator=(LiveBridge&&) noexcept;

    /**
     * @brief Initialize UDP socket and configure destination endpoint.
     */
    bool init(const std::string& ip = "127.0.0.1", int port = 9090);

    /**
     * @brief Close socket and release network resources.
     */
    void close();

    /**
     * @brief Formats and transmits high-frequency UDP telemetry packet if bridge is enabled.
     * @param swarm The active swarm containing drone states
     * @param config Simulation configuration and timing
     * @param dt Frame delta time
     */
    void broadcast_telemetry(const Swarm& swarm, SimulationConfig& config, float dt);

    /**
     * @brief Polls non-blocking UDP feedback port (9091) for real-world drone coordinates
     *        from the hardware bridge and syncs simulated drones to their real room locations.
     */
    void poll_hardware_feedback(Swarm& swarm, SimulationConfig& config, float dt);

    [[nodiscard]] bool is_active() const;
    [[nodiscard]] uint64_t packets_sent() const;
    [[nodiscard]] float broadcast_rate() const;

private:
    struct Impl;
    std::unique_ptr<Impl> impl_;
};

} // namespace swarm
