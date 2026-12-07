#pragma once

#include "Vec3.hpp"
#include "SimulationConfig.hpp"
#include <algorithm>

namespace swarm {

class Arena {
public:
    explicit Arena(const ArenaConfig& config = ArenaConfig{}) : config_(config) {}

    void set_config(const ArenaConfig& config) { config_ = config; }
    [[nodiscard]] const ArenaConfig& config() const { return config_; }

    [[nodiscard]] float min_x() const { return -config_.width * 0.5f; }
    [[nodiscard]] float max_x() const { return config_.width * 0.5f; }
    [[nodiscard]] float min_y() const { return 0.04f; } // Physical floor height (m)
    [[nodiscard]] float max_y() const { return config_.height; }
    [[nodiscard]] float min_z() const { return -config_.length * 0.5f; }
    [[nodiscard]] float max_z() const { return config_.length * 0.5f; }

    // Calculates soft repelling steering force when near any wall, floor, or ceiling
    [[nodiscard]] Vec3 compute_boundary_force(const Vec3& pos, const Vec3& vel) const {
        Vec3 force{0.0f, 0.0f, 0.0f};
        float min_dim = std::min({config_.width, config_.length, config_.height});
        float margin = std::clamp(min_dim * 0.15f, 0.15f, config_.soft_margin);
        float strength = config_.wall_repulsion;

        // X boundaries
        if (pos.x < min_x() + margin) {
            float dist = (pos.x - min_x());
            float factor = 1.0f - std::max(0.0f, dist) / margin;
            force.x += strength * factor * factor;
        } else if (pos.x > max_x() - margin) {
            float dist = (max_x() - pos.x);
            float factor = 1.0f - std::max(0.0f, dist) / margin;
            force.x -= strength * factor * factor;
        }

        // Y boundaries (Floor & Ceiling): gentle floor cushion only when not falling fast (allows real downwash crashes)
        if (pos.y < 0.28f && vel.y > -0.55f) {
            float factor = 1.0f - std::max(0.0f, pos.y - min_y()) / 0.24f;
            force.y += strength * 0.45f * factor * factor;
        } else if (pos.y > max_y() - margin) {
            float dist = (max_y() - pos.y);
            float factor = 1.0f - std::max(0.0f, dist) / margin;
            force.y -= strength * factor * factor;
        }

        // Z boundaries
        if (pos.z < min_z() + margin) {
            float dist = (pos.z - min_z());
            float factor = 1.0f - std::max(0.0f, dist) / margin;
            force.z += strength * factor * factor;
        } else if (pos.z > max_z() - margin) {
            float dist = (max_z() - pos.z);
            float factor = 1.0f - std::max(0.0f, dist) / margin;
            force.z -= strength * factor * factor;
        }

        return force;
    }

    // Hard clamp to prevent escaping
    void clamp_position(Vec3& pos, Vec3& vel) const {
        if (pos.x < min_x()) { pos.x = min_x(); vel.x = std::abs(vel.x) * 0.2f; }
        if (pos.x > max_x()) { pos.x = max_x(); vel.x = -std::abs(vel.x) * 0.2f; }
        if (pos.y < min_y()) { pos.y = min_y(); vel.y = std::abs(vel.y) * 0.2f; }
        if (pos.y > max_y()) { pos.y = max_y(); vel.y = -std::abs(vel.y) * 0.2f; }
        if (pos.z < min_z()) { pos.z = min_z(); vel.z = std::abs(vel.z) * 0.2f; }
        if (pos.z > max_z()) { pos.z = max_z(); vel.z = -std::abs(vel.z) * 0.2f; }
    }

private:
    ArenaConfig config_;
};

} // namespace swarm
