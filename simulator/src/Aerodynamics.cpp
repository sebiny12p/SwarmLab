#include "Aerodynamics.hpp"
#include <cmath>
#include <algorithm>

namespace swarm {

AirflowParticleSystem::AirflowParticleSystem() : rng_(42) {
    particles_.reserve(MAX_PARTICLES);
}

void AirflowParticleSystem::clear() {
    particles_.clear();
}

void AirflowParticleSystem::update(float dt, const std::vector<Drone>& drones, const Arena& arena) {
    std::uniform_real_distribution<float> dis_angle(0.0f, 6.2831853f);
    std::uniform_real_distribution<float> dis_norm(0.0f, 1.0f);
    std::uniform_real_distribution<float> dis_speed(0.75f, 1.18f);
    std::uniform_real_distribution<float> dis_life(0.40f, 0.80f);

    // 1. Spawn airflow streamline particles directly from each of the 4 spinning propellers ("windmills")
    for (const auto& drone : drones) {
        const auto& prof = drone.profile();
        if (prof.downwash_reach <= 0.0f) continue;

        // Grounded or motors off/spooled down: rotors are not producing slipstream particles
        float omega_ratio = (prof.hover_omega_rad_s > 1e-3f) ? (drone.propeller_omega_rad_s() / prof.hover_omega_rad_s) : 0.0f;
        float w0 = drone.slipstream_velocity_w0();
        if (omega_ratio < 0.25f || w0 < 0.5f || (drone.position().y <= 0.07f && omega_ratio < 0.85f)) continue;

        auto rotor_centers = drone.visual_rotor_positions();
        Vec3 up_axis = drone.body_up_axis();
        Vec3 thrust_down_dir = -up_axis; // Wind shoots opposite to tilted rotor thrust axis

        float visual_rotor_rad = prof.visual_radius * 0.72f;
        int particles_per_rotor = (drone.type() == DroneType::HEAVY_QUAD) ? 2 : 1;

        for (int m = 0; m < 4; ++m) {
            const Vec3& r_center = rotor_centers[m];
            // Alternating CW / CCW propeller rotation direction for X-quadrotor
            float rot_sign = (m % 2 == 0) ? 1.0f : -1.0f;

            for (int k = 0; k < particles_per_rotor; ++k) {
                if (particles_.size() >= MAX_PARTICLES) break;

                float ang = dis_angle(rng_);
                // Concentrate particles near the blade tips (0.25 * R_p to 1.0 * R_p)
                float rad_frac = 0.25f + 0.75f * std::sqrt(dis_norm(rng_));
                float rad = rad_frac * visual_rotor_rad;

                AirflowParticle p;
                // Spawn directly inside the m-th propeller disk
                p.position = Vec3{
                    r_center.x + rad * std::cos(ang),
                    r_center.y - 0.015f,
                    r_center.z + rad * std::sin(ang)
                };

                // Particle velocity scaled by explainable slipstream velocity w_0(omega_p)
                float down_spd = std::clamp(w0 * 0.45f, 0.5f, 12.5f) * dis_speed(rng_);
                float swirl = ((drone.type() == DroneType::HEAVY_QUAD) ? 1.6f : 0.9f) * rot_sign;

                // Outward tip-vortex expansion from the rotor center
                Vec3 from_drone_center = p.position - drone.position();
                from_drone_center.y = 0.0f;

                p.velocity = thrust_down_dir * down_spd + Vec3{
                    -std::sin(ang) * swirl + from_drone_center.x * 1.3f,
                    0.0f,
                    std::cos(ang) * swirl + from_drone_center.z * 1.3f
                };

                p.max_life = dis_life(rng_) * 0.72f;
                p.life = p.max_life;
                p.base_color = (drone.type() == DroneType::HEAVY_QUAD) ? Color{255, 105, 45, 165} :
                               (drone.type() == DroneType::BOLT)  ? Color{55, 205, 255, 145} :
                                                                    Color{110, 240, 150, 115};

                particles_.push_back(p);
            }
        }
    }

    // 2. Advance physics for all active airflow particles
    for (auto it = particles_.begin(); it != particles_.end(); ) {
        it->life -= dt;
        if (it->life <= 0.0f) {
            it = particles_.erase(it);
            continue;
        }

        // Smooth turbulent jet deceleration & radial spreading in mid-air
        if (it->position.y > 0.045f) {
            float air_damp = std::max(0.0f, 1.0f - 1.15f * dt);
            it->velocity.y *= air_damp;
            it->velocity.x *= (1.0f + 0.35f * dt);
            it->velocity.z *= (1.0f + 0.35f * dt);
        }
        it->position += it->velocity * dt;

        // Ground impingement outwash (smooth wall-jet along floor without runaway acceleration)
        if (it->position.y <= 0.035f) {
            it->position.y = 0.035f;
            if (it->velocity.y < -0.5f) {
                float h_spd = std::hypot(it->velocity.x, it->velocity.z);
                float boost = std::min(3.2f, std::abs(it->velocity.y) * 0.42f);
                if (h_spd > 0.05f) {
                    float target_h = std::min(4.2f, h_spd + boost);
                    it->velocity.x *= (target_h / h_spd);
                    it->velocity.z *= (target_h / h_spd);
                }
            }
            it->velocity.y = 0.0f;
            float floor_damp = std::max(0.0f, 1.0f - 2.2f * dt);
            it->velocity.x *= floor_damp;
            it->velocity.z *= floor_damp;
        }

        if (it->position.x < arena.min_x() || it->position.x > arena.max_x() ||
            it->position.z < arena.min_z() || it->position.z > arena.max_z() ||
            it->position.y > arena.max_y()) {
            it = particles_.erase(it);
            continue;
        }

        ++it;
    }
}

void AirflowParticleSystem::render() const {
    for (const auto& p : particles_) {
        float alpha = std::clamp(p.life / p.max_life, 0.0f, 1.0f);
        Color col = p.base_color;
        col.a = static_cast<unsigned char>(alpha * alpha * p.base_color.a);

        Vec3 tail = p.position - p.velocity.clamped(3.6f) * 0.015f;
        DrawLine3D(tail, p.position, col);
        DrawPoint3D(p.position, col);
    }
}

float Aerodynamics::get_wake_radius_at_depth(float depth, const DroneProfile& profile) {
    if (depth <= 0.0f || profile.downwash_reach <= 0.0f) return 0.0f;
    return profile.downwash_radius_top + depth * profile.downwash_expansion_tan;
}

bool Aerodynamics::is_point_in_wake(const Vec3& pt, const Drone& generator) {
    const auto& prof = generator.profile();
    if (prof.downwash_reach <= 0.0f) return false;

    float depth = generator.position().y - pt.y;
    if (depth <= 0.03f || depth > prof.downwash_reach) return false;

    float r_cone = get_wake_radius_at_depth(depth, prof);
    float d_horiz = generator.position().horizontal_dist_to(pt);

    return d_horiz <= r_cone;
}

Vec3 Aerodynamics::compute_wind_at_point(const Vec3& pt, const Drone& generator) {
    const auto& gen_prof = generator.profile();
    const Vec3& p_gen = generator.position();

    // 1. Actuator Disk Momentum Theory from instantaneous propeller angular speed omega_p:
    // v_0 = omega_p * sqrt(k_T / (2 * pi * rho * R_p^2))
    // w_0 = 2 * v_0
    float v0 = generator.induced_velocity_v0();
    float w0 = 2.0f * v0;
    if (v0 <= 1e-4f) return Vec3{0.0f, 0.0f, 0.0f};

    float dy = pt.y - p_gen.y; // +dy: pt is ABOVE generator; -dy: pt is BELOW generator
    float dx = pt.x - p_gen.x;
    float dz = pt.z - p_gen.z;
    float r_horiz = std::sqrt(dx * dx + dz * dz);
    Vec3 radial_dir = (r_horiz > 1e-4f) ? Vec3{dx / r_horiz, 0.0f, dz / r_horiz} : Vec3{1.0f, 0.0f, 0.0f};

    float r_eq = gen_prof.downwash_radius_top; // Equivalent quadrotor disk radius R_eq
    constexpr float LN2 = 0.69314718f;

    Vec3 wind{0.0f, 0.0f, 0.0f};
    auto rotors = generator.physical_rotor_positions();
    float r_prop = std::max(0.025f, gen_prof.prop_radius * 1.45f);

    // REGIME A: Downwash Turbulent Gaussian Jet Below the 4 Propellers (dy < 0 => depth d > 0)
    if (dy < 0.0f) {
        float depth = -dy;
        float max_jet_depth = gen_prof.downwash_reach * 1.45f;
        if (depth <= max_jet_depth) {
            // Near-field 4-rotor individual slipstreams (merges into single quadrotor jet as depth increases)
            float near_blend = std::clamp(1.0f - (depth / (3.2f * gen_prof.arm_length + 0.05f)), 0.0f, 0.65f);

            // Combined far-field Pope Turbulent Round Jet (potential core z_core = 2.4 * R_eq; smooth far-tail taper)
            float b_d = r_eq + gen_prof.downwash_expansion_tan * depth;
            float z_core = 2.4f * r_eq;
            float w_center = w0 * (z_core / (depth + z_core));
            float tail_start = 0.85f * gen_prof.downwash_reach;
            if (depth > tail_start) {
                float u = std::clamp((depth - tail_start) / std::max(0.10f, max_jet_depth - tail_start), 0.0f, 1.0f);
                w_center *= (1.0f - u * u);
            }

            float gauss_merged = std::exp(-LN2 * (r_horiz * r_horiz) / (b_d * b_d + 1e-5f));

            // 4-propeller individual Gaussian jets centered at each motor/windmill
            float gauss_4rotors = 0.0f;
            Vec3 outwash_4rotors{0.0f, 0.0f, 0.0f};
            float b_rot = r_prop + gen_prof.downwash_expansion_tan * depth;
            for (int m = 0; m < 4; ++m) {
                float rdx = pt.x - rotors[m].x;
                float rdz = pt.z - rotors[m].z;
                float r_m_sq = rdx * rdx + rdz * rdz;
                float g_m = std::exp(-LN2 * r_m_sq / (b_rot * b_rot + 1e-5f));
                gauss_4rotors += 0.35f * g_m;
                float r_m = std::sqrt(r_m_sq);
                if (r_m > 1e-4f) {
                    float v_rad_m = gen_prof.downwash_expansion_tan * w_center * (r_m / (b_rot + 1e-4f)) * g_m * 0.35f;
                    outwash_4rotors.x += (rdx / r_m) * v_rad_m;
                    outwash_4rotors.z += (rdz / r_m) * v_rad_m;
                }
            }
            gauss_4rotors = std::min(1.25f, gauss_4rotors);

            float eff_gauss = (1.0f - near_blend) * gauss_merged + near_blend * gauss_4rotors;
            float w_down = -w_center * eff_gauss;
            float v_rad_merged = gen_prof.downwash_expansion_tan * w_center * (r_horiz / (b_d + 1e-4f)) * gauss_merged;

            wind.y += w_down;
            wind.x += (1.0f - near_blend) * radial_dir.x * v_rad_merged + near_blend * outwash_4rotors.x;
            wind.z += (1.0f - near_blend) * radial_dir.z * v_rad_merged + near_blend * outwash_4rotors.z;
        }
    }
    // REGIME B: Upper Potential-Sink Aspiration Field Above the 4 Propellers (dy >= 0 => height h >= 0)
    else {
        float h = dy;
        if (h <= r_eq * 1.85f) {
            float h_decay = std::exp(-h / (0.36f * r_eq + 1e-4f));
            float disk_factor = (1.0f - (h / std::sqrt(h * h + r_eq * r_eq))) * h_decay;
            float radial_gauss = std::exp(-(r_horiz * r_horiz) / (0.95f * r_eq * r_eq + 1e-5f));
            float w_suction = -0.46f * v0 * disk_factor * radial_gauss;

            float denom_sink = std::pow(h * h + r_eq * r_eq, 1.5f) + 1e-5f;
            float v_inward = -0.28f * v0 * (r_horiz * r_eq * r_eq / denom_sink) * h_decay * radial_gauss;

            wind.y += w_suction;
            wind.x += radial_dir.x * v_inward;
            wind.z += radial_dir.z * v_inward;
        }
    }

    // REGIME C: Co-Planar Lateral Tip-Vortex Outwash from the Propellers
    float lat_band_y = 0.20f + 0.85f * r_eq;
    if (std::abs(dy) <= lat_band_y && r_horiz <= r_eq * 5.2f) {
        float sigma_y = 0.07f + 0.35f * r_eq;
        float vert_env = std::exp(-(dy * dy) / (2.0f * sigma_y * sigma_y));
        float r_eff = std::max(r_horiz, r_eq);
        float tip_decay = (r_eq / r_eff) * (r_eq / r_eff) * std::exp(-std::max(0.0f, r_horiz - r_eq) / (1.65f * r_eq));
        float v_lat = 0.34f * v0 * tip_decay * vert_env;

        wind.x += radial_dir.x * v_lat;
        wind.z += radial_dir.z * v_lat;
        wind.y -= 0.11f * v0 * tip_decay * vert_env;
    }

    // REGIME D: Ground-Impingement Radial Wall-Jet Outwash (Glauert 1956 impinging jet along floor y = 0)
    // Captures HEAVY_QUAD's powerful floor outwash that disturbs lighter drones laterally across the cage during takeoff/low flight
    float h_gen = p_gen.y;
    float wall_layer_h = 0.14f + 1.35f * r_eq;
    if (h_gen > 0.10f && h_gen <= gen_prof.downwash_reach * 1.35f &&
        pt.y >= 0.0f && pt.y <= wall_layer_h * 2.2f &&
        r_horiz > 1e-3f && r_horiz <= r_eq * 8.0f) {
        float z_core = 2.4f * r_eq;
        float w_imp = w0 * (z_core / (h_gen + z_core));
        float r_imp = 1.25f * r_eq + 0.10f * h_gen;
        // Stagnation buildup inside r_imp (0 at r=0, peaks at r_imp), then Glauert ~1/r radial wall-jet decay
        float radial_profile = (r_horiz < r_imp)
            ? (r_horiz / r_imp)
            : std::pow(r_imp / r_horiz, 1.05f) * std::exp(-(r_horiz - r_imp) / (4.5f * r_eq + 0.35f));
        float wall_vert_env = std::exp(-(pt.y * pt.y) / (2.0f * wall_layer_h * wall_layer_h));
        float v_wall = 0.44f * w_imp * radial_profile * wall_vert_env;

        wind.x += radial_dir.x * v_wall;
        wind.z += radial_dir.z * v_wall;
    }

    return wind;
}

WakeInteractionResult Aerodynamics::compute_interaction(
    const Drone& generator,
    const Drone& recipient,
    const FlockingConfig& config
) {
    WakeInteractionResult res;

    if (generator.id() == recipient.id()) return res;

    const auto& gen_prof = generator.profile();
    const auto& rec_prof = recipient.profile();
    const Vec3& p_gen = generator.position();
    const Vec3& p_rec = recipient.position();

    // 1. Evaluate Explainable 3D Wind Velocity Field at recipient center and across its 4 propellers
    Vec3 wind_center = compute_wind_at_point(p_rec, generator);
    auto rec_rotors = recipient.physical_rotor_positions();
    Vec3 w_r0 = compute_wind_at_point(rec_rotors[0], generator); // Front-Right (+x, +z)
    Vec3 w_r1 = compute_wind_at_point(rec_rotors[1], generator); // Front-Left  (-x, +z)
    Vec3 w_r2 = compute_wind_at_point(rec_rotors[2], generator); // Rear-Left   (-x, -z)
    Vec3 w_r3 = compute_wind_at_point(rec_rotors[3], generator); // Rear-Right  (+x, -z)

    // Average wind across the 4 propellers + center
    Vec3 wind_avg = (wind_center + w_r0 + w_r1 + w_r2 + w_r3) * 0.2f;
    res.wind_velocity = wind_avg;
    float wind_speed = wind_avg.length();

    float depth = p_gen.y - p_rec.y;
    float d_horiz = p_gen.horizontal_dist_to(p_rec);

    // Flag active wake incursion when recipient experiences significant induced wind (> 0.65 m/s)
    if (wind_speed > 0.65f) {
        res.is_inside_wake = true;
    }

    // 2. Physical Aerodynamic Drag Force & Rotor Inflow Loss on Recipient
    if (wind_speed > 0.02f) {
        constexpr float kRhoAir = 1.225f;
        Vec3 v_rel = wind_avg - recipient.velocity();
        float v_rel_mag = v_rel.length();

        // Parasitic form drag: F_drag = 0.5 * rho * C_D * A_proj * |v_rel| * v_rel
        Vec3 f_drag = v_rel * (0.5f * kRhoAir * rec_prof.drag_cd * rec_prof.projected_area * v_rel_mag);

        // Rotor inflow thrust loss & momentum coupling across the 4 propellers
        Vec3 f_inflow = wind_avg * (rec_prof.mass_kg * rec_prof.inflow_susceptibility * 1.18f);

        res.physical_force = f_drag + f_inflow;

        // Unsteady turbulent vortex shedding & blade-vortex interaction (BVI) flutter
        float phase = p_rec.x * 14.0f + p_rec.z * 17.0f + p_rec.y * 11.0f + generator.rotor_angle() * 0.08f;
        float turb_scale = rec_prof.mass_kg * wind_speed * 0.28f * rec_prof.wind_susceptibility;
        res.physical_force.x += std::sin(phase * 3.7f) * turb_scale;
        res.physical_force.z += std::cos(phase * 3.1f) * turb_scale;
        res.physical_force.y += std::sin(phase * 4.3f) * turb_scale * 0.5f;

        // 3. Differential Wind Shear Torque across Recipient's 4 Propellers (perturbs Quaternion q_R)
        float arm_d = rec_prof.arm_length * 0.7071f;
        float dw_roll  = (w_r1.y + w_r2.y) - (w_r0.y + w_r3.y);
        float dw_pitch = (w_r0.y + w_r1.y) - (w_r3.y + w_r2.y);
        float shear_gain = rec_prof.mass_kg * arm_d * 0.45f * rec_prof.inflow_susceptibility;

        res.physical_torque.x = dw_roll * shear_gain + std::sin(phase * 5.1f) * shear_gain * wind_speed * 0.07f;
        res.physical_torque.y = dw_pitch * shear_gain + std::cos(phase * 4.7f) * shear_gain * wind_speed * 0.07f;
        res.physical_torque.z = (w_r0.x - w_r1.x) * shear_gain * 0.22f;
    }

    // 4. Two-Shell Heterogeneous Avoidance Model:
    //    - Inner Hard Shell: Fixed physical propeller tip span + Lighthouse jitter core (never shrinks with kappa)
    //    - Outer Wind Bubble: Extra aerodynamic wake margin scaled by config.envelope_scale (kappa in [0.00, 1.50])
    float r_tip_gen = gen_prof.arm_length + gen_prof.prop_radius;
    float r_tip_rec = rec_prof.arm_length + rec_prof.prop_radius;
    float r_coll_xy = std::max(0.16f, r_tip_gen + r_tip_rec + 0.04f);
    float z_coll_vert = (gen_prof.mass_kg > 1.0f) ? 0.16f : 0.11f;
    float dy = p_rec.y - p_gen.y; // +dy: recipient above generator; -dy: recipient below generator

    float norm_coll_xy = d_horiz / r_coll_xy;
    float norm_coll_z  = std::abs(dy) / z_coll_vert;
    float s_coll = std::sqrt(norm_coll_xy * norm_coll_xy + norm_coll_z * norm_coll_z);
    res.is_in_propeller_core = (s_coll < 1.0f);

    if (config.aerodynamic_avoidance_weight > 0.01f) {
        float kappa = std::clamp(config.envelope_scale, 0.00f, 2.00f);
        float weight_ratio = std::clamp(config.aerodynamic_avoidance_weight / 4.5f, 0.0f, 2.5f);
        float eff_scale = kappa * (0.55f + 0.45f * weight_ratio);

        float r_wake_xy   = config.use_heterogeneous_avoidance ? gen_prof.avoid_radius_xy  : 0.32f;
        float z_wake_down = config.use_heterogeneous_avoidance ? gen_prof.avoid_depth_down : 0.32f;
        float z_wake_up   = config.use_heterogeneous_avoidance ? gen_prof.avoid_height_up  : 0.32f;

        float r_xy_avoid   = r_coll_xy   + eff_scale * std::max(0.08f, (r_wake_xy * 1.35f) - r_coll_xy);
        float z_down_avoid = z_coll_vert + eff_scale * std::max(0.08f, z_wake_down - z_coll_vert);
        float z_up_avoid   = z_coll_vert + eff_scale * std::max(0.05f, z_wake_up   - z_coll_vert);

        float z_lim = (dy >= 0.0f) ? z_up_avoid : z_down_avoid;
        float r_cone_avoid = r_xy_avoid + std::max(0.0f, -dy) * gen_prof.downwash_expansion_tan * eff_scale;

        float norm_xy = d_horiz / std::max(0.05f, r_cone_avoid);
        float norm_z  = std::abs(dy) / std::max(0.05f, z_lim);
        float s_metric = std::sqrt(norm_xy * norm_xy + norm_z * norm_z);

        if (s_metric < 1.0f || s_coll < 1.0f) {
            Vec3 horiz_escape = (d_horiz > 1e-3f) ?
                Vec3{(p_rec.x - p_gen.x) / d_horiz, 0.0f, (p_rec.z - p_gen.z) / d_horiz} :
                Vec3{1.0f, 0.0f, 0.0f};

            float avoid_mag = 0.0f;
            if (s_metric < 1.0f) {
                float urgency = (1.0f - s_metric) * (1.0f - s_metric);
                float class_scale = (generator.type() == DroneType::HEAVY_QUAD) ? 1.85f :
                                    (generator.type() == DroneType::BOLT)  ? 1.35f : 1.0f;
                float scale_force_mod = std::clamp(0.40f + 0.60f * kappa, 0.35f, 1.35f);
                avoid_mag = rec_prof.max_force * 1.45f * urgency * class_scale * scale_force_mod * (config.aerodynamic_avoidance_weight / 4.5f);
            }
            if (s_coll < 1.0f) {
                float coll_urg = (1.0f - s_coll) * (1.0f - s_coll);
                float coll_mag = rec_prof.max_force * 2.2f * coll_urg;
                avoid_mag = std::max(avoid_mag, coll_mag);
            }

            res.avoidance_force = horiz_escape * avoid_mag;
            if (s_coll < 1.0f && std::abs(dy) > 1e-3f) {
                float coll_urg = (1.0f - s_coll) * (1.0f - s_coll);
                res.avoidance_force.y += ((dy >= 0.0f) ? 1.0f : -1.0f) * rec_prof.max_force * 1.2f * coll_urg;
            }

            // Section III.4.3 rule: Prefer passing ABOVE a heavier leader; tie-break equal-mass pairs symmetrically
            if (config.use_heterogeneous_avoidance && kappa > 0.05f) {
                bool rec_strictly_lighter = (rec_prof.mass_kg < gen_prof.mass_kg * 0.80f);
                bool equal_mass = (std::abs(rec_prof.mass_kg - gen_prof.mass_kg) <= gen_prof.mass_kg * 0.20f);
                if (rec_strictly_lighter) {
                    if (dy >= -0.25f) {
                        res.avoidance_force.y += avoid_mag * 0.55f * std::min(1.0f, kappa);
                    } else if (depth > gen_prof.downwash_reach * 0.5f) {
                        res.avoidance_force.y += avoid_mag * 0.35f * std::min(1.0f, kappa);
                    }
                } else if (equal_mass) {
                    float dir_y = (std::abs(dy) > 0.04f) ? ((dy > 0.0f) ? 1.0f : -1.0f)
                                                         : ((recipient.id() > generator.id()) ? 1.0f : -1.0f);
                    res.avoidance_force.y += dir_y * avoid_mag * 0.25f * std::min(1.0f, kappa);
                }
            }
        }
    }

    return res;
}

} // namespace swarm
