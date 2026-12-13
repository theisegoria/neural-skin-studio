// Optional analytic dent release. C++17, allocation-free. Apache-2.0.
#ifndef NSKIN_RELEASE_HPP
#define NSKIN_RELEASE_HPP
#include "nskin_runtime.h"
#include <cmath>
#include <cstddef>

namespace nskin {
struct release_sample {
    double gain;
    double velocity_per_second;
};

// Call once per released mode at absolute time since lift-off. A negative
// displacement means rebound. This expression does not compute a contact force.
inline bool release_at(double frequency_hz, double damping_ratio, double seconds,
                       release_sample& result) noexcept {
    if (!(frequency_hz >= 0.25 && frequency_hz <= 2000 &&
          damping_ratio >= 0.001 && damping_ratio <= 8 &&
          seconds >= 0 && seconds <= 3600)) return false;
    if (seconds == 0) { result = {1, 0}; return true; }
    const double omega = 6.2831853071795864769 * frequency_hz;
    const double decay = omega * damping_ratio;
    if (damping_ratio <= 1) {
        const double phase = omega * std::sqrt((1 - damping_ratio) * (1 + damping_ratio)) * seconds;
        const double envelope = std::exp(-decay * seconds);
        const double s = envelope * seconds * (phase == 0 ? 1.0 : std::sin(phase) / phase);
        result = {envelope * std::cos(phase) + decay * s, -omega * omega * s};
    } else {
        const double offset = omega * std::sqrt((damping_ratio - 1) * (damping_ratio + 1));
        const double slow = -omega * omega / (decay + offset);
        const double e = std::exp(slow * seconds);
        const double s = -e * std::expm1(-2 * offset * seconds) / (2 * offset);
        result = {e - slow * s, -omega * omega * s};
    }
    return true;
}

// Capture the rest XYZ displacement from nskin_contacts_apply or
// nskin_spheres_apply before release. The input must stay unchanged across
// frames. Supply independent, nonoverlapping arrays of 3 * model.count floats.
inline bool release_displacement(const nskin_model& model, double frequency_hz,
                                 double damping_ratio, double seconds,
                                 const float* captured, float* out, std::size_t floats) noexcept {
    release_sample q{};
    if (!model.handles || !captured || !out || captured == out || floats != 3u * model.count ||
        !release_at(frequency_hz, damping_ratio, seconds, q)) return false;
    for (std::size_t i = 0; i < floats; ++i) if (!std::isfinite(captured[i])) return false;
    const float gain = static_cast<float>(q.gain);
    for (std::size_t i = 0; i < floats; ++i) out[i] = captured[i] * gain;
    return true;
}
} // namespace nskin
#endif
