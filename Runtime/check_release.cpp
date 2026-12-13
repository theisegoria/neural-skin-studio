// Validate the Swift CLI's complete trace and posed vertices against C++17.
#include "nskin_release.hpp"
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

int main(int argc, char** argv) {
    if (argc != 3) {
        std::cerr << "usage: check-release model.nskinmodel release-directory\n";
        return 2;
    }
    std::ifstream source(argv[1], std::ios::binary);
    std::vector<unsigned char> bytes((std::istreambuf_iterator<char>(source)), {});
    nskin_model model{};
    if (!nskin_open(&model, bytes.data(), bytes.size()) || !model.handles) return 3;
    const std::string folder(argv[2]);
    std::ifstream trace(folder + "/trace.csv");
    std::ifstream poses(folder + "/posed.f32", std::ios::binary | std::ios::ate);
    const size_t count = 3u * model.count;
    const auto stride = static_cast<std::streamoff>(count * sizeof(float));
    if (!poses || !trace || poses.tellg() < 0) return 4;
    const auto length = static_cast<std::streamoff>(poses.tellg());
    if (length != stride * 301 && length != stride * 1201) return 5;
    const int interval = length == stride * 301 ? 4 : 1;
    poses.seekg(0);
    std::string line;
    if (!std::getline(trace, line)) return 6;
    std::vector<float> held(count), shifted(count), expected(count), xyz(count);
    double peak_gain = 0, peak_speed = 0, peak_position = 0;
    unsigned ticks = 0, frames = 0;
    while (std::getline(trace, line)) {
        std::replace(line.begin(), line.end(), ',', ' ');
        std::istringstream row(line);
        unsigned i, id;
        float angle, depth, weights[48];
        double t, frequency, damping, gain, speed, projected, reference;
        if (!(row >> i >> t >> angle >> id >> depth >> frequency >> damping >> gain >> speed >> projected >> reference)
            || i != ticks++ || id >= model.handles || t != i / 2400.0 ||
            !std::isfinite(reference) || !std::isfinite(gain) || !std::isfinite(speed)) return 7;
        nskin::release_sample sample{};
        if (!nskin::release_at(frequency, damping, t, sample)) return 8;
        peak_gain = std::max(peak_gain, std::abs(sample.gain - gain));
        peak_speed = std::max(peak_speed, std::abs(sample.velocity_per_second - speed));
        if (i == 0) {
            const unsigned char* h = model.handle + 16 * id;
            nskin_contact c{};
            std::memcpy(c.position, model.rest + 16 * nskin_u32(h), 12);
            std::memcpy(c.normal, h + 4, 12);
            c.depth = depth;
            nskin_contact_stats stats{};
            if (!nskin_contacts_apply(&model, &c, 1, held.data(), &stats) || stats.active != 1) return 9;
            if (nskin::release_displacement(model, frequency, damping, t, held.data(), held.data(), count) ||
                nskin::release_displacement(model, frequency, damping, t, held.data(), shifted.data(), count-1)) return 10;
        }
        if (i % interval) continue;
        if (!poses.read(reinterpret_cast<char*>(expected.data()), stride) ||
            !nskin::release_displacement(model, frequency, damping, t, held.data(), shifted.data(), count) ||
            !nskin_weights(&model, angle, weights) ||
            !nskin_apply_dented(&model, angle, weights, shifted.data(), xyz.data())) return 11;
        if (i == 0 && held != shifted) return 12;
        for (size_t j = 0; j < count; ++j) {
            if (!std::isfinite(expected[j]) || !std::isfinite(xyz[j])) return 13;
            peak_position = std::max(peak_position, std::abs(double(xyz[j]) - expected[j]));
        }
        ++frames;
    }
    nskin::release_sample invalid{};
    if (nskin::release_at(10, 0, 1, invalid) || nskin::release_at(10, 0.5, -1, invalid) ||
        nskin::release_at(std::numeric_limits<double>::infinity(), 1, 1, invalid)) return 14;
    if (ticks != 1201 || poses.peek() != EOF) return 15;
    std::cout << ticks << " release samples, " << frames << " poses, " << model.count
              << " vertices, peak gain delta " << peak_gain << ", speed delta " << peak_speed
              << "/s, position delta " << peak_position << " m\n";
    return peak_gain > 1e-10 || peak_speed > 1e-7 || peak_position > 1e-5;
}
