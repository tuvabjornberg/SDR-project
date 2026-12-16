#include "phy/calibrate.h"

#include <cmath>
#include <complex>
#include <cstdio>
#include <iostream>

std::vector<CalSlot> build_cal_slots(const std::vector<cf>& probe, std::size_t lead_in,
                                     std::size_t tail, std::size_t guard, std::size_t repeats,
                                     std::size_t& slot_len_out) {
    slot_len_out = lead_in + probe.size() + tail + guard;

    std::vector<CalSlot> slots;
    slots.reserve(2 * repeats);

    for (std::size_t r = 0; r < repeats; ++r) {
        for (std::size_t tx = 0; tx < 2; ++tx) {
            CalSlot slot;
            slot.channels.assign(2, std::vector<cf>(slot_len_out, cf{0.f, 0.f}));
            std::copy(probe.begin(), probe.end(), slot.channels[tx].begin() + lead_in);
            slots.push_back(std::move(slot));
        }
    }
    return slots;
}

bool estimate_H(const std::vector<Detection>& detections, std::size_t slot_len,
                std::size_t num_slots, H2x2& H_out) {
    if (detections.empty() || slot_len == 0)
        return false;

    // Anchor slot 0 at the earliest detection.
    std::size_t first = detections.front().offset;
    for (const auto& d : detections)
        first = std::min(first, d.offset);

    // Accumulate per (rx channel, tx stream).
    std::array<std::array<std::complex<double>, 2>, 2> acc{};
    std::array<std::array<std::size_t, 2>, 2> count{};

    for (const auto& d : detections) {
        // Round to the nearest slot, so a preamble slightly after the slot start still maps
        // correctly.
        const std::size_t relative = d.offset - first;
        const std::size_t slot = (relative + slot_len / 2) / slot_len;

        std::cout << "[CAL] offset=" << d.offset << " relative=" << relative << " slot=" << slot
                  << " expected_tx=" << (slot % 2) << " metric=" << d.metric << '\n';

        if (slot >= num_slots)
            continue;

        const std::size_t tx = slot % 2; // slots alternate TX0, TX1

        const std::complex<double> g0(d.g[0]);

        if (std::abs(g0) < 1e-12)
            continue;

        const double phase = -2.0 * M_PI * d.cfo_hz * static_cast<double>(d.offset) / SAMPLE_FREQ;

        const std::complex<double> rot = std::polar(1.0, phase);

        for (std::size_t rx = 0; rx < 2; ++rx) {
            acc[rx][tx] += std::complex<double>(d.g[rx]) * rot;
            count[rx][tx]++;
        }
    }

    std::array<std::array<std::vector<std::complex<double>>, 2>, 2> ratios{};

    for (const auto& d : detections) {
        const std::size_t relative = d.offset - first;
        const std::size_t slot = (relative + slot_len / 2) / slot_len;
        if (slot >= num_slots)
            continue;
        const std::size_t tx = slot % 2;

        const std::complex<double> g0(d.g[0]);
        const std::complex<double> g1(d.g[1]);
        if (std::abs(g0) > 1e-12) {
            const std::complex<double> r = g1 / g0;
            ratios[0][tx].push_back(r / std::abs(r));
        }
    }

    for (std::size_t tx = 0; tx < 2; ++tx) {
        const auto& v = ratios[0][tx];
        if (v.empty()) {
            std::printf("[CHECK] no bursts for tx%zu\n", tx);
            continue;
        }

        std::complex<double> sum{};
        for (const auto& p : v)
            sum += p;
        const double R = std::abs(sum) / static_cast<double>(v.size());

        const double circ_std_deg = std::sqrt(-2.0 * std::log(std::max(R, 1e-12))) * 180.0 / M_PI;

        std::printf(
            "[CAL] tx%zu: bursts=%zu  R=%.3f  circular std=%.1f deg  mean ratio phase=%.1f deg\n",
            tx, v.size(), R, circ_std_deg, std::arg(sum) * 180.0 / M_PI);
    }

    for (std::size_t rx = 0; rx < 2; ++rx) {
        for (std::size_t tx = 0; tx < 2; ++tx) {
            if (count[rx][tx] == 0) {
                std::fprintf(stderr, "[CAL] no detections for rx%zu <- tx%zu\n", rx, tx);
                return false;
            }
            H_out[rx][tx] = cf(acc[rx][tx] / static_cast<double>(count[rx][tx]));
        }
    }

    constexpr double MIN_CAL_DETECTION_FRACTION = 0.90;
    for (std::size_t tx = 0; tx < 2; ++tx) {
        const std::size_t expected = (num_slots + (tx == 0 ? 1 : 0)) / 2;
        const std::size_t minimum = static_cast<std::size_t>(
            std::ceil(MIN_CAL_DETECTION_FRACTION * static_cast<double>(expected)));

        std::cout << "[CAL] TX" << tx << " detections: " << count[0][tx] << "/" << expected
                  << " (minimum " << minimum << ")\n";

        if (count[0][tx] < minimum || count[1][tx] < minimum) {
            std::cerr << "[CAL] Too few detections for TX" << tx
                      << "; refusing to use an unreliable channel estimate\n";
            return false;
        }
    }

    return true;
}

double H_conditioning(const H2x2& H) {
    const cf det = H[0][0] * H[1][1] - H[0][1] * H[1][0];
    double fro2 = 0.0;
    for (const auto& row : H)
        for (const auto& v : row)
            fro2 += std::norm(v);
    return std::abs(det) / (fro2 + 1e-30);
}

bool check_calibration_zf(const std::vector<std::vector<cf>>& rx,
                          const std::vector<Detection>& detections, std::size_t slot_len,
                          std::size_t num_slots, std::size_t probe_len, const H2x2& H) {
    if (rx.size() != 2 || rx[0].size() != rx[1].size() || detections.empty())
        return false;

    const cf det = H[0][0] * H[1][1] - H[0][1] * H[1][0];
    if (std::abs(det) < 1e-8f)
        return false;

    const cf w00 = H[1][1] / det;
    const cf w01 = -H[0][1] / det;
    const cf w10 = -H[1][0] / det;
    const cf w11 = H[0][0] / det;

    std::vector<std::vector<cf>> separated(2, std::vector<cf>(rx[0].size()));
    for (std::size_t n = 0; n < rx[0].size(); ++n) {
        separated[0][n] = w00 * rx[0][n] + w01 * rx[1][n];
        separated[1][n] = w10 * rx[0][n] + w11 * rx[1][n];
    }

    std::size_t first = detections.front().offset;
    for (const auto& d : detections)
        first = std::min(first, d.offset);

    std::array<double, 2> desired_energy{};
    std::array<double, 2> leakage_energy{};
    std::array<std::size_t, 2> measured{};

    for (const auto& d : detections) {
        const std::size_t slot = (d.offset - first + slot_len / 2) / slot_len;
        if (slot >= num_slots || d.offset >= separated[0].size())
            continue;

        const std::size_t active_tx = slot % 2;
        const std::size_t end = std::min(separated[0].size(), d.offset + probe_len);
        double e0 = 0.0;
        double e1 = 0.0;
        for (std::size_t n = d.offset; n < end; ++n) {
            e0 += std::norm(separated[0][n]);
            e1 += std::norm(separated[1][n]);
        }

        desired_energy[active_tx] += active_tx == 0 ? e0 : e1;
        leakage_energy[active_tx] += active_tx == 0 ? e1 : e0;
        ++measured[active_tx];
    }

    for (std::size_t tx = 0; tx < 2; ++tx) {
        if (measured[tx] == 0)
            return false;
        const double ratio = leakage_energy[tx] / (desired_energy[tx] + 1e-30);
        const double leakage_db = 10.0 * std::log10(ratio + 1e-30);
        std::cout << "[ZF-CAL] TX" << tx << ": measured=" << measured[tx]
                  << ", leakage=" << leakage_db << " dB\n";
    }
    return true;
}
