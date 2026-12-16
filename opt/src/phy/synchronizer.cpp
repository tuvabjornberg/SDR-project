#include "phy/synchronizer.h"

#include "mac/preamble.h"

#include <algorithm>
#include <array>
#include <cmath>

float Synchronizer::coarse_metric(std::size_t off) const {
    using Cf = std::complex<float>;

    const std::size_t channels = m_buffer.size();

    std::array<Cf, MAX_RX_CHANNELS> corr{};
    float energy = 0.0f;

    for (std::size_t i = 0; i < PREAMBLE_SIZE; ++i) {
        const float s = ((BARKER_PREAMBLE >> (PREAMBLE_SIZE - 1 - i)) & 1U) ? 1.0 : -1.0;
        const std::size_t idx = off + i * SAMPLES_PER_SYMBOL;

        for (std::size_t ch = 0; ch < channels; ++ch) {
            const Cf y = m_buffer[ch][idx];

            corr[ch] += y * s;
            energy += std::norm(y);
        }
    }

    float correlation_energy = 0.0f;

    for (std::size_t ch = 0; ch < channels; ++ch) {
        correlation_energy += std::norm(corr[ch]);
    }

    return std::sqrt(correlation_energy) / std::sqrt(PREAMBLE_SIZE * energy + 1e-20f);
}

PreambleHit Synchronizer::correlate(std::size_t off) {
    using Cd = std::complex<double>;
    constexpr std::size_t H = PREAMBLE_SIZE / 2;
    constexpr std::size_t HALF_SPAN = H * SAMPLES_PER_SYMBOL;

    const std::size_t channels = m_buffer.size();
    std::array<Cd, MAX_RX_CHANNELS> c1{};
    std::array<Cd, MAX_RX_CHANNELS> c2{};
    double energy = 0.0;

    for (std::size_t i = 0; i < PREAMBLE_SIZE; ++i) {
        const double s = ((BARKER_PREAMBLE >> (PREAMBLE_SIZE - 1 - i)) & 1U) ? 1.0 : -1.0;
        const std::size_t idx = off + i * SAMPLES_PER_SYMBOL;

        for (std::size_t ch = 0; ch < channels; ++ch) {
            const Cd y{m_buffer[ch][idx].real(), m_buffer[ch][idx].imag()};
            if (i < H)
                c1[ch] += y * s;
            else
                c2[ch] += y * s;
            energy += std::norm(y);
        }
    }

    // Estimate residual CFO from the phase change between the two preamble halves.
    Cd cross{};
    for (std::size_t ch = 0; ch < channels; ++ch)
        cross += c2[ch] * std::conj(c1[ch]);

    const double half_span_s = static_cast<double>(HALF_SPAN) / SAMPLE_FREQ;
    const double cfo = std::arg(cross) / (2.0 * M_PI * half_span_s);
    const Cd rotate_second_half = std::polar(1.0, -2.0 * M_PI * cfo * half_span_s);

    PreambleHit hit{};
    double correlation_energy = 0.0;

    for (std::size_t ch = 0; ch < channels; ++ch) {
        const Cd corrected = c1[ch] + c2[ch] * rotate_second_half;
        correlation_energy += std::norm(corrected);
        hit.g[ch] = corrected;
    }

    hit.metric = std::sqrt(correlation_energy) / std::sqrt(PREAMBLE_SIZE * energy + 1e-20);
    hit.cfo_hz = cfo;
    return hit;
}

std::vector<Detection>
Synchronizer::process(const std::vector<std::vector<std::complex<float>>>& samples) {
    if (samples.size() != m_buffer.size()) {
        throw std::invalid_argument("Synchronizer RX channel count mismatch");
    }

    if (samples.empty()) {
        return {};
    }

    for (std::size_t ch = 0; ch < samples.size(); ++ch) {
        m_buffer[ch].insert(m_buffer[ch].end(), samples[ch].begin(), samples[ch].end());
    }

    std::size_t n = m_buffer[0].size();
    for (const auto& channel : m_buffer) {
        n = std::min(n, channel.size());
    }

    std::vector<Detection> detections;

    constexpr double THRESHOLD = 0.8; // above the ~0.61 sidelobe, below the main peak

    while (m_next_candidate + PREAMBLE_SAMPLES <= n) {
        const std::size_t cand = m_next_candidate;

        const float metric = coarse_metric(cand);

        if (metric < THRESHOLD) {
            ++m_next_candidate;
            continue;
        }

        // Refine the candidate using cheap correlations.
        std::size_t best = cand;
        float best_metric = metric;

        for (std::size_t d = 1; d <= 2 * SAMPLES_PER_SYMBOL; ++d) {

            const std::size_t o = cand + d;

            if (o + PREAMBLE_SAMPLES > n)
                break;

            const float current = coarse_metric(o);

            if (current > best_metric) {
                best_metric = current;
                best = o;
            }
        }

        // Expensive CFO and channel estimation only once.
        PreambleHit best_hit = correlate(best);

        detections.push_back(Detection{best, best_hit.cfo_hz, best_hit.g, best_hit.metric});

        m_next_candidate = best + MIN_PACKET_SIZE * SAMPLES_PER_SYMBOL;
        // m_next_candidate = best + 1;
    }

    if (m_next_candidate > 0) {
        const std::size_t drop = std::min(m_next_candidate, n);
        for (auto& channel : m_buffer) {
            channel.erase(channel.begin(), channel.begin() + drop);
        }
        m_absolute_start += drop;
        m_next_candidate = 0;
    }

    return detections;
}

void Synchronizer::reset() {
    for (auto& b : m_buffer)
        b.clear();
    m_absolute_start = 0;
    m_next_candidate = 0;
}