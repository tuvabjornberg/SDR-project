#include "phy/fec.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <iostream>

namespace {

constexpr std::size_t STATE_COUNT = 64;
constexpr std::size_t TAIL_BITS = 6;
constexpr uint8_t STATE_MASK = 0x3f;
constexpr uint8_t GENERATOR_0 = 0171;
constexpr uint8_t GENERATOR_1 = 0133;

uint8_t parity(uint8_t value) {
    uint8_t result = 0;
    while (value != 0) {
        result ^= value & 1U;
        value >>= 1;
    }
    return result;
}

uint8_t output_bit(uint8_t reg, uint8_t generator) {
    return parity(reg & generator);
}

std::size_t trellis_steps_for(std::size_t information_bit_count) {
    if (information_bit_count > std::numeric_limits<std::size_t>::max() / 2 - TAIL_BITS) {
        throw std::length_error("FEC input is too large");
    }
    return information_bit_count + TAIL_BITS;
}

struct Decision {
    uint8_t previous_state = 0;
    uint8_t input_bit = 0;
};

} // namespace

std::size_t FecCodec::encoded_size(std::size_t information_bit_count) const {
    return 2 * trellis_steps_for(information_bit_count);
}

namespace {
constexpr std::size_t INTERLEAVER_COLUMNS = 16;

template <typename T>
std::vector<T> interleave_values(const std::vector<T>& values) {

    const std::size_t N = values.size();

    if (N==0)
        return {};

    const std::size_t rows = N / INTERLEAVER_COLUMNS + (N % INTERLEAVER_COLUMNS != 0);

    std::vector<T> output;
    output.reserve(N);

    for (std::size_t column = 0; column < INTERLEAVER_COLUMNS; ++column)
    {
        for (std::size_t row = 0; row < rows; ++row)
        {
            const std::size_t index = row * INTERLEAVER_COLUMNS + column;

            if (index < N)
                output.push_back(values[index]);
        }
    }

    return output;

} 

template <typename T>
std::vector<T> deinterleave_values(const std::vector<T>& values)
{
    const std::size_t N = values.size();

    if (N == 0)
        return {};

    const std::size_t rows = N / INTERLEAVER_COLUMNS + (N % INTERLEAVER_COLUMNS != 0);

    std::vector<T> output(N);
    std::size_t input_index = 0;

    for (std::size_t column = 0; column < INTERLEAVER_COLUMNS; ++column)
    {
        for (std::size_t row = 0; row < rows; ++row)
        {
            const std::size_t output_index = row * INTERLEAVER_COLUMNS + column;

            if (output_index < N)
                output[output_index] = values[input_index++];
        }
    }
    return output;
}
} //namespace

std::vector<uint8_t> FecCodec::encode(const std::vector<uint8_t>& bits) const {
    const std::size_t steps = trellis_steps_for(bits.size());
    for (const uint8_t bit : bits) {
        if (bit > 1) {
            throw std::invalid_argument("FEC input must contain only 0 and 1");
        }
    }

    std::vector<uint8_t> encoded;
    encoded.reserve(encoded_size(bits.size()));

    uint8_t state = 0;
    for (std::size_t index = 0; index < steps; ++index) {
        const uint8_t bit = index < bits.size() ? bits[index] : 0;
        const uint8_t reg = static_cast<uint8_t>((state << 1) | bit);
        encoded.push_back(output_bit(reg, GENERATOR_0));
        encoded.push_back(output_bit(reg, GENERATOR_1));
        state = reg & STATE_MASK;
    }

    return encoded;
}

std::vector<uint8_t> FecCodec::decode_soft(const std::vector<float>& soft_bits,
                                          std::size_t information_bit_count) const {
    const std::size_t steps = trellis_steps_for(information_bit_count);
    if (soft_bits.size() != encoded_size(information_bit_count)) {
        throw std::invalid_argument("Soft-bit count does not match the FEC block length");
    }
    for (const float value : soft_bits) {
        if (!std::isfinite(value)) {
            throw std::invalid_argument("Soft bits must be finite values");
        }
    }

    const std::vector<float> normalized_soft_bits = normalize_soft(soft_bits);

    const double infinity = std::numeric_limits<double>::infinity();
    std::array<double, STATE_COUNT> path_metrics;
    path_metrics.fill(infinity);
    path_metrics[0] = 0.0;

    std::vector<std::array<Decision, STATE_COUNT>> decisions(steps);
    for (std::size_t step = 0; step < steps; ++step) {
        std::array<double, STATE_COUNT> next_metrics;
        next_metrics.fill(infinity);

        const float received_0 = normalized_soft_bits[2 * step];
        const float received_1 = normalized_soft_bits[2 * step + 1];

        for (std::size_t state = 0; state < STATE_COUNT; ++state) {
            if (!std::isfinite(path_metrics[state])) {
                continue;
            }

            for (uint8_t input_bit = 0; input_bit <= 1; ++input_bit) {
                const uint8_t reg = static_cast<uint8_t>((state << 1) | input_bit);
                const uint8_t encoded_0 = output_bit(reg, GENERATOR_0);
                const uint8_t encoded_1 = output_bit(reg, GENERATOR_1);
                const float expected_0 = encoded_0 ? 1.0f : -1.0f;
                const float expected_1 = encoded_1 ? 1.0f : -1.0f;
                const double difference_0 = received_0 - expected_0;
                const double difference_1 = received_1 - expected_1;
                const double candidate_metric = path_metrics[state] +
                                                difference_0 * difference_0 +
                                                difference_1 * difference_1;
                const uint8_t next_state = reg & STATE_MASK;

                if (candidate_metric < next_metrics[next_state]) {
                    next_metrics[next_state] = candidate_metric;
                    decisions[step][next_state] = {
                        static_cast<uint8_t>(state), input_bit};
                }
            }
        }

        path_metrics = next_metrics;
    }

    if (!std::isfinite(path_metrics[0])) {
        throw std::runtime_error("FEC decoder could not find a terminated path");
    }

    std::vector<uint8_t> decoded(steps);
    uint8_t state = 0;
    for (std::size_t step = steps; step-- > 0;) {
        const Decision decision = decisions[step][state];
        decoded[step] = decision.input_bit;
        state = decision.previous_state;
    }

    decoded.resize(information_bit_count);
    return decoded;
}

FecDecodeDiagnostics FecCodec::decode_soft_detailed(
    const std::vector<float>& soft_bits,
    std::size_t information_bit_count) const {
    FecDecodeDiagnostics diagnostics;
    const std::vector<float> normalized_soft_bits = normalize_soft(soft_bits);
    diagnostics.decoded = decode_soft(normalized_soft_bits, information_bit_count);

    const auto reencoded = encode(diagnostics.decoded);
    if (reencoded.size() != normalized_soft_bits.size()) {
        throw std::runtime_error("FEC diagnostic re-encoding failed");
    }

    double magnitude_sum = 0.0;
    double square_sum = 0.0;
    for (const float value : normalized_soft_bits) {
        const double sample = static_cast<double>(value);
        magnitude_sum += std::abs(sample);
        square_sum += sample * sample;
    }
    diagnostics.mean_soft_magnitude = magnitude_sum / normalized_soft_bits.size();
    diagnostics.soft_rms = std::sqrt(square_sum / normalized_soft_bits.size());
    diagnostics.low_confidence_threshold = 0.25 * diagnostics.soft_rms;

    std::size_t current_unreliable_run = 0;
    //std::array<std::size_t, 4> sign_flips_by_quarter{};
    for (std::size_t index = 0; index < normalized_soft_bits.size(); ++index) {
        const float expected = reencoded[index] ? 1.0f : -1.0f;
        const float difference = normalized_soft_bits[index] - expected;
        diagnostics.path_metric += static_cast<double>(difference * difference);

        const bool received_one = normalized_soft_bits[index] >= 0.0f;
        if (received_one != static_cast<bool>(reencoded[index])) {
            ++diagnostics.sign_flip_estimate;

            //const std::size_t quarter = std::min<std::size_t>(3,4*index/normalized_soft_bits.size());

            //++sign_flips_by_quarter[quarter];
        }

        if (std::abs(normalized_soft_bits[index]) < diagnostics.low_confidence_threshold) {
            ++current_unreliable_run;
            diagnostics.longest_unreliable_run =
                std::max(diagnostics.longest_unreliable_run, current_unreliable_run);
        } else {
            current_unreliable_run = 0;
        }
    }
    //std::cout << "[FEC][QUARTERS]" << " q0=" << sign_flips_by_quarter[0] << " q1= " << sign_flips_by_quarter[1]
            //<< " q2=" << sign_flips_by_quarter[2] << " q3=" << sign_flips_by_quarter[3] << '\n';

    return diagnostics;
}

std::vector<uint8_t> FecCodec::interleave(const std::vector<uint8_t>& bits) const {
    return interleave_values(bits);
}

std::vector<uint8_t> FecCodec::deinterleave(const std::vector<uint8_t>& bits) const {
    return deinterleave_values(bits);
}

std::vector<float> FecCodec::deinterleave_soft(const std::vector<float>& soft_bits) const {
    return deinterleave_values(soft_bits);
}

std::vector<float> FecCodec::normalize_soft(const std::vector<float>& soft_bits) const {
    if (soft_bits.empty()) {
        return {};
    }

    double magnitude_sum = 0.0;
    for (const float value : soft_bits) {
        magnitude_sum += std::abs(static_cast<double>(value));
    }

    const double scale = magnitude_sum / static_cast<double>(soft_bits.size());
    if (!std::isfinite(scale) || scale < 1e-9) {
        return soft_bits;
    }

    std::vector<float> normalized;
    normalized.reserve(soft_bits.size());
    for (const float value : soft_bits) {
        normalized.push_back(value / static_cast<float>(scale));
    }
    return normalized;
}