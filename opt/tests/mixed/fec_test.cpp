#include "phy/fec.h"
#include "phy/filter.h"
#include "phy/modulator.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <iostream>
#include <random>
#include <stdexcept>
#include <vector>

namespace {

std::vector<float> make_soft_bits(const std::vector<uint8_t>& bits) {
    std::vector<float> soft_bits;
    soft_bits.reserve(bits.size());
    for (const uint8_t bit : bits) {
        soft_bits.push_back(bit ? 1.0f : -1.0f);
    }
    return soft_bits;
}

bool require(bool condition, const char* message) {
    if (!condition) {
        std::cerr << message << '\n';
        return false;
    }
    return true;
}

std::vector<float> rrc_awgn_soft_symbols(const std::vector<uint8_t>& bits) {
    constexpr std::size_t SAMPLES_PER_SYMBOL = 8;
    constexpr double SAMPLE_RATE = 2000000.0;
    constexpr double SYMBOL_RATE = 250000.0;
    constexpr double ROLL_OFF = 0.35;
    constexpr int TAP_COUNT = 65;
    constexpr double SNR_DB = 3.0;

    Modulator modulator;
    RRCFilter filter;
    const auto taps = filter.root_raised_cosine(
        1.0, SAMPLE_RATE, SYMBOL_RATE, ROLL_OFF, TAP_COUNT);
    auto samples = modulator.bpsk_modulate_impulse_upsampled(bits, SAMPLES_PER_SYMBOL);
    samples = filter.filter(samples, taps);

    float peak = 0.0f;
    for (const auto& sample : samples) {
        peak = std::max(peak, std::abs(sample));
    }
    const float scale = peak > 0.7f ? 0.7f / peak : 1.0f;
    double signal_power = 0.0;
    for (auto& sample : samples) {
        sample *= scale;
        signal_power += std::norm(sample);
    }
    signal_power /= samples.size();

    const double noise_power = signal_power / std::pow(10.0, SNR_DB / 10.0);
    std::normal_distribution<float> noise(
        0.0f, static_cast<float>(std::sqrt(noise_power / 2.0)));
    std::mt19937 noise_rng(0x9abc);
    for (auto& sample : samples) {
        sample += std::complex<float>{noise(noise_rng), noise(noise_rng)};
    }

    const auto matched = filter.filter(samples, taps);
    constexpr std::size_t FILTER_DELAY = TAP_COUNT - 1;
    std::vector<float> soft_symbols;
    soft_symbols.reserve(bits.size());
    for (std::size_t bit = 0; bit < bits.size(); ++bit) {
        soft_symbols.push_back(matched[FILTER_DELAY + bit * SAMPLES_PER_SYMBOL].real());
    }
    return soft_symbols;
}

} // namespace

int main() {
    FecCodec codec;

    const std::vector<uint8_t> known_input{1};
    const std::vector<uint8_t> known_encoded{
        1, 1, 0, 1, 0, 0, 1, 1, 1, 1, 1, 0, 1, 1};
    const auto encoded_known = codec.encode(known_input);
    if (!require(encoded_known == known_encoded,
                 "Known-answer convolutional encoding mismatch")) {
        return 1;
    }

    const std::vector<uint8_t> input{
        1, 0, 1, 1, 0, 0, 1, 0, 0, 1, 1, 1, 0, 1, 0, 0};
    const auto encoded = codec.encode(input);
    if (!require(encoded.size() == 2 * (input.size() + 6),
                 "Encoded block has the wrong length")) {
        return 1;
    }

    const auto clean_decoded = codec.decode_soft(make_soft_bits(encoded), input.size());
    if (!require(clean_decoded == input, "Clean soft-decision round trip failed")) {
        return 1;
    }

    auto corrupted_soft_bits = make_soft_bits(encoded);
    corrupted_soft_bits[4] *= -1.0f;
    corrupted_soft_bits[17] *= -1.0f;
    const auto corrected = codec.decode_soft(corrupted_soft_bits, input.size());
    if (!require(corrected == input, "Viterbi decoder failed to correct symbol errors")) {
        return 1;
    }

    bool rejected_wrong_length = false;
    try {
        codec.decode_soft(make_soft_bits(encoded), input.size() + 1);
    } catch (const std::invalid_argument&) {
        rejected_wrong_length = true;
    }
    if (!require(rejected_wrong_length, "Decoder accepted an inconsistent block length")) {
        return 1;
    }

    std::mt19937 input_rng(0x1234);
    std::mt19937 noise_rng(0x5678);
    std::uniform_int_distribution<int> bit_distribution(0, 1);
    std::normal_distribution<float> channel_noise(0.0f, 0.65f);
    std::vector<uint8_t> noisy_input(4096);
    for (auto& bit : noisy_input) {
        bit = static_cast<uint8_t>(bit_distribution(input_rng));
    }

    std::size_t uncoded_errors = 0;
    for (const uint8_t bit : noisy_input) {
        const float received = (bit ? 1.0f : -1.0f) + channel_noise(noise_rng);
        if ((received >= 0.0f ? 1 : 0) != bit) {
            ++uncoded_errors;
        }
    }

    const auto noisy_encoded = codec.encode(noisy_input);
    std::vector<float> noisy_soft_bits;
    noisy_soft_bits.reserve(noisy_encoded.size());
    for (const uint8_t bit : noisy_encoded) {
        noisy_soft_bits.push_back((bit ? 1.0f : -1.0f) + channel_noise(noise_rng));
    }

    const auto noisy_decoded = codec.decode_soft(noisy_soft_bits, noisy_input.size());
    std::size_t decoded_errors = 0;
    for (std::size_t i = 0; i < noisy_input.size(); ++i) {
        if (noisy_decoded[i] != noisy_input[i]) {
            ++decoded_errors;
        }
    }
    if (!require(decoded_errors < uncoded_errors && decoded_errors * 100 < noisy_input.size(),
                 "Viterbi decoder did not improve BER on the deterministic AWGN channel")) {
        std::cerr << "Uncoded errors: " << uncoded_errors
                  << ", decoded errors: " << decoded_errors << '\n';
        return 1;
    }

    const auto uncoded_rrc_soft = rrc_awgn_soft_symbols(noisy_input);
    const auto coded_bits = codec.encode(noisy_input);
    const auto coded_rrc_soft = rrc_awgn_soft_symbols(coded_bits);
    const auto rrc_decoded = codec.decode_soft(coded_rrc_soft, noisy_input.size());
    std::size_t uncoded_rrc_errors = 0;
    std::size_t coded_rrc_errors = 0;
    for (std::size_t i = 0; i < noisy_input.size(); ++i) {
        if ((uncoded_rrc_soft[i] >= 0.0f ? 1 : 0) != noisy_input[i]) {
            ++uncoded_rrc_errors;
        }
        if (rrc_decoded[i] != noisy_input[i]) {
            ++coded_rrc_errors;
        }
    }
    std::cout << "RRC AWGN errors: uncoded " << uncoded_rrc_errors << ", decoded "
              << coded_rrc_errors << '\n';

    std::cout << "FEC AWGN errors: uncoded " << uncoded_errors << ", decoded " << decoded_errors
              << '\n';
    std::cout << "FEC encoder and soft-decision Viterbi tests passed\n";

    const auto interleaved = codec.interleave(encoded);
    const auto restored = codec.deinterleave(interleaved);
    if (!require(restored == encoded, "FEC interleaver round trip failed")) {
        return 1;
    }

    return 0;
}