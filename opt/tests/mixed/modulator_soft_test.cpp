#include "phy/modulator.h"

#include <complex>
#include <iostream>
#include <stdexcept>
#include <vector>

int main() {
    Modulator modulator;
    const auto impulse_upsampled =
        modulator.bpsk_modulate_impulse_upsampled({1, 0, 1}, 4);
    const std::vector<std::complex<float>> expected_upsampled{
        {1.0f, 0.0f}, {}, {}, {}, {-1.0f, 0.0f}, {}, {}, {}, {1.0f, 0.0f}, {}, {}, {}};
    if (impulse_upsampled != expected_upsampled) {
        std::cerr << "BPSK impulse upsampling produced unexpected samples\n";
        return 1;
    }

    const std::vector<std::complex<float>> samples{
        {0.9f, 4.0f}, {-0.2f, 3.0f}, {0.8f, -2.0f}, {0.75f, -1.0f},
        {-0.7f, 8.0f}, {0.0f, 5.0f}};

    Demodulator demodulator;
    const auto soft_bits = demodulator.bpsk_demodulate_soft(samples, 2, 1);
    const std::vector<float> expected{-0.2f, 0.75f, 0.0f};
    if (soft_bits != expected) {
        std::cerr << "Soft BPSK output did not preserve the sampled real values\n";
        return 1;
    }

    const auto hard_bits = demodulator.bpsk_demodulate(samples, 2, 1);
    if (hard_bits != std::vector<uint8_t>{0, 1, 1}) {
        std::cerr << "Hard BPSK decisions disagree with soft-value signs\n";
        return 1;
    }

    bool rejected_invalid_offset = false;
    try {
        demodulator.bpsk_demodulate_soft(samples, 2, 2);
    } catch (const std::invalid_argument&) {
        rejected_invalid_offset = true;
    }
    if (!rejected_invalid_offset) {
        std::cerr << "Soft BPSK accepted an invalid sampling offset\n";
        return 1;
    }

    std::cout << "Soft BPSK demodulator tests passed\n";
    return 0;
}