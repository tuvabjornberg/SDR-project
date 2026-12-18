#include "common/config.h"
#include "phy/fec.h"
#include "phy/filter.h"
#include "phy/modulator.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <iostream>
#include <numeric>
#include <random>
#include <stdexcept>
#include <vector>

using cf = std::complex<float>;
static int failures = 0;

void check(bool condition, const char* name)
{
	if (condition) {
    	std::cout << "[PASS] " << name << '\n';
	} else {
    	std::cout << "[FAIL] " << name << '\n';
    	++failures;
	}
}

std::vector<float> to_soft(const std::vector<uint8_t>& bits)
{
	std::vector<float> soft;
	soft.reserve(bits.size());
	for (uint8_t bit : bits)
    	soft.push_back(bit ? 1.0f : -1.0f);
	return soft;
}

// ------------------------------------------------------------
// TEST RRC coefficients
// ------------------------------------------------------------
void test_rrc_coefficients()
{
	RRCFilter filter;
	const auto taps = filter.root_raised_cosine(
    	GAIN,
    	SAMPLE_FREQ,
    	SYMBOL_RATE,
    	ROLL_OFF_FACTOR,
    	TAPS
	);
	check(taps.size() == 65, "RRC tap count");
	float symmetry_error = 0.0f;
	for (std::size_t i = 0; i < taps.size(); ++i) {
    	symmetry_error = std::max(
        	symmetry_error,
        	std::abs(taps[i] - taps[taps.size() - 1 - i])
    	);
	}
	check(symmetry_error < 1e-5f, "RRC coefficient symmetry");
	const double sum = std::accumulate(
    	taps.begin(), taps.end(), 0.0
	);
	check(std::abs(sum - GAIN) < 1e-5,
      	"RRC coefficient normalization");
	std::cout << "RRC coefficient sum: " << sum << '\n';
	std::cout << "RRC symmetry error: " << symmetry_error << '\n';
}

// ------------------------------------------------------------
// TEST FIR convolution
// ------------------------------------------------------------
void test_fir()
{
	RRCFilter filter;
	const auto taps = filter.root_raised_cosine(
    	GAIN,
    	SAMPLE_FREQ,
    	SYMBOL_RATE,
    	ROLL_OFF_FACTOR,
    	TAPS
	);
	std::vector<cf> input(1024);
	for (std::size_t i = 0; i < input.size(); ++i) {
    	input[i] = cf(
        	static_cast<float>(i % 17) / 17.0f,
        	static_cast<float>(i % 11) / 11.0f
    	);
	}
	const auto reference = filter.filter(input, taps);
	const auto optimized = filter.filter_symmetric(input, taps);
	float max_error = 0.0f;
	for (std::size_t i = 0; i < reference.size(); ++i) {
    	max_error = std::max(
        	max_error,
        	std::abs(reference[i] - optimized[i])
    	);
	}
	check(reference.size() == optimized.size() &&
      	max_error < 1e-4f,
      	"Symmetric FIR matches ordinary FIR");
	std::cout << "Maximum FIR error: " << max_error << '\n';
}

// ------------------------------------------------------------
// TEST RRC matched-filter timing
// ------------------------------------------------------------
void test_rrc_timing()
{
	RRCFilter filter;
	const auto taps = filter.root_raised_cosine(
    	GAIN,
    	SAMPLE_FREQ,
    	SYMBOL_RATE,
    	ROLL_OFF_FACTOR,
    	TAPS
	);
	std::vector<cf> impulse(256, cf{0.0f, 0.0f});
	constexpr std::size_t impulse_position = 64;
	impulse[impulse_position] = cf{1.0f, 0.0f};
	const auto tx = filter.filter(impulse, taps);
	const auto rx = filter.filter(tx, taps);
	std::size_t peak_index = 0;
	float peak_magnitude = 0.0f;
	for (std::size_t i = 0; i < rx.size(); ++i) {
    	const float magnitude = std::abs(rx[i]);
    	if (magnitude > peak_magnitude) {
        	peak_magnitude = magnitude;
        	peak_index = i;
    	}
	}
	const std::size_t expected_peak =
    	impulse_position + TAPS - 1;
	check(peak_index == expected_peak,
      	"RRC combined group delay");
	std::cout << "Expected peak: " << expected_peak << '\n';
	std::cout << "Measured peak: " << peak_index << '\n';
	float max_isi = 0.0f;
	for (int k = -8; k <= 8; ++k) {
    	if (k == 0)
        	continue;
    	const int index =
        	static_cast<int>(peak_index) +
        	k * static_cast<int>(SAMPLES_PER_SYMBOL);
    	if (index < 0 ||
        	index >= static_cast<int>(rx.size()))
        	continue;
    	const float relative_isi =
        	std::abs(rx[index]) / peak_magnitude;
    	max_isi = std::max(max_isi, relative_isi);
	}
	std::cout << "Maximum relative symbol-spaced ISI: "
          	<< max_isi << '\n';
	check(max_isi < 0.1f,
      	"RRC symbol-spaced ISI");
}

// ------------------------------------------------------------
// TEST BPSK hard and soft demodulation
// ------------------------------------------------------------
void test_bpsk()
{
	Modulator modulator;
	Demodulator demodulator;
	const std::vector<uint8_t> bits{
    	0, 1, 0, 1, 1, 0, 0, 1
	};
	const auto samples =
    	modulator.bpsk_modulate(bits, SAMPLES_PER_SYMBOL);
	const auto hard = demodulator.bpsk_demodulate(
    	samples, SAMPLES_PER_SYMBOL, 0
	);
	const auto soft = demodulator.bpsk_demodulate_soft(
    	samples, SAMPLES_PER_SYMBOL, 0
	);
	check(hard == bits, "BPSK hard-decision round trip");
	bool soft_correct = soft.size() == bits.size();
	for (std::size_t i = 0; i < soft.size(); ++i) {
    	const float expected = bits[i] ? 1.0f : -1.0f;
    	if (std::abs(soft[i] - expected) > 1e-6f)
        	soft_correct = false;
	}
	check(soft_correct, "BPSK soft-decision polarity");
}

// ------------------------------------------------------------
// TEST FEC encoder and Viterbi decoder
// ------------------------------------------------------------
void test_fec()
{
	FecCodec codec;
	const std::vector<uint8_t> bits{
    	1, 0, 1, 1, 0, 0, 1, 0,
    	1, 1, 0, 1, 0, 0, 1, 1
	};
	const auto encoded = codec.encode(bits);
	check(encoded.size() == 2 * (bits.size() + 6),
      	"FEC encoded length");
	const auto decoded = codec.decode_soft(
    	to_soft(encoded), bits.size()
	);
	check(decoded == bits, "Viterbi noiseless decoding");
	auto corrupted = to_soft(encoded);
	corrupted[4] *= -1.0f;
	corrupted[17] *= -1.0f;
	const auto corrected = codec.decode_soft(
    	corrupted, bits.size()
	);
	check(corrected == bits,
      	"Viterbi controlled error correction");
	const auto interleaved = codec.interleave(encoded);
	const auto restored = codec.deinterleave(interleaved);
	check(restored == encoded,
      	"FEC interleaver round trip");
	const auto interleaved_soft =
    	to_soft(interleaved);
	const auto restored_soft =
    	codec.deinterleave_soft(interleaved_soft);
	const auto decoded_interleaved = codec.decode_soft(
    	restored_soft, bits.size()
	);
	check(decoded_interleaved == bits,
      	"FEC soft deinterleaving and decoding");
}

// ------------------------------------------------------------
// TEST Controlled AWGN comparison
// ------------------------------------------------------------
void test_awgn()
{
	FecCodec codec;
	std::mt19937 bit_rng(12345);
	std::mt19937 noise_rng(67890);
	std::uniform_int_distribution<int> bit_dist(0, 1);
	std::normal_distribution<float> noise(0.0f, 0.65f);
	std::vector<uint8_t> information(4096);
	for (auto& bit : information)
    	bit = static_cast<uint8_t>(bit_dist(bit_rng));
	std::size_t uncoded_errors = 0;
	for (uint8_t bit : information) {
    	const float received =
        	(bit ? 1.0f : -1.0f) + noise(noise_rng);
    	if ((received >= 0.0f ? 1 : 0) != bit)
        	++uncoded_errors;
	}
	const auto encoded = codec.encode(information);
	std::vector<float> soft;
	soft.reserve(encoded.size());
	for (uint8_t bit : encoded) {
    	soft.push_back(
        	(bit ? 1.0f : -1.0f) + noise(noise_rng)
    	);
	}
	const auto decoded = codec.decode_soft(
    	soft, information.size()
	);
	std::size_t coded_errors = 0;
	for (std::size_t i = 0; i < information.size(); ++i) {
    	if (decoded[i] != information[i])
        	++coded_errors;
	}
	std::cout << "AWGN uncoded errors: "
          	<< uncoded_errors << '\n';
	std::cout << "AWGN coded errors: "
          	<< coded_errors << '\n';
	check(coded_errors < uncoded_errors,
      	"FEC improves deterministic AWGN BER");
}

// ------------------------------------------------------------
// MAIN
// ------------------------------------------------------------
int main()
{
	std::cout << "\nDSP VERIFICATION TEST\n\n";
	test_rrc_coefficients();
	test_fir();
	test_rrc_timing();
	test_bpsk();
	test_fec();
	test_awgn();
	std::cout << "\n";
	if (failures == 0) {
    	std::cout << "ALL DSP TESTS PASSED\n";
    	return 0;
	}
	std::cout << failures << " DSP TESTS FAILED\n";
	return 1;
}

