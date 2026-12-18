#include "common/config.h"
#include "mac/preamble.h"
#include "phy/filter.h"
#include "phy/modulator.h"
#include "phy/synchronizer.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <iostream>
#include <vector>

using cf = std::complex<float>;

constexpr double PI = 3.14159265358979323846;

struct TestCase {
	const char* name;
	double injected_cfo_hz;
	double coarse_cfo_hz;
	std::size_t delay_samples;
};

std::vector<uint8_t> make_preamble_bits()
{
	std::vector<uint8_t> bits;
	bits.reserve(PREAMBLE_SIZE);
	for (int i = PREAMBLE_SIZE - 1; i >= 0; --i) {
    	bits.push_back(
        	(BARKER_PREAMBLE >> i) & 1U
    	);
	}
	return bits;
}

bool run_test(const TestCase& test)
{
	Modulator modulator;
	RRCFilter filter;
	const auto taps = filter.root_raised_cosine(
    	GAIN,
    	SAMPLE_FREQ,
    	SYMBOL_RATE,
    	ROLL_OFF_FACTOR,
    	TAPS
	);
	// Build preamble and append symbols so the
	// correlator has a complete filtered waveform.
	auto bits = make_preamble_bits();
	for (int i = 0; i < 32; ++i)
    	bits.push_back(static_cast<uint8_t>(i & 1));
	auto samples =
    	modulator.bpsk_modulate_impulse_upsampled(
        	bits, SAMPLES_PER_SYMBOL
    	);
	// TX RRC
	samples = filter.filter(samples, taps);
	// Insert known delay before the waveform.
	std::vector<cf> delayed(
    	test.delay_samples, cf{0.0f, 0.0f}
	);
	delayed.insert(
    	delayed.end(),
    	samples.begin(),
    	samples.end()
	);
	// Apply known physical CFO.
	for (std::size_t n = 0; n < delayed.size(); ++n) {
    	const double phase =
        	2.0 * PI *
        	test.injected_cfo_hz *
        	static_cast<double>(n) /
        	SAMPLE_FREQ;
    	delayed[n] *= cf(
        	static_cast<float>(std::cos(phase)),
        	static_cast<float>(std::sin(phase))
    	);
	}
	// RX RRC
	auto matched = filter.filter(delayed, taps);
	// Apply the same coarse CFO correction
	// used by your RX pipeline.
	for (std::size_t n = 0; n < matched.size(); ++n) {
    	const double phase =
        	-2.0 * PI *
        	test.coarse_cfo_hz *
        	static_cast<double>(n) /
        	SAMPLE_FREQ;
    	matched[n] *= cf(
        	static_cast<float>(std::cos(phase)),
        	static_cast<float>(std::sin(phase))
    	);
	}
	// Use two identical RX channels, matching
	// your current MRC synchronization setup.
	std::vector<std::vector<cf>> rx{
    	matched, matched
	};
	Synchronizer synchronizer(2);
	const auto detections = synchronizer.process(rx);
	if (detections.empty()) {
    	std::cout << "[FAIL] " << test.name
              	<< ": no preamble detected\n";
    	return false;
	}
	const std::size_t expected_offset =
    	test.delay_samples + TAPS - 1;
	// Choose the detection closest to the known position.
	const auto best = std::min_element(
    	detections.begin(),
    	detections.end(),
    	[expected_offset](const Detection& a,
                      	const Detection& b) {
        	const auto distance = [expected_offset](
            	std::size_t offset) {
            	return offset > expected_offset
                	? offset - expected_offset
                	: expected_offset - offset;
        	};
        	return distance(a.offset) < distance(b.offset);
    	}
	);
	const double expected_residual_cfo =
    	test.injected_cfo_hz - test.coarse_cfo_hz;
	const double timing_error =
    	static_cast<double>(best->offset) -
    	static_cast<double>(expected_offset);
	const double cfo_error =
    	best->cfo_hz - expected_residual_cfo;
	const bool timing_ok =
    	std::abs(timing_error) <= 4.0;
	const bool cfo_ok =
    	std::abs(cfo_error) <= 50.0;
	std::cout
    	<< "\nTest: " << test.name
    	<< "\n  Expected offset: " << expected_offset
    	<< "\n  Detected offset: " << best->offset
    	<< "\n  Timing error: " << timing_error
    	<< " samples"
    	<< "\n  Expected residual CFO: "
    	<< expected_residual_cfo
    	<< " Hz"
    	<< "\n  Estimated residual CFO: "
    	<< best->cfo_hz
    	<< " Hz"
    	<< "\n  CFO error: " << cfo_error
    	<< " Hz"
    	<< "\n  Correlation metric: "
    	<< best->metric
    	<< '\n';
	const bool passed = timing_ok && cfo_ok;
	std::cout << (passed ? "[PASS] " : "[FAIL] ")
          	<< test.name << '\n';
	return passed;
}

int main()
{
	const std::vector<TestCase> tests{
    	{"No CFO", 0.0, 0.0, 1000},
    	{"CFO +100 Hz", 100.0, 0.0, 1000},
    	{"CFO -100 Hz", -100.0, 0.0, 1000},
    	{"CFO +1000 Hz", 1000.0, 0.0, 1000},
    	{"CFO -1000 Hz", -1000.0, 0.0, 1000},
    	{"Coarse CFO correction", 1780.0, 1780.0, 1000},
    	{"Residual CFO +220 Hz", 2000.0, 1780.0, 1000},
    	{"Residual CFO -780 Hz", 1000.0, 1780.0, 1000},
    	{"Different sample delay", 100.0, 0.0, 1500}
	};
	int failures = 0;
	for (const auto& test : tests) {
    	if (!run_test(test))
        	++failures;
	}
	std::cout << "\n================================\n";
	if (failures == 0) {
    	std::cout << "ALL SYNC/CFO TESTS PASSED\n";
    	return 0;
	}
	std::cout << failures
          	<< " SYNC/CFO TESTS FAILED\n";
	return 1;
}

