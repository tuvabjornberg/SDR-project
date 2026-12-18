#include "common/config.h"
#include "phy/filter.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

constexpr double PI = 3.14159265358979323846;
constexpr std::size_t RESPONSE_POINTS = 4097;
constexpr std::size_t BENCHMARK_SAMPLES = 32768;
constexpr std::size_t BENCHMARK_REPEATS = 5;
constexpr double MIN_MAGNITUDE = 1e-12;

struct ResponsePoint {
    double frequency_hz;
    double rrc_db;
    double cascade_db;
    double ideal_rrc_db;
    double ideal_cascade_db;
};

struct Metrics {
    double passband_ripple_db = 0.0;
    double stopband_attenuation_db = 0.0;
    double cascade_passband_ripple_db = 0.0;
    double cascade_stopband_attenuation_db = 0.0;
    double peak_symbol_isi_db = 0.0;
    double filter_ns_per_sample = 0.0;
};

double to_db(double magnitude) {
    return 20.0 * std::log10(std::max(magnitude, MIN_MAGNITUDE));
}

double ideal_raised_cosine(double frequency_hz) {
    const double passband_edge = (1.0 - ROLL_OFF_FACTOR) * SYMBOL_RATE / 2.0;
    const double stopband_edge = (1.0 + ROLL_OFF_FACTOR) * SYMBOL_RATE / 2.0;
    if (frequency_hz <= passband_edge)
        return 1.0;
    if (frequency_hz >= stopband_edge)
        return 0.0;
    return 0.5 * (1.0 + std::cos(PI * (frequency_hz - passband_edge) /
                                (ROLL_OFF_FACTOR * SYMBOL_RATE)));
}

std::vector<ResponsePoint> calculate_response(const std::vector<float>& taps) {
    std::vector<ResponsePoint> points;
    points.reserve(RESPONSE_POINTS);

    for (std::size_t point = 0; point < RESPONSE_POINTS; ++point) {
        const double frequency_hz = (SAMPLE_FREQ / 2.0) * point / (RESPONSE_POINTS - 1);
        std::complex<double> response{};
        for (std::size_t tap = 0; tap < taps.size(); ++tap) {
            const double phase = -2.0 * PI * frequency_hz * tap / SAMPLE_FREQ;
            response += static_cast<double>(taps[tap]) * std::polar(1.0, phase);
        }

        const double magnitude = std::abs(response);
        const double cascade_magnitude = magnitude * magnitude;
        const double ideal_cascade = ideal_raised_cosine(frequency_hz);
        points.push_back({frequency_hz, to_db(magnitude), to_db(cascade_magnitude),
                          to_db(std::sqrt(ideal_cascade)), to_db(ideal_cascade)});
    }

    return points;
}

std::vector<float> cascade_taps(const std::vector<float>& taps) {
    std::vector<float> result(taps.size() * 2 - 1, 0.0f);
    for (std::size_t left = 0; left < taps.size(); ++left) {
        for (std::size_t right = 0; right < taps.size(); ++right)
            result[left + right] += taps[left] * taps[right];
    }
    return result;
}

std::pair<double, double> band_metrics(const std::vector<ResponsePoint>& response,
                                      bool cascade) {
    const double passband_edge = (1.0 - ROLL_OFF_FACTOR) * SYMBOL_RATE / 2.0;
    const double stopband_edge = (1.0 + ROLL_OFF_FACTOR) * SYMBOL_RATE / 2.0;
    double passband_min = std::numeric_limits<double>::infinity();
    double passband_max = -std::numeric_limits<double>::infinity();
    double stopband_max = -std::numeric_limits<double>::infinity();

    for (const auto& point : response) {
        const double value = cascade ? point.cascade_db : point.rrc_db;
        if (point.frequency_hz <= passband_edge) {
            passband_min = std::min(passband_min, value);
            passband_max = std::max(passband_max, value);
        }
        if (point.frequency_hz >= stopband_edge)
            stopband_max = std::max(stopband_max, value);
    }

    return {passband_max - passband_min, -stopband_max};
}

double peak_symbol_isi_db(const std::vector<float>& taps) {
    const auto combined = cascade_taps(taps);
    const std::size_t center = combined.size() / 2;
    const double main_tap = std::abs(combined[center]);
    double peak_isi = 0.0;

    for (std::size_t offset = SAMPLES_PER_SYMBOL; offset <= center; offset += SAMPLES_PER_SYMBOL) {
        peak_isi = std::max(peak_isi, std::abs(static_cast<double>(combined[center - offset])));
        const std::size_t right = center + offset;
        if (right < combined.size())
            peak_isi = std::max(peak_isi, std::abs(static_cast<double>(combined[right])));
    }

    return to_db(peak_isi / std::max(main_tap, MIN_MAGNITUDE));
}

double benchmark_filter(RRCFilter& filter, const std::vector<float>& taps,
                        const std::vector<std::complex<float>>& input) {
    std::vector<double> elapsed_ns_per_sample;
    elapsed_ns_per_sample.reserve(BENCHMARK_REPEATS);
    volatile float result_guard = 0.0f;

    filter.filter(input, taps);
    for (std::size_t repeat = 0; repeat < BENCHMARK_REPEATS; ++repeat) {
        const auto start = std::chrono::steady_clock::now();
        const auto output = filter.filter(input, taps);
        const auto end = std::chrono::steady_clock::now();
        result_guard += output[output.size() / 2].real();
        const double elapsed_ns =
            std::chrono::duration<double, std::nano>(end - start).count();
        elapsed_ns_per_sample.push_back(elapsed_ns / input.size());
    }

    std::sort(elapsed_ns_per_sample.begin(), elapsed_ns_per_sample.end());
    (void)result_guard;
    return elapsed_ns_per_sample[elapsed_ns_per_sample.size() / 2];
}

bool write_outputs(const std::filesystem::path& output_dir,
                   const std::vector<int>& tap_counts) {
    std::filesystem::create_directories(output_dir);
    std::ofstream response_csv(output_dir / "response.csv");
    std::ofstream metrics_csv(output_dir / "metrics.csv");
    if (!response_csv || !metrics_csv) {
        std::cerr << "Could not open RRC sweep output files in " << output_dir << '\n';
        return false;
    }

    response_csv << "tap_count,frequency_hz,rrc_db,tx_rx_db,ideal_rrc_db,ideal_tx_rx_db\n";
    response_csv << std::setprecision(12);
    metrics_csv << "tap_count,passband_ripple_db,stopband_attenuation_db,"
                   "cascade_passband_ripple_db,cascade_stopband_attenuation_db,"
                   "peak_symbol_isi_db,filter_ns_per_sample\n";
    metrics_csv << std::setprecision(9);

    std::vector<std::complex<float>> input(BENCHMARK_SAMPLES);
    for (std::size_t index = 0; index < input.size(); ++index) {
        const int real = static_cast<int>(index % 31) - 15;
        const int imag = static_cast<int>(index % 23) - 11;
        input[index] = {real / 15.0f, imag / 11.0f};
    }

    RRCFilter filter;
    for (const int tap_count : tap_counts) {
        const auto coefficients = filter.root_raised_cosine(
            GAIN, SAMPLE_FREQ, SYMBOL_RATE, ROLL_OFF_FACTOR, tap_count);
        const auto response = calculate_response(coefficients);
        for (const auto& point : response) {
            response_csv << tap_count << ',' << point.frequency_hz << ',' << point.rrc_db << ','
                         << point.cascade_db << ',' << point.ideal_rrc_db << ','
                         << point.ideal_cascade_db << '\n';
        }

        const auto [passband_ripple, stopband_attenuation] = band_metrics(response, false);
        const auto [cascade_ripple, cascade_stopband_attenuation] = band_metrics(response, true);
        const double filter_ns_per_sample = benchmark_filter(filter, coefficients, input);
        metrics_csv << tap_count << ',' << passband_ripple << ',' << stopband_attenuation << ','
                    << cascade_ripple << ',' << cascade_stopband_attenuation << ','
                    << peak_symbol_isi_db(coefficients) << ',' << filter_ns_per_sample << '\n';
    }

    return response_csv.good() && metrics_csv.good();
}

} // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        std::cerr << "Usage: rrc_response_sweep <output-dir> [odd-tap-count ...]\n"
                     "Default tap counts: 17 25 33 41 49 57 65\n";
        return 2;
    }

    std::vector<int> tap_counts;
    try {
        for (int index = 2; index < argc; ++index) {
            std::size_t parsed = 0;
            const std::string value(argv[index]);
            const auto count = std::stoul(value, &parsed);
            if (parsed != value.size() || count == 0 || count % 2 == 0 ||
                count > static_cast<unsigned long>(std::numeric_limits<int>::max()))
                throw std::invalid_argument("tap count must be a positive odd integer");
            tap_counts.push_back(static_cast<int>(count));
        }
    } catch (const std::exception&) {
        std::cerr << "Tap counts must be positive odd integers.\n";
        return 2;
    }

    if (tap_counts.empty())
        tap_counts = {17, 25, 33, 41, 49, 57, 65};

    if (!write_outputs(argv[1], tap_counts))
        return 1;

    std::cout << "Wrote response.csv and metrics.csv for " << tap_counts.size()
              << " tap counts to " << argv[1] << '\n';
    return 0;
}
