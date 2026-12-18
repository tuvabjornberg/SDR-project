#include "common/config.h"
#include "phy/filter.h"

#include <uhd/stream.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/types/stream_cmd.hpp>
#include <uhd/usrp/multi_usrp.hpp>
#include <uhd/types/filters.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

namespace {

using Cvec = std::vector<std::complex<float>>;
using Cd = std::complex<double>;

constexpr std::size_t CHANNEL = 0;
constexpr double TONE_HZ = 100e3;
constexpr std::size_t TONE_SAMPLES = 400000;
constexpr float TONE_AMP = 0.5f;
constexpr double CAPTURE_SECONDS = 1.0;
constexpr std::size_t WIN = 2048;

// RRC/FIR parameters
constexpr std::array<double, 16> RRC_SWEEP_HZ = {
    25e3, 37.5e3, 50e3, 62.5e3, 75e3, 87.5e3, 100e3, 112.5e3,
    125e3, 137.5e3, 150e3, 162.5e3, 168.75e3, 175e3, 187.5e3, 200e3};
constexpr double RRC_EXPECTED_STEP_HZ = 5e3;
constexpr double RRC_EXPECTED_EXTRA_HZ = 100e3;
constexpr std::array<double, 18> FIR_SWEEP_HZ = {
    25e3, 50e3, 75e3, 100e3, 125e3, 150e3, 160e3, 168.75e3, 175e3,
    180e3, 190e3, 200e3, 225e3, 250e3, 300e3, 400e3, 500e3, 600e3};
constexpr double FIR_RESPONSE_TOLERANCE_DB = 6.0;
constexpr double MIN_RESPONSE_SNR_DB = 20.0;
constexpr int RRC_TAP_COUNT = 49;

struct Range {
    std::size_t begin = 0;
    std::size_t end = 0;
    double peak_window_power = 0.0;
    bool ok = false;
};

struct Stats {
    double power_dbfs = -200.0;
    double snr_db = 0.0;
    double tone_hz = 0.0;
    double peak = 0.0;
};

enum class SweepMode {
    None,
    FourTapFir,
    RrcRx,
    RrcTxRx
};

std::vector<int16_t> quantized_rrc_taps(
    double sampling_frequency,
    int tap_count)
{
    RRCFilter filter;
    const auto float_taps = filter.root_raised_cosine(
        GAIN,
        sampling_frequency,
        SYMBOL_RATE,
        ROLL_OFF_FACTOR,
        tap_count);

    float peak = 0.0f;
    for (const float tap : float_taps)
        peak = std::max(peak, std::abs(tap));

    if (peak == 0.0f)
        throw std::runtime_error("RRC coefficients have zero magnitude");

    std::vector<int16_t> taps;
    taps.reserve(float_taps.size());

    for (const float tap : float_taps) {
        const int value = std::lround(
            (tap / peak) * 32767.0f);

        taps.push_back(static_cast<int16_t>(std::clamp(
            value,
            static_cast<int>(std::numeric_limits<int16_t>::min()),
            static_cast<int>(std::numeric_limits<int16_t>::max()))));
    }

    return taps;
}

double fir_magnitude(const std::vector<int16_t>& taps, double frequency_hz) {
    Cd response{};
    for (std::size_t index = 0; index < taps.size(); ++index) {
        const double phase = -2.0 * M_PI * frequency_hz * static_cast<double>(index) / SAMPLE_FREQ;
        response += (static_cast<double>(taps[index]) / 32768.0) * std::polar(1.0, phase);
    }
    return std::abs(response);
}

std::vector<double> window_powers(const Cvec& samples) {
    std::vector<double> powers;
    for (std::size_t i = 0; i + WIN <= samples.size(); i += WIN) {
        double sum = 0.0;
        for (std::size_t k = 0; k < WIN; ++k)
            sum += std::norm(samples[i + k]);
        powers.push_back(sum / WIN);
    }
    return powers;
}

double noise_floor(const Cvec& samples) {
    auto powers = window_powers(samples);
    if (powers.empty())
        return 1e-20;
    std::sort(powers.begin(), powers.end());
    return std::max(powers[powers.size() / 10], 1e-20);
}

double mean_power(const Cvec& samples) {
    if (samples.empty())
        return 0.0;
    double sum = 0.0;
    for (const auto& sample : samples)
        sum += std::norm(sample);
    return sum / samples.size();
}

double peak_amplitude(const Cvec& samples) {
    double peak = 0.0;
    for (const auto& sample : samples)
        peak = std::max(peak, static_cast<double>(std::abs(sample)));
    return peak;
}

bool save_samples(const std::string& path, const Cvec& samples) {
    std::ofstream output(path);
    if (!output)
        return false;
    output << "sample_index,i,q\n" << std::setprecision(9);
    for (std::size_t n = 0; n < samples.size(); ++n)
        output << n << ',' << samples[n].real() << ',' << samples[n].imag() << '\n';
    return output.good();
}

Range find_active(const Cvec& samples) {
    Range range;
    const auto powers = window_powers(samples);
    if (powers.size() < 8)
        return range;

    range.peak_window_power = *std::max_element(powers.begin(), powers.end());
    std::size_t first = powers.size();
    std::size_t last = 0;
    for (std::size_t i = 0; i < powers.size(); ++i) {
        if (powers[i] >= 0.5 * range.peak_window_power) {
            first = std::min(first, i);
            last = std::max(last, i + 1);
        }
    }
    if (last < first + 4)
        return range;

    range.begin = (first + 1) * WIN;
    range.end = (last - 1) * WIN;
    range.ok = true;
    return range;
}

Stats measure(const Cvec& samples, const Range& range, double noise) {
    Stats stats;
    double power = 0.0;
    Cd phase_step{};
    for (std::size_t n = range.begin; n < range.end; ++n) {
        power += std::norm(samples[n]);
        stats.peak = std::max(stats.peak, static_cast<double>(std::abs(samples[n])));
        if (n + 1 < range.end)
            phase_step += Cd(samples[n + 1]) * std::conj(Cd(samples[n]));
    }

    power /= static_cast<double>(range.end - range.begin);
    stats.power_dbfs = 10.0 * std::log10(std::max(power, 1e-20));
    stats.snr_db = 10.0 * std::log10(std::max(power - noise, 1e-20) / noise);
    stats.tone_hz = std::arg(phase_step) * SAMPLE_FREQ / (2.0 * M_PI);
    return stats;
}

bool parse_options(int argc, char** argv, std::optional<double>& reference_dbfs,
                   std::optional<std::string>& dump_path, std::string& fpga_path,
                   std::string& response_csv_path, SweepMode& sweep_mode,
                   std::optional<double>& master_clock_rate, bool& untimed) {
    for (int i = 1; i < argc; ++i) {
        const std::string option(argv[i]);
        if (option == "--reference-dbfs" && i + 1 < argc) {
            try {
                reference_dbfs = std::stod(argv[++i]);
            } catch (const std::exception&) {
                return false;
            }
        } else if (option == "--dump-samples" && i + 1 < argc) {
            dump_path = argv[++i];
        } else if (option == "--fpga" && i + 1 < argc) {
            fpga_path = argv[++i];
        } else if (option == "--fir-sweep") {
            sweep_mode = SweepMode::FourTapFir;
        } else if (option == "--rrc-sweep-rx") {
            sweep_mode = SweepMode::RrcRx;
        } else if (option == "--rrc-sweep-tx-rx") {
            sweep_mode = SweepMode::RrcTxRx;
        } else if (option == "--response-csv" && i + 1 < argc) {
            response_csv_path = argv[++i];
        } else if (option == "--master-clock-rate" && i + 1 < argc) {
            try {
                master_clock_rate = std::stod(argv[++i]);
            } catch (const std::exception&) {
                return false;
            }
        } else if (option == "--untimed") {
            untimed = true;
        } else {
            return false;
        }
    }
    return true;
}

} // namespaces

int main(int argc, char** argv) {

    std::optional<double> reference_dbfs;
    std::optional<std::string> dump_path;
    std::string fpga_path;
    std::string response_csv_path = "fir_response.csv";
    std::optional<double> master_clock_rate;
    bool untimed = false;
    SweepMode sweep_mode = SweepMode::None;
    if (!parse_options(argc, argv, reference_dbfs, dump_path, fpga_path, response_csv_path,
                       sweep_mode, master_clock_rate, untimed)) {
        std::cerr << "Usage: siso_tone_test [--reference-dbfs <baseline dBFS>] "
                                         "[--dump-samples <capture.csv>] [--fpga <image.bin>] "
                                         "[--fir-sweep | --rrc-sweep-rx | --rrc-sweep-tx-rx] "
                                         "[--response-csv <path.csv>] "
                                         "[--master-clock-rate <Hz>] [--untimed]\n";
        return 2;
    }

    std::cout << "FPGA image: " << (fpga_path.empty() ? "UHD default" : fpga_path) << '\n';
    std::string usrp_args = TX_SERIAL;
    if (!fpga_path.empty())
        usrp_args += ",fpga=" + fpga_path;
    auto usrp = uhd::usrp::multi_usrp::make(usrp_args);


    if (master_clock_rate)
        usrp->set_master_clock_rate(*master_clock_rate);
    std::cout << "Master clock rate: " << usrp->get_master_clock_rate() << " Hz\n";
    usrp->set_clock_source(TX_REF);
    usrp->set_tx_subdev_spec(TX_SUBDEV);
    usrp->set_rx_subdev_spec(RX_SUBDEV);

    usrp->set_tx_rate(TX_RATE, CHANNEL);
    usrp->set_tx_freq(TX_FREQ, CHANNEL);
    usrp->set_tx_gain(TX_GAIN, CHANNEL);
    usrp->set_tx_bandwidth(TX_BANDWIDTH, CHANNEL);
    usrp->set_tx_antenna(TX_ANT, CHANNEL);

    usrp->set_rx_rate(RX_RATE, CHANNEL);
    usrp->set_rx_freq(RX_FREQ, CHANNEL);
    usrp->set_rx_gain(RX_GAIN, CHANNEL);
    usrp->set_rx_bandwidth(RX_BANDWIDTH, CHANNEL);
    usrp->set_rx_antenna(RX_ANT, CHANNEL);

    ////


    // See availabe rx filters for the chosen channel

    std::cout << "Available RX filters:\n";
    for (const auto& name : usrp->get_rx_filter_names(CHANNEL)) {
        const auto filter = usrp->get_rx_filter(name, CHANNEL);
        const auto fir =
            std::dynamic_pointer_cast<uhd::digital_filter_fir<int16_t>>(filter);
        std::cout << "  - " << name;
        if (fir)
            std::cout << " (" << fir->get_taps().size() << " FIR taps)";
        std::cout << "\n";
    }

    // See available tx filters for the chosen channel

    std::cout << "Available TX filters:\n";
    for (const auto& name : usrp->get_tx_filter_names(CHANNEL)) {
        const auto filter = usrp->get_tx_filter(name, CHANNEL);
        const auto fir =
            std::dynamic_pointer_cast<uhd::digital_filter_fir<int16_t>>(filter);
        std::cout << "  - " << name;
        if (fir)
            std::cout << " (" << fir->get_taps().size() << " FIR taps)";
        std::cout << "\n";
    }

    // Find FIR_1 filter for rx and tx (FIR_1 is the wanted filter in the AD9361)
    std::string rx_fir_name;
    std::shared_ptr<uhd::digital_filter_fir<int16_t>> rx_fir;
    for (const auto& name : usrp->get_rx_filter_names(CHANNEL)) {
        if (name.rfind("/FIR_1") != std::string::npos) {
            rx_fir_name = name;
            rx_fir = std::dynamic_pointer_cast<uhd::digital_filter_fir<int16_t>>(
                usrp->get_rx_filter(name, CHANNEL));
            if (rx_fir)
                break;
        }
    }

    std::string tx_fir_name;
    std::shared_ptr<uhd::digital_filter_fir<int16_t>> tx_fir;
    for (const auto& name : usrp->get_tx_filter_names(CHANNEL)) {
        if (name.rfind("/FIR_1") != std::string::npos) {
            tx_fir_name = name;
            tx_fir = std::dynamic_pointer_cast<uhd::digital_filter_fir<int16_t>>(
                usrp->get_tx_filter(name, CHANNEL));
            if (tx_fir)
                break;
        }
    }

    // Print the FIR taps if available
    if (rx_fir) {
        const auto rx_taps = rx_fir->get_taps();
        std::cout << "RX FIR taps (" << rx_taps.size() << "):";
        for (const auto tap : rx_taps)
            std::cout << ' ' << tap;
        std::cout << "\n";
    } else {
        std::cout << "RX FIR_1 filter: not available\n";
    }

    if (tx_fir) {
        const auto tx_taps = tx_fir->get_taps();
        std::cout << "TX FIR taps (" << tx_taps.size() << "):";
        for (const auto tap : tx_taps)
            std::cout << ' ' << tap;
        std::cout << "\n";
    } else {
        std::cout << "TX FIR_1 filter: not available\n";
    }

    // Print filter information (if is_bypassed() returns 0, it means that it is activated)

    std::cout << "RX FIR bypassed: " << rx_fir->is_bypassed() << ", TX FIR bypassed: " << tx_fir->is_bypassed() << '\n';
    std::cout << "RX FIR decimation: " << rx_fir->get_decimation() << ", TX FIR interpolation: " << tx_fir->get_interpolation() << '\n';
    std::cout << "RX FIR input rate: " << rx_fir->get_input_rate() << std::endl;
    std::cout << "TX FIR input rate: " << tx_fir->get_input_rate() << std::endl;
    std::cout << "RX FIR output rate: " << rx_fir->get_output_rate() << std::endl;
    std::cout << "TX FIR output rate: " << tx_fir->get_output_rate() << std::endl;
    std::cout << "\n";

    // Saving the original filter taps in a variable
    const std::vector<int16_t> original_rx_taps = rx_fir->get_taps();
    const std::vector<int16_t> original_tx_taps = tx_fir->get_taps();

    // Generate RRC coefficients for the hardware FIR clocks
    const auto rx_rrc_taps = quantized_rrc_taps(
        static_cast<double>(rx_fir->get_input_rate()), 127);
    const auto tx_rrc_taps = quantized_rrc_taps(
        static_cast<double>(tx_fir->get_input_rate()), 127);
    
    // Pad the RRC filter to 128 taps for the AD9361

    auto pad_to_128 = [](const std::vector<int16_t>& taps) {
        std::vector<int16_t> padded_taps(128, 0);
        const std::size_t offset = (padded_taps.size() - taps.size()) / 2;
        for (std::size_t i = 0; i < taps.size(); ++i)
            padded_taps[offset + i] = taps[i];

        return padded_taps;
    };

    std::vector<int16_t> test_taps_rx = pad_to_128(rx_rrc_taps);
    std::vector<int16_t> test_taps_tx = pad_to_128(tx_rrc_taps);

    // Program rrc filter on the RF module
    rx_fir->set_taps(test_taps_rx);
    usrp->set_rx_filter(rx_fir_name, rx_fir, CHANNEL);

    tx_fir->set_taps(test_taps_tx);
    usrp->set_tx_filter(tx_fir_name, tx_fir, CHANNEL);

    // Confirm
    auto rx_check = std::dynamic_pointer_cast <uhd::digital_filter_fir<int16_t>>(usrp->get_rx_filter(rx_fir_name, CHANNEL));

    if (!rx_check) {
        throw std::runtime_error("RX FIR confirmation failed");
    }

    if (rx_check->get_taps() == test_taps_rx) {
        std::cout << "RX FIR filter was programmed sucessfully!";
        if (rx_fir) {
            const auto rx_taps = rx_fir->get_taps();
            std::cout << "RX FIR taps (" << rx_taps.size() << "):";
            for (const auto tap : rx_taps)
                std::cout << ' ' << tap;
            std::cout << '\n';
        } else {
            std::cout << "RX FIR_1 filter: not available\n";
        }
    } else {
        std::cout << "RX FIR filter was not programmed successfully...\n";
    }

    auto tx_check = std::dynamic_pointer_cast <uhd::digital_filter_fir<int16_t>>(usrp->get_tx_filter(tx_fir_name, CHANNEL));

    if (!tx_check) {
        throw std::runtime_error("TX FIR confirmation failed");
    }

    if (tx_check->get_taps() == test_taps_tx) {
        std::cout << "TX FIR filter was programmed sucessfully!";
        if (tx_fir) {
            const auto tx_taps = tx_fir->get_taps();
            std::cout << "TX FIR taps (" << tx_taps.size() << "):";
            for (const auto tap : tx_taps)
                std::cout << ' ' << tap;
            std::cout << '\n';
        } else {
            std::cout << "TX FIR_1 filter: not available\n";
        }
    } else {
        std::cout << "TX FIR filter was not programmed successfully...\n";
    }

    ////

    uhd::stream_args_t tx_args("fc32", "sc16");
    tx_args.channels = {CHANNEL};
    const auto tx_stream = usrp->get_tx_stream(tx_args);

    uhd::stream_args_t rx_args("fc32", "sc16");
    rx_args.channels = {CHANNEL};
    const auto rx_stream = usrp->get_rx_stream(rx_args);

    std::vector<std::pair<double, Stats>> results;
    const bool response_sweep = sweep_mode != SweepMode::None;
    const bool fir_sweep = sweep_mode == SweepMode::FourTapFir;
    const std::size_t test_count = !response_sweep ? 1
                                  : fir_sweep     ? FIR_SWEEP_HZ.size()
                                                  : RRC_SWEEP_HZ.size();
    const auto sweep_frequency_hz = [&](std::size_t index) {
        return fir_sweep ? FIR_SWEEP_HZ[index] : RRC_SWEEP_HZ[index];
    };
    const auto rrc_taps = response_sweep
                              ? quantized_rrc_taps(SAMPLE_FREQ, RRC_TAP_COUNT)
                              : std::vector<int16_t>{};
    double response_reference_frequency_hz =
        response_sweep ? sweep_frequency_hz(0) : TONE_HZ;
    const int cascade_count = sweep_mode == SweepMode::RrcTxRx ? 2 : 1;
    const std::string response_model =
        sweep_mode == SweepMode::RrcRx     ? "rrc_rx"
        : sweep_mode == SweepMode::RrcTxRx ? "rrc_tx_rx"
                                           : "four_tap_fir";
    const std::string model_label =
        sweep_mode == SweepMode::RrcRx     ? "49-tap RRC RX-only"
        : sweep_mode == SweepMode::RrcTxRx ? "49-tap RRC TX+RX"
                                           : "4-tap average FIR";
    const auto expected_response_db = [&](double frequency_hz) {
        if (sweep_mode == SweepMode::FourTapFir) {
            const double normalized_frequency = frequency_hz / SAMPLE_FREQ;
            const double reference_normalized_frequency =
                response_reference_frequency_hz / SAMPLE_FREQ;
            const double magnitude =
                std::abs(std::cos(M_PI * normalized_frequency) *
                         std::cos(2.0 * M_PI * normalized_frequency));
            const double reference_magnitude =
                std::abs(std::cos(M_PI * reference_normalized_frequency) *
                         std::cos(2.0 * M_PI * reference_normalized_frequency));
            return 20.0 * std::log10(magnitude / reference_magnitude);
        }
        const double magnitude = fir_magnitude(rrc_taps, frequency_hz);
        const double reference_magnitude =
            fir_magnitude(rrc_taps, response_reference_frequency_hz);
        return cascade_count * 20.0 * std::log10(magnitude / reference_magnitude);
    };

    std::ofstream response_csv;
    if (response_sweep) {
        response_csv.open(response_csv_path);
        if (response_csv) {
            response_csv << "frequency_hz,sample_rate_hz,measured_db,expected_db,error_db,snr_db,"
                            "response_model,status\n";
        } else {
            std::cerr << "[WARNING] Could not write " << response_csv_path << '\n';
        }
    }
    bool has_reference_power = false;
    double reference_power_dbfs = 0.0;

    for (std::size_t test_index = 0; test_index < test_count; ++test_index) {
        const double tone_hz = response_sweep ? sweep_frequency_hz(test_index) : TONE_HZ;
        Cvec tone(TONE_SAMPLES);
        for (std::size_t n = 0; n < tone.size(); ++n) {
            const double phase = 2.0 * M_PI * tone_hz * static_cast<double>(n) / SAMPLE_FREQ;
            tone[n] = TONE_AMP * std::complex<float>(std::cos(phase), std::sin(phase));
        }

        Cvec capture;
        capture.reserve(static_cast<std::size_t>(CAPTURE_SECONDS * SAMPLE_FREQ * 1.2));

        uhd::stream_cmd_t start_cmd(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
        start_cmd.stream_now = false;
        start_cmd.time_spec = usrp->get_time_now() + uhd::time_spec_t(0.1);
        rx_stream->issue_stream_cmd(start_cmd);

        const auto capture_start = std::chrono::steady_clock::now();
        std::string rx_error;
        std::thread rx_thread([&]() {
            const auto deadline = capture_start + std::chrono::duration<double>(CAPTURE_SECONDS);
            std::vector<std::complex<float>> chunk(4096);
            try {
                while (std::chrono::steady_clock::now() < deadline) {
                    uhd::rx_metadata_t metadata;
                    std::vector<void*> buffers = {chunk.data()};
                    const auto received = rx_stream->recv(buffers, chunk.size(), metadata, 0.2);
                    if (metadata.error_code == uhd::rx_metadata_t::ERROR_CODE_TIMEOUT)
                        continue;
                    if (metadata.error_code == uhd::rx_metadata_t::ERROR_CODE_OVERFLOW) {
                        std::cerr << "[WARNING] RX overflow: samples were lost\n";
                        continue;
                    }
                    if (metadata.error_code != uhd::rx_metadata_t::ERROR_CODE_NONE) {
                        rx_error = metadata.strerror();
                        break;
                    }
                    capture.insert(capture.end(), chunk.begin(), chunk.begin() + received);
                }
            } catch (const std::exception& error) {
                rx_error = error.what();
            }
        });

        std::this_thread::sleep_for(std::chrono::milliseconds(300));

        std::size_t sent = 0;
        bool tx_failed = false;
        try {
            while (sent < tone.size()) {
                uhd::tx_metadata_t metadata;
                metadata.start_of_burst = (sent == 0);
                metadata.end_of_burst = false;
                metadata.has_time_spec = (sent == 0 && !untimed);
                if (sent == 0 && !untimed)
                    metadata.time_spec = usrp->get_time_now() + uhd::time_spec_t(0.05);

                const std::size_t requested =
                    std::min(tx_stream->get_max_num_samps(), tone.size() - sent);
                std::vector<const void*> buffers = {tone.data() + sent};
                const auto count = tx_stream->send(buffers, requested, metadata, 1.0);
                if (count == 0) {
                    std::cerr << "[ERROR] TX returned zero samples\n";
                    tx_failed = true;
                    break;
                }
                sent += count;
            }
        } catch (const std::exception& error) {
            std::cerr << "[ERROR] TX data transfer failed at " << tone_hz / 1e3
                      << " kHz after " << sent << " samples: " << error.what() << '\n';
            tx_failed = true;
        }

        if (!tx_failed && sent == tone.size()) {
            uhd::tx_metadata_t end_metadata;
            end_metadata.end_of_burst = true;
            end_metadata.start_of_burst = false;
            end_metadata.has_time_spec = false;
            std::vector<const void*> end_buffers = {nullptr};
            try {
                tx_stream->send(end_buffers, 0, end_metadata, 1.0);
            } catch (const std::exception& error) {
                std::cerr << "[ERROR] TX end-of-burst failed at " << tone_hz / 1e3
                          << " kHz: " << error.what() << '\n';
                tx_failed = true;
            }
        }

        rx_thread.join();
        uhd::stream_cmd_t stop_cmd(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
        rx_stream->issue_stream_cmd(stop_cmd);

        if (!rx_error.empty()) {
            std::cerr << "[ERROR] RX data transfer failed at " << tone_hz / 1e3
                      << " kHz: " << rx_error << '\n';
            if (response_sweep && response_csv) {
                response_csv << tone_hz << ',' << SAMPLE_FREQ << ",,,,," << response_model
                             << ",rx_error\n";
                response_csv.flush();
            }
            return 1;
        }

        if (tx_failed)
            return 1;

        const auto powers = window_powers(capture);
        const double noise = noise_floor(capture);
        const double max_window_power = powers.empty()
                                            ? 1e-20
                                            : *std::max_element(powers.begin(), powers.end());
        const double capture_power = mean_power(capture);
        const double capture_peak = peak_amplitude(capture);
        std::cout << std::fixed << std::setprecision(1)
                  << "Capture at " << tone_hz / 1e3 << " kHz: " << capture.size()
                  << " samples, average power "
                  << 10.0 * std::log10(std::max(capture_power, 1e-20))
                  << " dBFS, peak window "
                  << 10.0 * std::log10(std::max(max_window_power, 1e-20))
                  << " dBFS, noise floor " << 10.0 * std::log10(noise)
                  << " dBFS, peak amplitude " << std::setprecision(3) << capture_peak << '\n';

        if (dump_path) {
            std::string path = *dump_path;
            if (response_sweep) {
                const auto extension = path.rfind('.');
                path.insert(extension == std::string::npos ? path.size() : extension,
                            "_" + std::to_string(static_cast<int>(tone_hz / 1e3)) + "kHz");
            }
            if (save_samples(path, capture))
                std::cout << "Saved I/Q samples to " << path << '\n';
            else
                std::cerr << "[ERROR] Could not write sample file: " << path << '\n';
        }

        const Range active = find_active(capture);
        if (sent != tone.size() || !active.ok || capture.size() < active.end) {
            if (response_sweep && response_csv) {
                response_csv << tone_hz << ',' << SAMPLE_FREQ << ",,,,," << response_model
                             << ",failed_capture\n";
                response_csv.flush();
            }
            std::cerr << "No usable tone captured at " << tone_hz / 1e3
                      << " kHz. Check the TX/RX antenna path, gains, and sample stream.\n";
            if (response_sweep)
                continue;
            return 1;
        }

        const Stats stats = measure(capture, active, noise);
        std::cout << std::fixed << std::setprecision(1)
                  << "SISO path TX0 -> RX0: received power " << stats.power_dbfs
                  << " dBFS, SNR " << stats.snr_db << " dB, tone " << stats.tone_hz
                  << " Hz (CFO " << stats.tone_hz - tone_hz << " Hz), peak "
                  << std::setprecision(2) << stats.peak << '\n';
        if (stats.peak > 0.8)
            std::cout << "[WARNING] RX0 close to saturation; lower TX/RX gain\n";
        results.emplace_back(tone_hz, stats);

        if (response_sweep) {
            if (!has_reference_power) {
                reference_power_dbfs = stats.power_dbfs;
                response_reference_frequency_hz = tone_hz;
                has_reference_power = true;
            }
            if (response_csv) {
                const double expected_db = expected_response_db(tone_hz);
                const double measured_db = stats.power_dbfs - reference_power_dbfs;
                const double error_db = measured_db - expected_db;
                const bool reliable = stats.snr_db >= MIN_RESPONSE_SNR_DB;
                response_csv << tone_hz << ',' << SAMPLE_FREQ << ',' << measured_db
                             << ',' << expected_db << ',' << error_db << ',' << stats.snr_db << ','
                             << response_model << ','
                             << (reliable ? "reliable" : "below_snr_threshold") << '\n';
                response_csv.flush();
            }
        }

        if (reference_dbfs && !response_sweep) {
            const double delta_db = stats.power_dbfs - *reference_dbfs;
            std::cout << std::fixed << std::setprecision(2)
                      << "Change from baseline: " << delta_db
                      << " dB (a 2x lower voltage gain corresponds to about -6.02 dB)\n";
        }
    }

    if (!response_sweep)
        return 0;

    if (response_csv && !fir_sweep) {
        std::vector<double> expected_frequencies;
        const double plot_end_hz =
            std::min(SAMPLE_FREQ / 2.0, RRC_SWEEP_HZ.back() + RRC_EXPECTED_EXTRA_HZ);
        for (double frequency_hz = RRC_SWEEP_HZ.front(); frequency_hz <= plot_end_hz;
             frequency_hz += RRC_EXPECTED_STEP_HZ)
            expected_frequencies.push_back(frequency_hz);
        expected_frequencies.insert(expected_frequencies.end(), RRC_SWEEP_HZ.begin(),
                                    RRC_SWEEP_HZ.end());
        std::sort(expected_frequencies.begin(), expected_frequencies.end());
        expected_frequencies.erase(
            std::unique(expected_frequencies.begin(), expected_frequencies.end()),
            expected_frequencies.end());
        for (const double frequency_hz : expected_frequencies)
            response_csv << frequency_hz << ',' << SAMPLE_FREQ << ",,"
                         << expected_response_db(frequency_hz) << ",,," << response_model
                         << ",expected_only\n";
        response_csv.flush();
    }

    if (!has_reference_power) {
        std::cout << "[INCONCLUSIVE] No usable tone captured\n";
        return 2;
    }

    bool pass = true;
    bool checked_response = false;
    std::cout << "\n" << model_label << " response (relative to "
              << sweep_frequency_hz(0) / 1e3 << " kHz, tolerance +/- "
              << FIR_RESPONSE_TOLERANCE_DB << " dB where SNR >= " << MIN_RESPONSE_SNR_DB
              << " dB)\n"
              << "Frequency (kHz)  Measured (dB)  Expected (dB)  Error (dB)\n";
    for (const auto& [frequency_hz, result] : results) {
        const double expected_db = expected_response_db(frequency_hz);
        const double measured_db = result.power_dbfs - reference_power_dbfs;
        const double error_db = measured_db - expected_db;
        const bool reliable = sweep_mode == SweepMode::FourTapFir ||
                              result.snr_db >= MIN_RESPONSE_SNR_DB;
        if (reliable) {
            checked_response = true;
            pass = pass && std::abs(error_db) <= FIR_RESPONSE_TOLERANCE_DB;
        }
        std::cout << std::fixed << std::setprecision(1) << std::setw(15)
                  << frequency_hz / 1e3 << std::setw(15) << measured_db << std::setw(15)
                  << expected_db << std::setw(13) << error_db;
        if (!reliable)
            std::cout << "  (below SNR threshold)";
        std::cout << '\n';
    }
    if (response_csv)
        std::cout << "Wrote " << response_csv_path << "; plot with python3 tests/stats.py "
                  << (sweep_mode == SweepMode::FourTapFir ? "--fir-response " : "--rrc-response ")
                  << response_csv_path << '\n';
    if (!checked_response) {
        std::cout << "[INCONCLUSIVE] No sweep points exceeded the SNR threshold\n";
        return 2;
    }
    std::cout << (pass ? "[PASS]" : "[FAIL]") << ' ' << model_label << " response\n";
    return pass ? 0 : 1;
}