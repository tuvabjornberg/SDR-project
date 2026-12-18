#include "common/config.h"
#include "phy/filter.h"

#include <uhd/stream.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/types/stream_cmd.hpp>
#include <uhd/usrp/multi_usrp.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace {

using Cvec = std::vector<std::complex<float>>;
using Cd = std::complex<double>;

constexpr std::size_t CHANNEL_COUNT = 2;
constexpr double TONE_HZ = 100e3;
constexpr std::size_t TONE_SAMPLES = 400000;
constexpr float TONE_AMP = 0.5f;
constexpr double CAPTURE_SECONDS = 1.0;
constexpr std::size_t WIN = 2048;
constexpr double MIN_RESPONSE_SNR_DB = 20.0;
constexpr double RESPONSE_TOLERANCE_DB = 6.0;
constexpr int RRC_TAP_COUNT = 49;
constexpr double EXPECTED_STEP_HZ = 5e3;
constexpr double EXPECTED_EXTRA_HZ = 100e3;
constexpr std::array<double, 16> RRC_SWEEP_HZ = {
    25e3, 37.5e3, 50e3, 62.5e3, 75e3, 87.5e3, 100e3, 112.5e3,
    125e3, 137.5e3, 150e3, 162.5e3, 168.75e3, 175e3, 187.5e3, 200e3};

using Channels = std::array<Cvec, CHANNEL_COUNT>;

enum class SweepMode { RrcRx, RrcTxRx };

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

std::vector<double> quantized_rrc_taps() {
    RRCFilter filter;
    const auto float_taps = filter.root_raised_cosine(
        GAIN, SAMPLE_FREQ, SYMBOL_RATE, ROLL_OFF_FACTOR, RRC_TAP_COUNT);
    std::vector<double> taps;
    taps.reserve(float_taps.size());
    for (const float tap : float_taps) {
        const auto q1_15 = std::clamp(
            std::lround(tap * 32768.0f),
            static_cast<long>(std::numeric_limits<std::int16_t>::min()),
            static_cast<long>(std::numeric_limits<std::int16_t>::max()));
        taps.push_back(static_cast<double>(q1_15) / 32768.0);
    }
    return taps;
}

double fir_magnitude(const std::vector<double>& taps, double frequency_hz) {
    Cd response{};
    for (std::size_t index = 0; index < taps.size(); ++index) {
        const double phase = -2.0 * M_PI * frequency_hz * static_cast<double>(index) / SAMPLE_FREQ;
        response += taps[index] * std::polar(1.0, phase);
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

Channels capture_tone(const uhd::usrp::multi_usrp::sptr& usrp,
                      const uhd::tx_streamer::sptr& tx_stream,
                      const uhd::rx_streamer::sptr& rx_stream,
                      std::size_t active_tx, double tone_hz) {
    Channels capture;
    for (auto& channel : capture)
        channel.reserve(static_cast<std::size_t>(CAPTURE_SECONDS * SAMPLE_FREQ * 1.2));

    Cvec tone(TONE_SAMPLES);
    Cvec silence(TONE_SAMPLES);
    for (std::size_t n = 0; n < tone.size(); ++n) {
        const double phase = 2.0 * M_PI * tone_hz * static_cast<double>(n) / SAMPLE_FREQ;
        tone[n] = TONE_AMP * std::complex<float>(std::cos(phase), std::sin(phase));
    }

    uhd::stream_cmd_t start_cmd(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
    start_cmd.stream_now = false;
    start_cmd.time_spec = usrp->get_time_now() + uhd::time_spec_t(0.1);
    rx_stream->issue_stream_cmd(start_cmd);

    const auto capture_start = std::chrono::steady_clock::now();
    std::thread rx_thread([&]() {
        const auto deadline = capture_start + std::chrono::duration<double>(CAPTURE_SECONDS);
        std::array<Cvec, CHANNEL_COUNT> chunks;
        for (auto& chunk : chunks)
            chunk.resize(4096);
        std::vector<void*> buffers = {chunks[0].data(), chunks[1].data()};
        while (std::chrono::steady_clock::now() < deadline) {
            uhd::rx_metadata_t metadata;
            const auto received = rx_stream->recv(buffers, chunks[0].size(), metadata, 0.2);
            if (metadata.error_code == uhd::rx_metadata_t::ERROR_CODE_TIMEOUT)
                continue;
            if (metadata.error_code == uhd::rx_metadata_t::ERROR_CODE_OVERFLOW) {
                std::cerr << "[WARNING] RX overflow: samples were lost\n";
                continue;
            }
            if (metadata.error_code != uhd::rx_metadata_t::ERROR_CODE_NONE) {
                std::cerr << "[ERROR] RX: " << metadata.strerror() << '\n';
                break;
            }
            for (std::size_t channel = 0; channel < CHANNEL_COUNT; ++channel)
                capture[channel].insert(capture[channel].end(), chunks[channel].begin(),
                                        chunks[channel].begin() + received);
        }
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(300));

    std::size_t sent = 0;
    while (sent < tone.size()) {
        uhd::tx_metadata_t metadata;
        metadata.start_of_burst = (sent == 0);
        metadata.end_of_burst = false;
        metadata.has_time_spec = (sent == 0);
        if (sent == 0)
            metadata.time_spec = usrp->get_time_now() + uhd::time_spec_t(0.05);

        std::vector<const void*> buffers = {
            (active_tx == 0 ? tone.data() : silence.data()) + sent,
            (active_tx == 1 ? tone.data() : silence.data()) + sent};
        const auto count = tx_stream->send(buffers, tone.size() - sent, metadata, 1.0);
        if (count == 0) {
            std::cerr << "[ERROR] TX returned zero samples\n";
            break;
        }
        sent += count;
    }

    uhd::tx_metadata_t end_metadata;
    end_metadata.end_of_burst = true;
    end_metadata.start_of_burst = false;
    end_metadata.has_time_spec = false;
    std::vector<const void*> end_buffers = {tone.data() + tone.size(), silence.data() + silence.size()};
    tx_stream->send(end_buffers, 0, end_metadata, 1.0);

    rx_thread.join();
    uhd::stream_cmd_t stop_cmd(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
    rx_stream->issue_stream_cmd(stop_cmd);
    return capture;
}

} // namespace

int main(int argc, char** argv) {
    std::string fpga_path;
    std::string response_csv_path = "mimo_rrc_response.csv";
    std::optional<double> master_clock_rate;
    SweepMode sweep_mode = SweepMode::RrcTxRx;
    for (int i = 1; i < argc; ++i) {
        const std::string option(argv[i]);
        if (option == "--fpga" && i + 1 < argc) {
            fpga_path = argv[++i];
        } else if (option == "--response-csv" && i + 1 < argc) {
            response_csv_path = argv[++i];
        } else if (option == "--master-clock-rate" && i + 1 < argc) {
            try {
                master_clock_rate = std::stod(argv[++i]);
            } catch (const std::exception&) {
                std::cerr << "Invalid master clock rate\n";
                return 2;
            }
        } else if (option == "--rrc-sweep-rx") {
            sweep_mode = SweepMode::RrcRx;
        } else if (option == "--rrc-sweep-tx-rx") {
            sweep_mode = SweepMode::RrcTxRx;
        } else {
            std::cerr << "Usage: mimo_tone_response_test [--fpga <image.bin>] "
                         "[--response-csv <path.csv>] [--master-clock-rate <Hz>] "
                         "[--rrc-sweep-rx | --rrc-sweep-tx-rx]\n";
            return 2;
        }
    }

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

    for (std::size_t channel = 0; channel < CHANNEL_COUNT; ++channel) {
        usrp->set_tx_rate(TX_RATE, channel);
        usrp->set_tx_freq(TX_FREQ, channel);
        usrp->set_tx_gain(TX_GAIN, channel);
        usrp->set_tx_bandwidth(TX_BANDWIDTH, channel);
        usrp->set_tx_antenna(TX_ANT, channel);

        usrp->set_rx_rate(RX_RATE, channel);
        usrp->set_rx_freq(RX_FREQ, channel);
        usrp->set_rx_gain(RX_GAIN, channel);
        usrp->set_rx_bandwidth(RX_BANDWIDTH, channel);
        usrp->set_rx_antenna(RX_ANT, channel);
    }
    std::cout << "Actual TX/RX rates: " << usrp->get_tx_rate(0) << " / "
              << usrp->get_rx_rate(0) << " samples/s\n";

    uhd::stream_args_t tx_args("fc32", "sc16");
    tx_args.channels = {0, 1};
    const auto tx_stream = usrp->get_tx_stream(tx_args);
    uhd::stream_args_t rx_args("fc32", "sc16");
    rx_args.channels = {0, 1};
    const auto rx_stream = usrp->get_rx_stream(rx_args);

    const auto taps = quantized_rrc_taps();
    const double reference_magnitude = fir_magnitude(taps, RRC_SWEEP_HZ.front());
    const int cascade_count = sweep_mode == SweepMode::RrcTxRx ? 2 : 1;
    const std::string model = sweep_mode == SweepMode::RrcTxRx ? "rrc_tx_rx" : "rrc_rx";
    const auto expected_response_db = [&](double frequency_hz) {
        const double magnitude = fir_magnitude(taps, frequency_hz);
        return cascade_count * 20.0 * std::log10(magnitude / reference_magnitude);
    };

    std::ofstream response_csv(response_csv_path);
    if (!response_csv) {
        std::cerr << "Could not write " << response_csv_path << '\n';
        return 2;
    }
    response_csv << "frequency_hz,sample_rate_hz,tx_channel,rx_channel,measured_db,expected_db,error_db,"
                    "snr_db,response_model,status\n";

    std::array<std::array<std::optional<double>, CHANNEL_COUNT>, CHANNEL_COUNT> reference_power;
    bool pass = true;
    bool checked_response = false;
    for (const double tone_hz : RRC_SWEEP_HZ) {
        const double expected_db = expected_response_db(tone_hz);
        for (std::size_t tx_channel = 0; tx_channel < CHANNEL_COUNT; ++tx_channel) {
            std::cout << "\nTX" << tx_channel << " tone at " << tone_hz / 1e3 << " kHz\n";
            const Channels capture = capture_tone(usrp, tx_stream, rx_stream, tx_channel, tone_hz);
            for (std::size_t rx_channel = 0; rx_channel < CHANNEL_COUNT; ++rx_channel) {
                const std::string response_model = model + "_tx" + std::to_string(tx_channel) +
                                                   "_rx" + std::to_string(rx_channel);
                const double noise = noise_floor(capture[rx_channel]);
                const Range active = find_active(capture[rx_channel]);
                if (!active.ok || capture[rx_channel].size() < active.end) {
                    std::cout << "RX" << rx_channel << ": no usable tone captured\n";
                    response_csv << tone_hz << ',' << SAMPLE_FREQ << ',' << tx_channel << ','
                                 << rx_channel << ",," << expected_db << ",,," << response_model
                                 << ",failed_capture\n";
                    continue;
                }

                const Stats stats = measure(capture[rx_channel], active, noise);
                if (!reference_power[tx_channel][rx_channel])
                    reference_power[tx_channel][rx_channel] = stats.power_dbfs;
                const double measured_db =
                    stats.power_dbfs - *reference_power[tx_channel][rx_channel];
                const double error_db = measured_db - expected_db;
                const bool reliable = stats.snr_db >= MIN_RESPONSE_SNR_DB;
                if (reliable) {
                    checked_response = true;
                    pass = pass && std::abs(error_db) <= RESPONSE_TOLERANCE_DB;
                }
                const std::string status = reliable ? "reliable" : "below_snr_threshold";
                response_csv << tone_hz << ',' << SAMPLE_FREQ << ',' << tx_channel << ','
                             << rx_channel << ',' << measured_db << ',' << expected_db << ','
                             << error_db << ',' << stats.snr_db << ',' << response_model << ','
                             << status << '\n';
                std::cout << std::fixed << std::setprecision(1) << "RX" << rx_channel
                          << ": " << stats.power_dbfs << " dBFS, relative " << measured_db
                          << " dB, expected " << expected_db << " dB, SNR " << stats.snr_db
                          << " dB, tone " << stats.tone_hz << " Hz\n";
            }
            response_csv.flush();
        }
    }

    std::vector<double> expected_frequencies;
    const double plot_end_hz =
        std::min(SAMPLE_FREQ / 2.0, RRC_SWEEP_HZ.back() + EXPECTED_EXTRA_HZ);
    for (double frequency_hz = RRC_SWEEP_HZ.front(); frequency_hz <= plot_end_hz;
         frequency_hz += EXPECTED_STEP_HZ)
        expected_frequencies.push_back(frequency_hz);
    expected_frequencies.insert(expected_frequencies.end(), RRC_SWEEP_HZ.begin(),
                                RRC_SWEEP_HZ.end());
    std::sort(expected_frequencies.begin(), expected_frequencies.end());
    expected_frequencies.erase(std::unique(expected_frequencies.begin(), expected_frequencies.end()),
                               expected_frequencies.end());
    for (const double frequency_hz : expected_frequencies) {
        const double expected_db = expected_response_db(frequency_hz);
        for (std::size_t tx_channel = 0; tx_channel < CHANNEL_COUNT; ++tx_channel) {
            for (std::size_t rx_channel = 0; rx_channel < CHANNEL_COUNT; ++rx_channel) {
                const std::string response_model = model + "_tx" + std::to_string(tx_channel) +
                                                   "_rx" + std::to_string(rx_channel);
                response_csv << frequency_hz << ',' << SAMPLE_FREQ << ',' << tx_channel << ','
                             << rx_channel << ",," << expected_db << ",,," << response_model
                             << ",expected_only\n";
            }
        }
    }

    std::cout << "\nWrote " << response_csv_path << '\n';
    if (!checked_response) {
        std::cout << "[INCONCLUSIVE] No channel exceeded the SNR threshold\n";
        return 2;
    }
    std::cout << (pass ? "[PASS]" : "[FAIL]") << ' ' << model << " MIMO response\n";
    return pass ? 0 : 1;
}
