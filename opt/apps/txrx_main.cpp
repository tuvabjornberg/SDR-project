// #include "common/config.h"
// #include "mac/packet.h"
#include "mac/preamble.h"
// #include "pipeline/rx_pipeline.h"
#include "helpers.h"
#include "phy/calibrate.h"
#include "pipeline/tx_pipeline.h"
#include "radio/receiver.h"
#include "radio/transmitter.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <random>
#include <string>
#include <sys/resource.h>
#include <thread>
#include <utility>
#include <vector>

static void add_awgn(std::vector<std::complex<float>>& samples, double snr_db,
                     std::size_t skip, uint32_t seed) {
    if (samples.empty())
        return;

    double power = 0.0;
    for (const auto& s : samples)
        power += std::norm(s);
    power /= samples.size();

    const double noise_power = power / std::pow(10.0, snr_db / 10.0);
    std::normal_distribution<float> n(0.f, static_cast<float>(std::sqrt(noise_power / 2.0)));
    std::mt19937 packet_noise_rng(seed);

    for (std::size_t k = skip; k < samples.size(); ++k)
        samples[k] += std::complex<float>{n(packet_noise_rng), n(packet_noise_rng)};
}

static void add_delayed_echo(std::vector<std::complex<float>>& samples, std::size_t delay,
                             double gain) {
    if (samples.empty() || delay == 0 || gain == 0.0)
        return;

    std::vector<std::complex<float>> echoed(samples.size() + delay);
    const auto echo_gain = static_cast<float>(gain);
    for (std::size_t i = 0; i < samples.size(); ++i) {
        echoed[i] += samples[i];
        echoed[i + delay] += echo_gain * samples[i];
    }
    samples = std::move(echoed);
}

static bool write_rrc_response_csv(const std::string& path, int tap_count) {
    constexpr double PI = 3.14159265358979323846;
    constexpr std::size_t RESPONSE_POINTS = 4097;
    constexpr double MIN_MAGNITUDE = 1e-12;

    RRCFilter filter;
    const auto taps = filter.root_raised_cosine(
        GAIN, SAMPLE_FREQ, SYMBOL_RATE, ROLL_OFF_FACTOR, tap_count);

    std::ofstream output(path);
    if (!output) {
        std::cerr << "Could not write RRC response CSV: " << path << '\n';
        return false;
    }

    output << "frequency_hz,rrc_magnitude,rrc_db,tx_rx_magnitude,tx_rx_db,"
              "ideal_rrc_magnitude,ideal_rrc_db,ideal_tx_rx_magnitude,ideal_tx_rx_db\n";
    output << std::setprecision(12);

    const double passband_edge = (1.0 - ROLL_OFF_FACTOR) * SYMBOL_RATE / 2.0;
    const double stopband_edge = (1.0 + ROLL_OFF_FACTOR) * SYMBOL_RATE / 2.0;
    for (std::size_t point = 0; point < RESPONSE_POINTS; ++point) {
        const double frequency = (SAMPLE_FREQ / 2.0) * point / (RESPONSE_POINTS - 1);
        std::complex<double> response{};
        for (std::size_t tap = 0; tap < taps.size(); ++tap) {
            const double phase = -2.0 * PI * frequency * tap / SAMPLE_FREQ;
            response += static_cast<double>(taps[tap]) * std::polar(1.0, phase);
        }

        const double rrc_magnitude = std::abs(response);
        const double cascade_magnitude = rrc_magnitude * rrc_magnitude;
        const double ideal_raised_cosine =
            frequency <= passband_edge
                ? 1.0
                : (frequency < stopband_edge
                       ? 0.5 * (1.0 + std::cos(PI * (frequency - passband_edge) /
                                               (ROLL_OFF_FACTOR * SYMBOL_RATE)))
                       : 0.0);
        const double ideal_rrc_magnitude = std::sqrt(ideal_raised_cosine);

        output << frequency << ',' << rrc_magnitude << ','
               << 20.0 * std::log10(std::max(rrc_magnitude, MIN_MAGNITUDE)) << ','
               << cascade_magnitude << ','
               << 20.0 * std::log10(std::max(cascade_magnitude, MIN_MAGNITUDE)) << ','
               << ideal_rrc_magnitude << ','
               << 20.0 * std::log10(std::max(ideal_rrc_magnitude, MIN_MAGNITUDE)) << ','
               << ideal_raised_cosine << ','
               << 20.0 * std::log10(std::max(ideal_raised_cosine, MIN_MAGNITUDE)) << '\n';
    }

    return output.good();
}

SdrDevices initialize_sdrs(const TestConfig& options, std::size_t num_tx_channels,
                           std::size_t num_rx_channels) {
    SdrDevices devices;

    if (options.single_sdr) {
        std::string args = "serial=" + options.tx_serial;
        if (!options.fpga_path.empty())
            args += ",fpga=" + options.fpga_path;
        auto usrp = uhd::usrp::multi_usrp::make(args);

        usrp->set_clock_source("internal");
        usrp->set_tx_subdev_spec(TX_SUBDEV);
        usrp->set_rx_subdev_spec(RX_SUBDEV);

        devices.tx = std::make_unique<Transmitter>(usrp, num_tx_channels);
        devices.rx = std::make_unique<Receiver>(usrp, num_rx_channels);

    } else {
        devices.tx = std::make_unique<Transmitter>(options.tx_serial, num_tx_channels,
                                                    options.fpga_path);
        devices.rx = std::make_unique<Receiver>(options.rx_serial, num_rx_channels,
                                                 options.fpga_path);
    }

    return devices;
}

int run_loopback_test(const TestConfig& config, bool use_noise) {
    constexpr std::size_t PACKET_GAP = 10000;
    const std::size_t preamble_guard = PREAMBLE_SAMPLES + (config.taps - 1);

    TxPipeline tx_pipeline1, tx_pipeline2;

    std::vector<std::vector<std::vector<uint8_t>>> message(2);
    std::vector<std::vector<std::complex<float>>> tx_samples(config.tx_channels);

    const std::vector<std::optional<double>> SNR_DB = {
        std::nullopt, // 0: no noise
        std::nullopt, // 1: no noise
        -3.0,         // 2: light
        -6.0,         // 3: medium
        -18.0         // 4: heavy
    };
    const auto impair_packet = [&](std::vector<std::complex<float>>& samples,
                                   std::size_t packet_index, std::size_t stream_index) {
        add_delayed_echo(samples, config.loopback_isi_delay, config.loopback_isi_gain);
        const auto seed = config.loopback_seed ^
                          static_cast<uint32_t>(packet_index * 0x9e3779b9U) ^
                          static_cast<uint32_t>(stream_index * 0x85ebca6bU);
        if (config.loopback_awgn_snr_db) {
            add_awgn(samples, *config.loopback_awgn_snr_db, preamble_guard, seed);
        } else if (use_noise && SNR_DB[packet_index % SNR_DB.size()]) {
            add_awgn(samples, *SNR_DB[packet_index % SNR_DB.size()], preamble_guard, seed);
        }
    };

    for (std::size_t u = 0; u < (config.mu ? 2 : 1); ++u) {
        const auto& input = config.inputs[u];

        if (input.is_file) {
            TxPipeline& pipeline = (u == 0) ? tx_pipeline1 : tx_pipeline2;

            message[u] = pipeline.file_reader(input.filename, config.payload_size);
        } else {
            for (std::size_t i = 0; i < input.num_packets; ++i) {
                if (u == 0) {
                    message[u].push_back(config.random_payload
                                 ? make_random_test_payload(i, config.payload_size)
                                 : make_test_payload(i, config.payload_size));
    
                } else {
                    message[u].push_back(config.random_payload
                                 ? make_random_test_payload(i, config.payload_size)
                                 : make_test_payload_backwards(i, config.payload_size));
                }
            }
        }
    }

    const auto num_messages = std::max(message[0].size(), message[1].size());
    for (std::size_t i = 0; i < num_messages; ++i) {
        if (i < message[0].size()) {
            auto samples = tx_pipeline1.generate_samples(message[0][i], config.tx_filter_mode,
                                                         config.taps, config.cache_rrc_taps,
                                                         config.fec_enabled);

            if (samples.empty()) {
                std::cerr << "[ERROR] TX generated no samples\n";
                return 1;
            }

            if (i == 0) {
                tx_samples[0].insert(tx_samples[0].end(), config.LEAD_IN,
                                     std::complex<float>{0.f, 0.f});
            } else {
                tx_samples[0].insert(tx_samples[0].end(), PACKET_GAP,
                                     std::complex<float>{0.f, 0.f});
            }

            impair_packet(samples, i, 0);

            tx_samples[0].insert(tx_samples[0].end(), samples.begin(), samples.end());
        }

        if (config.tx_channels == 2) {
            if (config.mu) {
                if (i < message[1].size()) {
                    auto samples = tx_pipeline2.generate_samples(message[1][i], config.tx_filter_mode,
                                                                 config.taps, config.cache_rrc_taps,
                                                                 config.fec_enabled);

                    if (samples.empty()) {
                        std::cerr << "[ERROR] TX generated no samples\n";
                        return 1;
                    }

                    if (i == 0) {
                        tx_samples[1].insert(tx_samples[1].end(), config.LEAD_IN,
                                             std::complex<float>{0.f, 0.f});
                    } else {
                        tx_samples[1].insert(tx_samples[1].end(), PACKET_GAP,
                                             std::complex<float>{0.f, 0.f});
                    }

                    impair_packet(samples, i, 1);

                    tx_samples[1].insert(tx_samples[1].end(), samples.begin(), samples.end());
                }
            } else {
                tx_samples[1] = tx_samples[0];
            }
        }
    }

    for (auto& channel : tx_samples) {
        channel.insert(channel.end(), config.TAIL, std::complex<float>{0.f, 0.f});
    }

    std::vector<std::vector<std::complex<float>>> captured_samples(2);

    if (config.mu) {
        const size_t n = std::max(tx_samples[0].size(), tx_samples[1].size());
        tx_samples[0].resize(n, {});
        tx_samples[1].resize(n, {});
        captured_samples[0].assign(n, {});
        captured_samples[1].assign(n, {});
        H2x2 H = {{{cf{1.f, 0.f}, cf{0.3f, 0.f}}, {cf{0.2f, 0.f}, cf{1.f, 0.f}}}}; // TODO:

        for (size_t k = 0; k < n; ++k) {
            captured_samples[0][k] = H[0][0] * tx_samples[0][k] + H[0][1] * tx_samples[1][k];
            captured_samples[1][k] = H[1][0] * tx_samples[0][k] + H[1][1] * tx_samples[1][k];
        }

        evaluate(use_noise ? "MU: LOOPBACK WITH NOISE" : "MU: LOOPBACK", true, true, config,
                 message, captured_samples, H);
    } else {
        captured_samples[0] = tx_samples[0];
        if (captured_samples.size() > 1)
            captured_samples[1] = tx_samples[0];

        evaluate(use_noise ? "LOOPBACK WITH NOISE" : "LOOPBACK", true, true, config, message,
                 captured_samples, {});
    }

    return 0;
}

static bool run_calibration(Transmitter& tx, Receiver& rx, const TestConfig& config, H2x2& H_out) {
    constexpr std::size_t CAL_REPEATS = 20;
    constexpr std::size_t CAL_GUARD = 20000;

    TxPipeline pipe;
    auto probe = pipe.generate_samples(make_test_payload(0, config.payload_size));

    std::size_t slot_len = 0;
    auto slots =
        build_cal_slots(probe, config.LEAD_IN, config.TAIL, CAL_GUARD, CAL_REPEATS, slot_len);

    std::vector<std::vector<cf>> waveform(2);
    for (auto& ch : waveform)
        ch.reserve(slots.size() * slot_len);

    for (const auto& slot : slots) {
        for (std::size_t ch = 0; ch < 2; ++ch)
            waveform[ch].insert(waveform[ch].end(), slot.channels[ch].begin(),
                                slot.channels[ch].end());
    }

    const double cal_s = 8.0 + static_cast<double>(slots.size() * slot_len) / SAMPLE_FREQ;

    std::vector<std::vector<std::complex<float>>> cap(2);

    const std::size_t expected_samples = static_cast<std::size_t>(cal_s * SAMPLE_FREQ * 1.5);

    for (auto& ch : cap)
        ch.reserve(expected_samples);

    std::atomic<bool> receiving{true};

    rx.start();

    std::thread rx_thread([&]() {
        while (receiving.load()) {
            auto chunk = rx.receive(RX_CHUNK_SIZE);

            for (std::size_t ch = 0; ch < chunk.samples.size(); ++ch) {
                cap[ch].insert(cap[ch].end(), chunk.samples[ch].begin(), chunk.samples[ch].end());
            }
        }
    });

    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    const std::size_t sent = tx.send(waveform);

    if (sent != waveform[0].size()) {
        std::cerr << "[CAL] send mismatch: expected " << waveform[0].size() << ", sent " << sent
                  << '\n';
        rx.stop();
        receiving.store(false);
        rx_thread.join();
        return false;
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    rx.stop();
    receiving.store(false);
    rx_thread.join();

    RxPipeline rxp;
    auto filtered = rxp.preprocess(cap);

    Synchronizer sync(2);
    auto dets = sync.process(filtered);

    if (!estimate_H(dets, slot_len, 2 * CAL_REPEATS, H_out))
        return false;

    if (!check_calibration_zf(filtered, dets, slot_len, 2 * CAL_REPEATS, probe.size(), H_out))
        return false;

    return true;
}

int main(int argc, char** argv) {
    try {
        TestConfig config;
        if (!parse_arguments(argc, argv, config, Node::TXRX)) {
            return 1;
        }

        std::cout << "========================================" << std::endl;
        std::cout << "B210 PACKET TEST" << std::endl;
        std::cout << "========================================" << std::endl;

        std::cout << "Mode:           " << config.mode << std::endl;
        std::cout << "TX:             " << config.tx_serial << std::endl;
        std::cout << "TX channels:    "
                  << ((config.mode == "loopback" || config.mode == "loopback-noise")
                          ? "N/A"
                          : std::to_string(config.tx_channels))
                  << std::endl;
        std::cout << "RX:             " << config.rx_serial << std::endl;
        std::cout << "FPGA image:     "
              << (config.fpga_path.empty() ? "UHD default" : config.fpga_path) << std::endl;
        std::cout << "RX channels:    "
                  << ((config.mode == "loopback" || config.mode == "loopback-noise")
                          ? "N/A"
                          : std::to_string(config.rx_channels))
                  << std::endl;
        std::cout << "Packets:        ";
        if (config.inputs.empty() && config.replay_file.empty()) {
            if (config.mu) {
                std::cout << "User 0: " << config.inputs[0].num_packets
                          << " User 1: " << config.inputs[1].num_packets;
            } else {
                std::cout << config.inputs[0].num_packets;
            }
        }
        std::cout << '\n';
        std::cout << "Payload size:   " << config.payload_size << " bytes" << std::endl;
    std::cout << "FEC:            " << (config.fec_enabled ? "enabled" : "disabled") << std::endl;
    std::cout << "Random payload: " << (config.random_payload ? "yes" : "no") << std::endl;
    std::cout << "Loopback seed:  " << config.loopback_seed << std::endl;
    std::cout << "RRC taps:       " << config.taps << std::endl;
    std::cout << "RRC coefficients: " << (config.cache_rrc_taps ? "cached" : "recomputed")
              << std::endl;
    if (config.loopback_awgn_snr_db) {
        std::cout << "Loopback AWGN:   " << *config.loopback_awgn_snr_db << " dB SNR" << std::endl;
    } else if (config.mode == "loopback-noise") {
        std::cout << "Loopback AWGN:   legacy per-packet SNR schedule" << std::endl;
    } else {
        std::cout << "Loopback AWGN:   off" << std::endl;
    }
    if (config.loopback_isi_delay > 0) {
        std::cout << "Loopback ISI:    delay " << config.loopback_isi_delay << " samples, gain "
                  << config.loopback_isi_gain << std::endl;
    } else {
        std::cout << "Loopback ISI:    off" << std::endl;
    }
        std::cout << "Packet interval:" << config.packet_interval_ms << " ms\n" << std::endl;

    if (!config.rrc_response_csv.empty()) {
        if (!write_rrc_response_csv(config.rrc_response_csv, config.taps))
            return 1;
        std::cout << "RRC response CSV: " << config.rrc_response_csv << '\n';
    }

        if (config.mode == "loopback") {
            return run_loopback_test(config, false);
        }
        if (config.mode == "loopback-noise") {
            return run_loopback_test(config, true);
        }
        if (!config.replay_file.empty()) {
            return run_replay_test(config.replay_file);
        }

        SdrDevices sdr_devices = initialize_sdrs(config, config.tx_channels, config.rx_channels);
        std::unique_ptr<Transmitter> tx = std::move(sdr_devices.tx);
        std::unique_ptr<Receiver> rx = std::move(sdr_devices.rx);

        TxPipeline tx_pipeline1, tx_pipeline2;
        std::vector<std::vector<std::vector<uint8_t>>> message(2);

        H2x2 H{};
        if (config.mu) {
            if (!run_calibration(*tx, *rx, config, H)) {
                std::cerr << "[CAL] failed, aborting\n";
                return 1;
            }
            std::cout << "[CAL] conditioning = " << H_conditioning(H) << '\n';
        } else {
            H = {{{cf{1.f, 0.f}, cf{0.f, 0.f}}, {cf{0.f, 0.f}, cf{1.f, 0.f}}}}; // identity, no ZF
        }

        for (std::size_t u = 0; u < (config.mu ? 2 : 1); ++u) {
            auto& input = config.inputs[u];

            if (input.is_file) {
                TxPipeline& pipeline = (u == 0) ? tx_pipeline1 : tx_pipeline2;

                message[u] = pipeline.file_reader(input.filename, config.payload_size);
                std::cout << "Number of packets generated from " << input.filename << ": "
                          << message[u].size() << std::endl;
                input.num_packets = message[u].size();
            } else {
                // Artificial payload
                for (std::size_t i = 0; i < input.num_packets; ++i) {
                    if (u == 0) {
                                    message[u].push_back(config.random_payload
                                     ? make_random_test_payload(i, config.payload_size)
                                     : make_test_payload(i, config.payload_size));
  
                    } else {
                                    message[u].push_back(config.random_payload
                                     ? make_random_test_payload(i, config.payload_size)
                                     : make_test_payload_backwards(i, config.payload_size));
  
                    }
                }
            }
        }

        // RX
        config.capture_s = capture_time(config);
        const auto capture_duration = std::chrono::duration<double>(config.capture_s);

        std::vector<std::vector<std::complex<float>>> captured_samples(config.rx_channels);
        for (auto& channel : captured_samples) {
            channel.reserve(static_cast<std::size_t>(config.capture_s * SAMPLE_FREQ * 1.2));
        }

        rx->start();

        auto start = std::chrono::steady_clock::now();
        std::thread rx_thread([&]() {
            while (std::chrono::steady_clock::now() - start < capture_duration) {

                auto chunk = rx->receive(RX_CHUNK_SIZE);

                for (std::size_t ch = 0; ch < chunk.samples.size(); ++ch) {
                    captured_samples[ch].insert(captured_samples[ch].end(),
                                                chunk.samples[ch].begin(), chunk.samples[ch].end());
                }
            }
        });

        std::this_thread::sleep_for(std::chrono::milliseconds(200)); // after rx.start(), before TX

        // TX
        size_t num_sent;
        size_t total_sent_tx0 = 0;
        size_t total_sent_tx1 = 0;
        const auto num_messages = std::max(message[0].size(), message[1].size());

        const auto t0 = std::chrono::steady_clock::now();
        for (std::size_t i = 0; i < num_messages; ++i) {
            std::vector<std::complex<float>> samples1;
            std::vector<std::complex<float>> samples2;

            if (i < message[0].size()) {
                samples1 = tx_pipeline1.generate_samples(message[0][i], config.tx_filter_mode,
                                                     config.taps, config.cache_rrc_taps,
                                                     config.fec_enabled);

                if (samples1.empty()) {
                    std::cerr << "[ERROR] TX generated no samples (M1)\n";
                    return 1;
                }
                total_sent_tx0 += samples1.size();
            }

            if (i < message[1].size()) {
                samples2 = tx_pipeline2.generate_samples(message[1][i], config.tx_filter_mode,
                                                     config.taps, config.cache_rrc_taps,
                                                     config.fec_enabled);

                if (samples2.empty()) {
                    std::cerr << "[ERROR] TX generated no samples (M2)\n";
                    return 1;
                }
                total_sent_tx1 += samples2.size();
            }

            const auto packet_length = std::max(samples1.size(), samples2.size());
            samples1.resize(packet_length, {});
            samples2.resize(packet_length, {});

            // padding when uneven length
            samples1.insert(samples1.begin(), config.LEAD_IN, {});
            samples1.insert(samples1.end(), config.TAIL, {});
            samples2.insert(samples2.begin(), config.LEAD_IN, {});
            samples2.insert(samples2.end(), config.TAIL, {});

            std::vector<std::vector<std::complex<float>>> tx_samples(config.tx_channels);

            tx_samples[0] = std::move(samples1);
            if (config.tx_channels == 2) {
                tx_samples[1] = config.mu ? std::move(samples2) : tx_samples[0];
            }

            num_sent = tx->send(tx_samples);

            if (num_sent != tx_samples[0].size()) {
                std::cerr << "[ERROR] Sample count mismatch: expected " << tx_samples[0].size()
                          << ", sent " << num_sent << '\n';
                return 1;
            }

            std::this_thread::sleep_for(std::chrono::milliseconds(TX_DELAY_MS));
        }

        std::cout << "[OK] Transmission complete, " << total_sent_tx0 << " (TX0) and "
                  << total_sent_tx1 << " (TX1)" << " samples sent" << std::endl;

        double tx_s = std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count();
        std::cout << "TX loop took " << tx_s << " s\n";

        std::this_thread::sleep_for(std::chrono::milliseconds(500));

        // RX
        rx->stop();
        rx_thread.join();
        std::cout << "[OK] RX capture complete" << std::endl;

        if (config.record) { // Recording
            std::filesystem::create_directories(config.out_dir);

            // RX samples
            for (std::size_t ch = 0; ch < captured_samples.size(); ++ch) {
                std::string filename = config.out_dir + "/rx" + std::to_string(ch) + ".iq";
                iq_recording::save_channel(captured_samples[ch], filename);
                std::cout << "Saved RX channel " << ch << ": " << captured_samples[ch].size()
                          << " samples\n";
            }

            // Payload
            iq_recording::save_payloads(message[0], config.out_dir + "/payloads.bin");
            if (config.mu)
                iq_recording::save_payloads(message[1], config.out_dir + "/payloads1.bin");

            // Config
            save_metadata(config, config.out_dir, H);

            std::cout << "[OK] Recording saved to: " << config.out_dir << std::endl;
        }

        if (config.mode == "siso") {
            evaluate("RX0 only", true, false, config, message, captured_samples, H);
        } else if (config.mode == "simo") {
            evaluate("RX0 only", true, false, config, message, captured_samples, H);
            evaluate("RX1 only", false, true, config, message, captured_samples, H);
            evaluate("RX0+RX1 (MRC)", true, true, config, message, captured_samples, H);
        } else if (config.mode == "mimo") {
            if (config.mu) {
                // evaluate("RX0 MU", true, false, config, message, captured_samples);
                // evaluate("RX1 MU", false, true, config, message, captured_samples);
                evaluate("ZF", true, true, config, message, captured_samples, H);
            } else {
                // evaluate("RX0 only", true, false, config, message[0], captured_samples);
                // evaluate("RX1 only", false, true, config, message[0], captured_samples);
                evaluate("RX0+RX1 (MRC)", true, true, config, message, captured_samples, H);
            }

        } else if (config.mode == "loopback" || config.mode == "loopback-noise") {
            evaluate(config.mode.data(), true, true, config, message, captured_samples, H);
        }

        return 0;

    } catch (const std::exception& e) {
        std::cerr << "[ERROR] " << e.what() << '\n';
        return 1;
    }
}