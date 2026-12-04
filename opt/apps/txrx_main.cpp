// #include "common/config.h"
// #include "mac/packet.h"
#include "mac/preamble.h"
// #include "pipeline/rx_pipeline.h"
#include "helpers.h"
#include "pipeline/tx_pipeline.h"
#include "radio/receiver.h"
#include "radio/transmitter.h"

#include <chrono>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <random>
#include <string>
#include <sys/resource.h>
#include <thread>
#include <vector>

// Fixed seed
std::mt19937 noise_rng(987654);

static void add_awgn(std::vector<std::complex<float>>& samples, double snr_db,
                     std::size_t skip = 0) {
    double power = 0.0;
    for (const auto& s : samples)
        power += std::norm(s);
    power /= samples.size();

    const double noise_power = power / std::pow(10.0, snr_db / 10.0);
    std::normal_distribution<float> n(0.f, static_cast<float>(std::sqrt(noise_power / 2.0)));

    for (std::size_t k = skip; k < samples.size(); ++k)
        samples[k] += std::complex<float>{n(noise_rng), n(noise_rng)};
}

SdrDevices initialize_sdrs(const TestConfig& options, std::size_t num_tx_channels,
                           std::size_t num_rx_channels) {
    SdrDevices devices;

    if (options.single_sdr) {
        auto usrp = uhd::usrp::multi_usrp::make("serial=" + options.tx_serial);

        usrp->set_clock_source("internal");
        usrp->set_tx_subdev_spec(TX_SUBDEV);
        usrp->set_rx_subdev_spec(RX_SUBDEV);

        devices.tx = std::make_unique<Transmitter>(usrp, num_tx_channels);
        devices.rx = std::make_unique<Receiver>(usrp, num_rx_channels);

    } else {
        devices.tx = std::make_unique<Transmitter>(options.tx_serial, num_tx_channels);
        devices.rx = std::make_unique<Receiver>(options.rx_serial, num_rx_channels);
    }

    return devices;
}

int run_loopback_test(const TestConfig& config, bool use_noise) {
    const std::size_t message2_packets =
        config.mu
            ? config.num_packets + 5
            : config.num_packets; // TODO: only set to have a different size between the messages

    constexpr std::size_t PACKET_GAP = 10000;
    constexpr std::size_t PREAMBLE_GUARD =
        PREAMBLE_SAMPLES + (FILTER_SPAN * SAMPLES_PER_SYMBOL) / 2;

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

    message[0].reserve(config.num_packets);
    for (std::size_t i = 0; i < config.num_packets; ++i) {
        message[0].push_back(make_test_payload(i, config.payload_size));
    }
    if (config.mu) {
        message[1].reserve(message2_packets);
        for (std::size_t i = 0; i < message2_packets; ++i) {
            message[1].push_back(make_test_payload_backwards(i, config.payload_size));
        }
    }

    const auto num_messages = std::max(message[0].size(), message[1].size());
    for (std::size_t i = 0; i < num_messages; ++i) {
        if (i < message[0].size()) {
            auto samples = tx_pipeline1.generate_samples(message[0][i]);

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

            if (use_noise) {
                add_awgn(samples, *SNR_DB[i % SNR_DB.size()], PREAMBLE_GUARD);
            }

            tx_samples[0].insert(tx_samples[0].end(), samples.begin(), samples.end());
        }

        if (config.tx_channels == 2) {
            if (config.mu) {
                if (i < message[1].size()) {
                    auto samples = tx_pipeline2.generate_samples(message[1][i]);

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

                    if (use_noise) {
                        add_awgn(samples, *SNR_DB[i % SNR_DB.size()], PREAMBLE_GUARD);
                    }

                    tx_samples[1].insert(tx_samples[1].end(), samples.begin(), samples.end());
                }
            } else {
                tx_samples[1] = tx_samples[0];
            }
        }
    }

    tx_samples[0].insert(tx_samples[0].end(), config.TAIL, std::complex<float>{0.f, 0.f});
    tx_samples[1].insert(tx_samples[1].end(), config.TAIL, std::complex<float>{0.f, 0.f});

    std::vector<std::vector<std::complex<float>>> captured_samples(config.tx_channels);

    if (config.mu) {
        const size_t n = std::max(tx_samples[0].size(), tx_samples[1].size());
        tx_samples[0].resize(n, {});
        tx_samples[1].resize(n, {});
        captured_samples[0].assign(n, {});
        captured_samples[1].assign(n, {});
        // H = [h00 h01; h10 h11], complex gains
        const std::complex<float> h00{0.8f, 0.6f};                           // TODO:
        const std::complex<float> h01{std::polar(0.3f, float(M_PI / 3.0))};  // TODO:
        const std::complex<float> h10{std::polar(0.2f, float(-M_PI / 4.0))}; // TODO:
        const std::complex<float> h11{std::polar(1.0f, float(M_PI / 6.0))};  // TODO:

        for (size_t k = 0; k < n; ++k) {
            captured_samples[0][k] = h00 * tx_samples[0][k] + h01 * tx_samples[1][k];
            captured_samples[1][k] = h10 * tx_samples[0][k] + h11 * tx_samples[1][k];
        }

        evaluate(use_noise ? "MU: LOOPBACK WITH NOISE" : "MU: LOOPBACK", true, true, config,
                 message, captured_samples);
    } else {
        captured_samples[0] = tx_samples[0];
        captured_samples[1] = tx_samples[0];

        evaluate(use_noise ? "LOOPBACK WITH NOISE" : "LOOPBACK", true, true, config, message,
                 captured_samples);
    }

    return 0;
}

int main(int argc, char** argv) {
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
    std::cout << "RX channels:    "
              << ((config.mode == "loopback" || config.mode == "loopback-noise")
                      ? "N/A"
                      : std::to_string(config.rx_channels))
              << std::endl;
    std::cout << "Packets:        " << config.num_packets << std::endl;
    std::cout << "Payload size:   " << config.payload_size << " bytes" << std::endl;
    std::cout << "Packet interval:" << config.packet_interval_ms << " ms\n" << std::endl;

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

    if (config.input_file.empty()) {
        // Artificial payload
        message[0].reserve(config.num_packets);
        for (std::size_t i = 0; i < config.num_packets; ++i) {
            message[0].push_back(make_test_payload(i, config.payload_size));
        }

        if (config.tx_channels == 2) {
            if (config.mu) {
                message[1].reserve(
                    config.num_packets +
                    5); // TODO: only set to have a different size between the messages
                for (std::size_t i = 0; i < config.num_packets + 5; ++i) {
                    message[1].push_back(make_test_payload_backwards(i, config.payload_size));
                }
            } else {
                message[1] = message[0];
            }
        }
    } else {
        message[0] = tx_pipeline1.file_reader(config.input_file, config.payload_size);
        std::cout << "Number of packets generated from " << config.input_file << ": "
                  << message[0].size() << std::endl;
        config.num_packets = message[0].size();
        if (config.tx_channels == 2) {
            message[1] = message[0];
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
                captured_samples[ch].insert(captured_samples[ch].end(), chunk.samples[ch].begin(),
                                            chunk.samples[ch].end());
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
            samples1 = tx_pipeline1.generate_samples(message[0][i]);

            if (samples1.empty()) {
                std::cerr << "[ERROR] TX generated no samples (M1)\n";
                return 1;
            }
            total_sent_tx0 += samples1.size();
        }

        if (i < message[1].size()) {
            samples2 = tx_pipeline2.generate_samples(message[1][i]);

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

    std::cout << "[OK] Transmission complete, " << total_sent_tx0 << " (TX0) and " << total_sent_tx1
              << " (TX1)" << " samples sent" << std::endl;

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
        save_metadata(config, config.out_dir);

        std::cout << "[OK] Recording saved to: " << config.out_dir << std::endl;
    }

    if (config.mode == "siso") {
        evaluate("RX0 only", true, false, config, message, captured_samples);
    } else if (config.mode == "simo") {
        evaluate("RX0 only", true, false, config, message, captured_samples);
        evaluate("RX1 only", false, true, config, message, captured_samples);
        evaluate("RX0+RX1 (MRC)", true, true, config, message, captured_samples);
    } else if (config.mode == "mimo") {
        if (config.mu) {
            // evaluate("RX0 MU", true, false, config, message, captured_samples);
            // evaluate("RX1 MU", false, true, config, message, captured_samples);
            evaluate("ZF", true, true, config, message, captured_samples);
        } else {
            // evaluate("RX0 only", true, false, config, message[0], captured_samples);
            // evaluate("RX1 only", false, true, config, message[0], captured_samples);
            evaluate("RX0+RX1 (MRC)", true, true, config, message, captured_samples);
        }

    } else if (config.mode == "loopback" || config.mode == "loopback-noise") {
        evaluate(config.mode.data(), true, true, config, message, captured_samples);
    }

    return 0;
}