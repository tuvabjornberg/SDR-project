#include "pipeline/rx_pipeline.h"

// #include "common/config.h"
#include "mac/packet.h"
#include "mac/preamble.h"
#include "phy/filter.h"
#include "phy/modulator.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <iostream>
#include <vector>

std::size_t count_bits(uint32_t value) {
    std::size_t count = 0;

    while (value != 0) {
        count += value & 1U;
        value >>= 1;
    }

    return count;
}

std::vector<uint8_t> RxPipeline::packet_to_msg(std::vector<PacketStruct> received_packets) {
    std::vector<uint8_t> received_message;

    for (const auto& packet : received_packets) {

        std::cout << "[RX] Appending sequence " << packet.header.sequence << ", payload size "
                  << packet.payload.size() << " bytes" << std::endl;

        received_message.insert(received_message.end(), packet.payload.begin(),
                                packet.payload.end());
    }

    return received_message;
}

bool RxPipeline::zf_detect(const std::vector<std::vector<std::complex<float>>>& rx,
                           std::vector<std::vector<std::complex<float>>>& separated,
                           const std::array<std::array<std::complex<float>, 2>, 2>& H) {
    if (rx.size() < 2 || rx[0].size() != rx[1].size()) {
        return false;
    }

    const std::complex<float> determinant = H[0][0] * H[1][1] - H[0][1] * H[1][0];

    if (std::abs(determinant) < 1e-6f) {
        std::cerr << "[ERROR] Singular channel matrix\n";
        return false;
    }

    const std::complex<float> inv_det = std::complex<float>{1.f, 0.f} / determinant;

    const std::complex<float> h00 = H[1][1] * inv_det;
    const std::complex<float> h01 = -H[0][1] * inv_det;
    const std::complex<float> h10 = -H[1][0] * inv_det;
    const std::complex<float> h11 = H[0][0] * inv_det;

    const std::size_t n = rx[0].size();

    separated.resize(2);
    separated[0].resize(n);
    separated[1].resize(n);

    for (std::size_t k = 0; k < n; ++k) {
        separated[0][k] = h00 * rx[0][k] + h01 * rx[1][k];

        separated[1][k] = h10 * rx[0][k] + h11 * rx[1][k];
    }

    return true;
}

std::vector<std::vector<PacketStruct>>
RxPipeline::decode_packets(std::vector<std::vector<std::complex<float>>>& captured_samples,
                           bool mu) {
    auto start = std::chrono::steady_clock::now();
    Synchronizer synchronizer(captured_samples.size());

    // Coarse CFO correction. Both RX channels share one LO, so the same value applies to both.
    // The per-packet estimate in the synchronizer only has to handle the residual.
    constexpr double CFO_HZ = 1780.0;
    const double w = -2.0 * M_PI * CFO_HZ / SAMPLE_FREQ;

    std::vector<std::vector<std::complex<float>>> filtered;
    filtered.resize(captured_samples.size());

    for (std::size_t ch = 0; ch < captured_samples.size(); ++ch) {
        const auto& in = captured_samples[ch];

        auto t0 = std::chrono::steady_clock::now();

        std::vector<std::complex<float>> corrected(in.size());
        for (std::size_t n = 0; n < in.size(); ++n) {
            const double ph = w * static_cast<double>(n);
            corrected[n] = in[n] * std::complex<float>(std::cos(ph), std::sin(ph));
        }

        auto t1 = std::chrono::steady_clock::now();

        RRCFilter rx_filter;
        filtered[ch] = rx_filter.filter(
            corrected, rx_filter.root_raised_cosine(GAIN, SAMPLE_FREQ, SYMBOL_RATE, ROLL_OFF_FACTOR,
                                                    FILTER_SPAN * SAMPLES_PER_SYMBOL + 1));

        auto t2 = std::chrono::steady_clock::now();

        m_stats.timings.cfo_correction_ms +=
            std::chrono::duration<double, std::milli>(t1 - t0).count();
        m_stats.timings.rrc_filter_ms += std::chrono::duration<double, std::milli>(t2 - t1).count();
    }

    // ZF HERE

    std::vector<std::vector<PacketStruct>> received_packets;
    const std::size_t num_streams = mu ? 2 : 1;
    m_rejected.assign(num_streams, {});
    m_detected.assign(num_streams, 0);

    if (mu) {
        received_packets.resize(2);
        using cf = std::complex<float>;
        // std::array<std::array<cf, 2>, 2> H{
        //     {{cf{1.0f, 0.0f}, cf{0.3f, 0.0f}}, {cf{0.2f, 0.0f}, cf{1.0f, 0.0f}}}}; //TODO: should
        //     not be hardcoded, instead estimated
        std::array<std::array<cf, 2>, 2> H{
            {{
                 cf{0.8f, 0.6f},                                  // h00 = 1.0 * e^(j·0.644)
                 std::polar(0.3f, static_cast<float>(M_PI / 3.0)) // h01 = 0.3 * e^(jπ/3)
             },
             {
                 std::polar(0.2f, static_cast<float>(-M_PI / 4.0)), // h10 = 0.2 * e^(-jπ/4)
                 std::polar(1.0f, static_cast<float>(M_PI / 6.0))   // h11 = 1.0 * e^(jπ/6)
             }}};

        std::vector<std::vector<std::complex<float>>> separated;

        if (!zf_detect(filtered, separated, H)) {
            // return {};
            return received_packets;
        }

        for (size_t i = 0; i < received_packets.size(); i++) {
            received_packets[i] = decode_single_stream(separated[i], i);
        }
    } else {
        auto t3 = std::chrono::steady_clock::now();
        const auto detections = synchronizer.process(filtered);
        auto t4 = std::chrono::steady_clock::now();
        m_stats.timings.synchronization_ms =
            std::chrono::duration<double, std::milli>(t4 - t3).count();

        if (detections.empty()) {
            std::cerr << "[RX] FAIL: No preamble detected\n";
        }
        m_stats.preambles_detected = detections.size();
        std::cout << "[RX] Preambles detected: " << detections.size() << '\n';

        received_packets.push_back(demod_parse(filtered, detections, 0));
    }

    for (size_t i = 0; i < received_packets.size(); i++) {
        std::sort(received_packets[i].begin(), received_packets[i].end(),
                  [](const PacketStruct& a, const PacketStruct& b) {
                      return a.header.sequence < b.header.sequence;
                  });
    }

    auto end = std::chrono::steady_clock::now();
    m_stats.timings.total_ms = std::chrono::duration<double, std::milli>(end - start).count();
    return received_packets;
}

std::vector<PacketStruct>
RxPipeline::demod_parse(std::vector<std::vector<std::complex<float>>>& filtered,
                        const std::vector<Detection>& detections, std::size_t stream) {
    Packet builder;
    Demodulator demodulator;
    std::vector<PacketStruct> received_packets;

    if (filtered.empty()) {
        return received_packets;
    }

    m_detected[stream] += detections.size();

    std::size_t n_samples = filtered[0].size();
    for (const auto& channel : filtered) {
        n_samples = std::min(n_samples, channel.size());
    }

    const std::size_t max_samples = (MIN_PACKET_SIZE + MAX_PAYLOAD_SIZE * 8) * SAMPLES_PER_SYMBOL;

    for (const auto& detection : detections) {
        if (detection.offset >= n_samples) {
            ++m_stats.invalid_offsets;
            continue;
        }

        const std::size_t end = std::min(n_samples, detection.offset + max_samples);
        std::vector<std::complex<float>> combined(end - detection.offset);

        // Maximal-ratio combining: weight each channel by conj(g) (its gain and phase estimated
        // on the preamble), after removing the residual CFO rotation.
        const double gain_norm = [&]() {
            double norm = 0.0;

            for (std::size_t ch = 0; ch < filtered.size(); ++ch) {
                norm += std::norm(detection.g[ch]);
            }

            return norm + 1e-30;
        }();

        for (std::size_t n = 0; n < combined.size(); ++n) {
            std::complex<double> sum{};
            for (std::size_t ch = 0; ch < filtered.size(); ++ch) {
                sum += std::conj(detection.g[ch]) *
                       std::complex<double>(filtered[ch][detection.offset + n]);
                // sum += std::conj(detection.g[ch]) *
                //        std::complex<float>(filtered[ch][detection.offset + n]);
            }
            const double ph = 2.0 * M_PI * detection.cfo_hz * static_cast<double>(n) / SAMPLE_FREQ;
            combined[n] = std::complex<float>(sum * std::polar(1.0, -ph) / gain_norm);
        }

        auto t0 = std::chrono::steady_clock::now();
        auto bits = demodulator.bpsk_demodulate(combined, SAMPLES_PER_SYMBOL, 0);

        auto t1 = std::chrono::steady_clock::now();

        const auto parsed_packet = builder.parse(bits);
        auto t2 = std::chrono::steady_clock::now();

        if (parsed_packet->valid) {
            m_stats.packets_decoded++;
        } else {
            ++m_stats.parse_failures;
            m_rejected[stream].push_back(*parsed_packet);
            continue;
        }

        m_stats.timings.demodulation_ms +=
            std::chrono::duration<double, std::milli>(t1 - t0).count();
        m_stats.timings.parsing_ms += std::chrono::duration<double, std::milli>(t2 - t1).count();

        received_packets.push_back(*parsed_packet);
    }

    return received_packets;
}

std::vector<PacketStruct>
RxPipeline::decode_single_stream(const std::vector<std::complex<float>>& samples,
                                 std::size_t stream) {
    std::vector<std::vector<std::complex<float>>> input(1);
    input[0] = samples;

    Synchronizer synchronizer(1);

    auto t3 = std::chrono::steady_clock::now();
    const auto detections = synchronizer.process(input);
    auto t4 = std::chrono::steady_clock::now();
    m_stats.timings.synchronization_ms +=
        std::chrono::duration<double, std::milli>(t4 - t3).count();

    if (detections.empty()) {
        std::cerr << "[RX] FAIL: No preamble detected\n";
    }
    m_stats.preambles_detected += detections.size();
    std::cout << "[RX] Preambles detected: " << detections.size() << '\n';

    return demod_parse(input, detections, stream);
}