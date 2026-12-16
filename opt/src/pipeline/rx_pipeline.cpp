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
    using cd = std::complex<double>;

    if (rx.size() != 2 || rx[0].size() != rx[1].size()) {
        std::cerr << "[ZF] Expected exactly two equally sized RX channels\n";
        return false;
    }

    cd h00{H[0][0].real(), H[0][0].imag()};
    cd h01{H[0][1].real(), H[0][1].imag()};
    cd h10{H[1][0].real(), H[1][0].imag()};
    cd h11{H[1][1].real(), H[1][1].imag()};

    for (const cd h : {h00, h01, h10, h11}) {
        if (!std::isfinite(h.real()) || !std::isfinite(h.imag())) {
            std::cerr << "[ZF] Channel matrix contains non-finite values\n";
            return false;
        }
    }

    const cd determinant = h00 * h11 - h01 * h10;
    const double frobenius_sq = std::norm(h00) + std::norm(h01) + std::norm(h10) + std::norm(h11);
    const double relative_det = std::abs(determinant) / (frobenius_sq + 1e-30);

    std::cout << "[ZF] |det(H)|=" << std::abs(determinant)
              << ", normalized determinant=" << relative_det << '\n';

    if (relative_det < 1e-5) {
        std::cerr << "[ZF] Channel matrix is singular or poorly conditioned\n";
        return false;
    }

    const cd inv_det = cd{1.0, 0.0} / determinant;
    const cd w00 = h11 * inv_det;
    const cd w01 = -h01 * inv_det;
    const cd w10 = -h10 * inv_det;
    const cd w11 = h00 * inv_det;

    const std::size_t n = rx[0].size();
    separated.assign(2, std::vector<std::complex<float>>(n));

    for (std::size_t k = 0; k < n; ++k) {
        const cd y0{rx[0][k].real(), rx[0][k].imag()};
        const cd y1{rx[1][k].real(), rx[1][k].imag()};
        const cd x0 = w00 * y0 + w01 * y1;
        const cd x1 = w10 * y0 + w11 * y1;
        separated[0][k] = {static_cast<float>(x0.real()), static_cast<float>(x0.imag())};
        separated[1][k] = {static_cast<float>(x1.real()), static_cast<float>(x1.imag())};
    }

    return true;
}

std::vector<std::vector<std::complex<float>>>
RxPipeline::preprocess(const std::vector<std::vector<std::complex<float>>>& captured_samples) {
    constexpr double CFO_HZ = 1780.0;
    const double w = -2.0 * M_PI * CFO_HZ / SAMPLE_FREQ;

    std::vector<std::vector<std::complex<float>>> filtered(captured_samples.size());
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
    return filtered;
}

std::vector<std::vector<PacketStruct>>
RxPipeline::decode_packets(std::vector<std::vector<std::complex<float>>>& captured_samples,
                           bool mu) {
    auto start = std::chrono::steady_clock::now();
    Synchronizer synchronizer(captured_samples.size());

    std::vector<std::vector<std::complex<float>>> filtered = preprocess(captured_samples);

    // ZF HERE

    std::vector<std::vector<PacketStruct>> received_packets;
    const std::size_t num_streams = mu ? 2 : 1;
    m_rejected.assign(num_streams, {});
    m_detected.assign(num_streams, 0);

    if (mu) {
        received_packets.resize(2);

        std::vector<std::vector<std::complex<float>>> separated;

        if (!zf_detect(filtered, separated, m_H)) {
            return received_packets;
        }

        for (std::size_t i = 0; i < separated.size(); ++i) {
            std::cout << "[ZF] Decoding separated stream " << i << '\n';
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
        if (detection.offset >= n_samples || filtered.size() > detection.g.size()) {
            ++m_stats.invalid_offsets;
            continue;
        }

        const std::size_t end = std::min(n_samples, detection.offset + max_samples);
        std::vector<std::complex<float>> combined(end - detection.offset);

        // Maximal-ratio combining: weight each channel by conj(g) (its gain and phase estimated
        // on the preamble), after removing the residual CFO rotation.
        double gain_norm = 0.0;
        for (const auto& gain : detection.g) {
            gain_norm += std::norm(gain);
        }
        if (!std::isfinite(gain_norm) || gain_norm < 1e-20) {
            ++m_stats.invalid_offsets;
            continue;
        }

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

        if (!parsed_packet.has_value() || !parsed_packet->valid) {
            ++m_stats.parse_failures;
            if (parsed_packet.has_value()) {
                m_rejected[stream].push_back(*parsed_packet);
            }
            continue;
        }

        m_stats.timings.demodulation_ms +=
            std::chrono::duration<double, std::milli>(t1 - t0).count();
        m_stats.timings.parsing_ms += std::chrono::duration<double, std::milli>(t2 - t1).count();

        ++m_stats.packets_decoded;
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