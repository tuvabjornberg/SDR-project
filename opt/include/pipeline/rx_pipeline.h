#pragma once

#include "common/config.h"
#include "mac/packet.h"
#include "phy/filter.h"
#include "phy/calibrate.h"
#include "phy/synchronizer.h"

#include <chrono>
#include <complex>
#include <cstdint>
#include <vector>

struct PreambleDiagnostic {
    std::size_t offset;
    std::size_t errors;
};

struct PipelineTimings {
    double cfo_correction_ms = 0.0;
    double rrc_filter_ms = 0.0;
    double synchronization_ms = 0.0;
    double demodulation_ms = 0.0;
    double parsing_ms = 0.0;
    double total_ms = 0.0;
};

struct RxStats {
    std::size_t preambles_detected = 0;
    std::size_t packets_decoded = 0;
    std::size_t parse_failures = 0;
    std::size_t invalid_offsets = 0;
    PipelineTimings timings;
};

enum class RxFilterMode {
    SoftwareRrc,
    Bypass
};

class RxPipeline {
  public:
        explicit RxPipeline(RxFilterMode filter_mode = RxFilterMode::SoftwareRrc,
                            int tap_count = TAPS, bool cache_taps = false,
                            bool fec_enabled = true);

    std::vector<std::vector<PacketStruct>>
    decode_packets(std::vector<std::vector<std::complex<float>>>& captured_samples, bool mu);

    std::vector<PacketStruct>
    decode_packets(std::vector<std::vector<std::complex<float>>>& captured_samples);

    std::vector<uint8_t> packet_to_msg(std::vector<PacketStruct> received_packets);

    const std::vector<std::vector<PacketStruct>>& rejected() const {
        return m_rejected;
    }

    const std::vector<size_t>& detected() const {
        return m_detected;
    }

    const RxStats& stats() const {
        return m_stats;
    }

    std::vector<std::vector<std::complex<float>>>
    preprocess(const std::vector<std::vector<std::complex<float>>>& captured);

    void set_H(const H2x2& H) {
        m_H = H;
    }
    const H2x2& H() const {
        return m_H;
    }

  private:
    std::vector<PacketStruct> demod_parse(std::vector<std::vector<std::complex<float>>>& filtered,
                                          const std::vector<Detection>& detections,
                                          std::size_t stream);
    static bool zf_detect(const std::vector<std::vector<std::complex<float>>>& rx,
                          std::vector<std::vector<std::complex<float>>>& separated,
                          const std::array<std::array<std::complex<float>, 2>, 2>& H);

    std::vector<PacketStruct> decode_single_stream(const std::vector<std::complex<float>>& samples,
                                                   std::size_t stream);

    std::vector<std::vector<PacketStruct>> m_rejected; // header OK, checksum failed
    std::vector<std::size_t> m_detected;

    RxStats m_stats;
    RxFilterMode m_filter_mode;
    int m_tap_count;
    bool m_cache_taps;
    bool m_fec_enabled;
    RRCFilter m_rrc_filter;
    std::vector<float> m_cached_taps;

    H2x2 m_H{{{cf{1.f, 0.f}, cf{0.3f, 0.f}}, {cf{0.2f, 0.f}, cf{1.f, 0.f}}}}; // loopback default
};