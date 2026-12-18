#pragma once

#include "common/config.h"
#include "mac/packet.h"
#include "phy/filter.h"

#include <complex>
#include <cstdint>
#include <vector>

enum class TxFilterMode {
    SoftwareRrc,
    Bypass
};

class TxPipeline {
  public:
    std::vector<std::vector<uint8_t>> file_reader(const std::string& filename,
                                                  std::size_t payload_size);
    std::vector<std::complex<float>> generate_samples(
        const std::vector<uint8_t>& payload,
      TxFilterMode filter_mode = TxFilterMode::SoftwareRrc,
      int tap_count = TAPS,
      bool cache_taps = false,
      bool fec_enabled = true);

  private:
    void normalize(std::vector<std::complex<float>>& samples);
    Packet m_builder{0};
    RRCFilter m_rrc_filter;
    std::vector<float> m_cached_taps;
};