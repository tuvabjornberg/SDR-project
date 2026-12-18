#pragma once

#include "phy/synchronizer.h" 

#include <array>
#include <complex>
#include <cstddef>
#include <vector>

using cf = std::complex<float>;
using H2x2 = std::array<std::array<cf, 2>, 2>;

struct CalSlot {
    std::vector<std::vector<cf>> channels; // [tx_ch][sample]
};

std::vector<CalSlot> build_cal_slots(const std::vector<cf>& probe, std::size_t lead_in,
                                     std::size_t tail, std::size_t guard, std::size_t repeats,
                                     std::size_t& slot_len_out);

bool estimate_H(const std::vector<Detection>& detections, std::size_t slot_len,
                std::size_t num_slots, H2x2& H_out);

double H_conditioning(const H2x2& H);

bool check_calibration_zf(const std::vector<std::vector<cf>>& rx,
                                 const std::vector<Detection>& detections, std::size_t slot_len,
                                 std::size_t num_slots, std::size_t probe_len, const H2x2& H);