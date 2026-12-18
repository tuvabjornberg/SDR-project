#include "common/config.h"
#include "phy/filter.h"
#include "pipeline/rx_pipeline.h"
#include "pipeline/tx_pipeline.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

bool decodes_payload(RxFilterMode mode, const std::vector<std::complex<float>>& samples,
                     const std::vector<uint8_t>& expected, bool fec_enabled = true) {
    std::vector<std::vector<std::complex<float>>> captured{samples, samples};
    RxPipeline receiver(mode, TAPS, false, fec_enabled);
    const auto packets = receiver.decode_packets(captured);
    return packets.size() == 1 && packets.front().payload == expected;
}

bool symmetric_filter_matches_reference() {
    std::vector<std::complex<float>> input(4096);
    for (std::size_t i = 0; i < input.size(); ++i) {
        input[i] = {static_cast<float>(static_cast<int>(i % 19) - 9) / 9.0f,
                    static_cast<float>(static_cast<int>(i % 13) - 6) / 6.0f};
    }

    RRCFilter filter;
    const auto taps = filter.root_raised_cosine(
        GAIN, SAMPLE_FREQ, SYMBOL_RATE, ROLL_OFF_FACTOR, TAPS);
    const auto reference = filter.filter(input, taps);
    const auto optimized = filter.filter_symmetric(input, taps);
    if (reference.size() != optimized.size())
        return false;

    for (std::size_t i = 0; i < reference.size(); ++i) {
        if (std::abs(reference[i] - optimized[i]) > 1e-4f)
            return false;
    }
    return true;
}

bool write_comparison_csv(const std::string& path,
                          const std::vector<std::complex<float>>& software_tx,
                          const std::vector<std::complex<float>>& fpga_tx,
                          const std::vector<std::complex<float>>& software_rx,
                          const std::vector<std::complex<float>>& fpga_rx) {
    std::ofstream output(path);
    if (!output)
        return false;

    output << "sample,software_tx_i,software_tx_q,fpga_tx_i,fpga_tx_q,software_rx_i,fpga_rx_i\n";
    output << std::setprecision(std::numeric_limits<float>::max_digits10);
    const auto row_count = std::max({software_tx.size(), fpga_tx.size(), software_rx.size(),
                                     fpga_rx.size()});
    const auto write_value = [&output](const std::vector<std::complex<float>>& values,
                                       std::size_t sample, bool imag) {
        output << ',';
        if (sample >= values.size()) {
        } else {
            output << (imag ? values[sample].imag() : values[sample].real());
        }
    };

    for (std::size_t sample = 0; sample < row_count; ++sample) {
        output << sample;
        write_value(software_tx, sample, false);
        write_value(software_tx, sample, true);
        write_value(fpga_tx, sample, false);
        write_value(fpga_tx, sample, true);
        write_value(software_rx, sample, false);
        write_value(fpga_rx, sample, false);
        output << '\n';
    }
    return output.good();
}

int main(int argc, char** argv) {
    if (argc > 2) {
        std::cerr << "Usage: rx_pipeline_filter_test [comparison.csv]\n";
        return 1;
    }

    const std::string csv_path = argc == 2 ? argv[1] : "rrc_comparison.csv";
    if (!symmetric_filter_matches_reference()) {
        std::cerr << "Symmetric RRC convolution differs from the reference convolution\n";
        return 1;
    }

    const std::vector<uint8_t> payload{'r', 'r', 'c', '-', 't', 'x', '-', 'r', 'x'};

    TxPipeline software_transmitter;
    const auto software_tx = software_transmitter.generate_samples(payload);

    TxPipeline unfiltered_transmitter;
    const auto unfiltered = unfiltered_transmitter.generate_samples(payload, TxFilterMode::Bypass);

    RRCFilter software_filter;
    const auto software_taps = software_filter.root_raised_cosine(
        GAIN, SAMPLE_FREQ, SYMBOL_RATE, ROLL_OFF_FACTOR, FILTER_SPAN * SAMPLES_PER_SYMBOL + 1);
    const auto software_rx = software_filter.filter(software_tx, software_taps);

    RRCFilter fpga_filter;
    const auto fpga_taps = fpga_filter.root_raised_cosine(
        GAIN, SAMPLE_FREQ, SYMBOL_RATE, ROLL_OFF_FACTOR, 49);
    const auto fpga_tx = fpga_filter.filter(unfiltered, fpga_taps);
    const auto fpga_rx = fpga_filter.filter(fpga_tx, fpga_taps);

    if (!decodes_payload(RxFilterMode::SoftwareRrc, software_tx, payload)) {
        std::cerr << "C++ TX/RX RRC path failed to decode\n";
        return 1;
    }
    TxPipeline uncoded_transmitter;
    const auto uncoded_tx = uncoded_transmitter.generate_samples(
        payload, TxFilterMode::SoftwareRrc, TAPS, false, false);
    if (!decodes_payload(RxFilterMode::SoftwareRrc, uncoded_tx, payload, false)) {
        std::cerr << "Uncoded TX/RX RRC path failed to decode\n";
        return 1;
    }
    if (!decodes_payload(RxFilterMode::Bypass, fpga_rx, payload)) {
        std::cerr << "49-tap TX/RX RRC path failed to decode with host RX RRC bypassed\n";
        return 1;
    }
    if (!write_comparison_csv(csv_path, software_tx, fpga_tx, software_rx, fpga_rx)) {
        std::cerr << "Could not write comparison data: " << csv_path << '\n';
        return 1;
    }

    std::cout << "Both TX/RX chains decoded successfully. Wrote plot data to " << csv_path << '\n';
    return 0;
}