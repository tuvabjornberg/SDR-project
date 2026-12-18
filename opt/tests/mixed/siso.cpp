#include "common/config.h"
#include "common/settings.h"
#include "mac/packet.h"
#include "pipeline/rx_pipeline.h"
#include "pipeline/tx_pipeline.h"

#include <uhd/stream.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/types/stream_cmd.hpp>
#include <uhd/usrp/multi_usrp.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <fstream>
#include <iostream>
#include <string>
#include <thread>
#include <vector>

namespace {

struct PacketLog {
    std::size_t sequence;
    bool received = false;
    std::size_t bit_errors = 0;
};

std::vector<uint8_t> make_test_payload(std::size_t sequence, std::size_t payload_size) {
    std::vector<uint8_t> payload(payload_size);
    for (std::size_t i = 0; i < payload_size; ++i)
        payload[i] = static_cast<uint8_t>((sequence + i) & 0xFF);
    return payload;
}

std::size_t bit_count(uint8_t value) {
    std::size_t count = 0;
    while (value) {
        count += value & 1U;
        value >>= 1;
    }
    return count;
}

} // namespace

int main(int argc, char** argv) {
    TxFilterMode tx_filter_mode = TxFilterMode::Bypass;
    RxFilterMode rx_filter_mode = RxFilterMode::Bypass;
    std::string fpga_path;

    for (int i = 1; i < argc; ++i) {
        const std::string option(argv[i]);
        if (option == "--software-rrc") {
            tx_filter_mode = TxFilterMode::SoftwareRrc;
            rx_filter_mode = RxFilterMode::SoftwareRrc;
        } else if (option == "--fpga-rrc") {
            tx_filter_mode = TxFilterMode::Bypass;
            rx_filter_mode = RxFilterMode::Bypass;
        } else if (option == "--fpga" && i + 1 < argc) {
            fpga_path = argv[++i];
        } else {
            std::cerr << "Usage: siso [--fpga <image.bin>] [--fpga-rrc | --software-rrc]\n";
            return 2;
        }
    }

    constexpr std::size_t NUM_PACKETS = 200;
    constexpr std::size_t PAYLOAD_SIZE = 32;
    constexpr std::size_t LEAD_IN = 2400;
    constexpr std::size_t TAIL = 400;
    std::vector<PacketLog> packet_logs(NUM_PACKETS);

    std::string usrp_args = TX_SERIAL;
    if (!fpga_path.empty())
        usrp_args += ",fpga=" + fpga_path;
    auto usrp = uhd::usrp::multi_usrp::make(usrp_args);
    usrp->set_clock_source(TX_REF);
    usrp->set_tx_subdev_spec("A:A");
    usrp->set_rx_subdev_spec("A:A");

    usrp->set_tx_rate(TX_RATE, 0);
    usrp->set_tx_freq(TX_FREQ, 0);
    usrp->set_tx_gain(TX_GAIN, 0);
    usrp->set_tx_bandwidth(TX_BANDWIDTH, 0);
    usrp->set_tx_antenna(TX_ANT, 0);

    usrp->set_rx_rate(RX_RATE, 0);
    usrp->set_rx_freq(RX_FREQ, 0);
    usrp->set_rx_gain(RX_GAIN, 0);
    usrp->set_rx_bandwidth(RX_BANDWIDTH, 0);
    usrp->set_rx_antenna(RX_ANT, 0);

    uhd::stream_args_t tx_args("fc32", "sc16");
    tx_args.channels = {0};
    auto tx_stream = usrp->get_tx_stream(tx_args);

    uhd::stream_args_t rx_args("fc32", "sc16");
    rx_args.channels = {0};
    auto rx_stream = usrp->get_rx_stream(rx_args);

    std::vector<std::vector<uint8_t>> transmitted_payloads;
    transmitted_payloads.reserve(NUM_PACKETS);
    for (std::size_t i = 0; i < NUM_PACKETS; ++i)
        transmitted_payloads.push_back(make_test_payload(i, PAYLOAD_SIZE));

    std::vector<std::complex<float>> captured;
    captured.reserve(static_cast<std::size_t>(settings::RX_CAPTURE_SECONDS * SAMPLE_FREQ * 1.2));

    uhd::stream_cmd_t start_cmd(uhd::stream_cmd_t::STREAM_MODE_START_CONTINUOUS);
    start_cmd.stream_now = false;
    start_cmd.time_spec = usrp->get_time_now() + uhd::time_spec_t(0.1);
    rx_stream->issue_stream_cmd(start_cmd);

    std::this_thread::sleep_for(std::chrono::milliseconds(200));

    const auto capture_start = std::chrono::steady_clock::now();
    std::thread rx_thread([&]() {
        while (std::chrono::steady_clock::now() - capture_start <
               std::chrono::seconds(settings::RX_CAPTURE_SECONDS)) {
            std::array<std::complex<float>, settings::RX_CHUNK_SIZE> chunk{};
            uhd::rx_metadata_t md;
            std::vector<void*> buffs = {chunk.data()};
            const std::size_t count = rx_stream->recv(buffs, chunk.size(), md, 1.0);
            if (md.error_code == uhd::rx_metadata_t::ERROR_CODE_OVERFLOW)
                std::cerr << "[WARNING] RX overflow\n";
            if (count)
                captured.insert(captured.end(), chunk.begin(), chunk.begin() + count);
        }
    });

    TxPipeline tx_pipeline;
    std::cout << "========================================\n";
    std::cout << "SISO PACKET TEST (channel 0: TX/RX A -> RX2 A)\n";
    std::cout << "TX RRC: " << (tx_filter_mode == TxFilterMode::SoftwareRrc ? "C++" : "FPGA/bypassed")
              << " | RX RRC: "
              << (rx_filter_mode == RxFilterMode::SoftwareRrc ? "C++" : "FPGA/bypassed") << '\n';
    std::cout << "FPGA image: " << (fpga_path.empty() ? "UHD default" : fpga_path) << '\n';

    for (std::size_t i = 0; i < NUM_PACKETS; ++i) {
        auto samples = tx_pipeline.generate_samples(transmitted_payloads[i], tx_filter_mode);
        samples.insert(samples.begin(), LEAD_IN, std::complex<float>{0.0f, 0.0f});
        samples.insert(samples.end(), TAIL, std::complex<float>{0.0f, 0.0f});

        uhd::tx_metadata_t md;
        md.start_of_burst = true;
        md.end_of_burst = true;
        md.has_time_spec = true;
        md.time_spec = usrp->get_time_now() + uhd::time_spec_t(0.05);

        std::vector<const void*> buffs = {samples.data()};
        const std::size_t sent = tx_stream->send(buffs, samples.size(), md, 1.0);
        if (sent != samples.size()) {
            std::cerr << "TX sample count mismatch: expected " << samples.size() << ", sent "
                      << sent << '\n';
            return 1;
        }

        std::this_thread::sleep_for(std::chrono::milliseconds(settings::TX_DELAY_MS));
    }

    std::this_thread::sleep_for(std::chrono::milliseconds(500));

    uhd::stream_cmd_t stop_cmd(uhd::stream_cmd_t::STREAM_MODE_STOP_CONTINUOUS);
    rx_stream->issue_stream_cmd(stop_cmd);
    rx_thread.join();

    Synchronizer::Channels channels;
    channels[0] = std::move(captured);
    channels[1].assign(channels[0].size(), std::complex<float>{});

    RxPipeline rx_pipeline(rx_filter_mode);
    const auto packets = rx_pipeline.decode_packets(channels);

    std::size_t bit_errors = 0;
    std::size_t bits_compared = 0;
    for (const auto& packet : packets) {
        if (packet.header.sequence >= transmitted_payloads.size())
            continue;
        packet_logs[packet.header.sequence].received = true;
        const auto& expected = transmitted_payloads[packet.header.sequence];
        const std::size_t common = std::min(expected.size(), packet.payload.size());
        for (std::size_t i = 0; i < common; ++i) {
            const std::size_t errors = bit_count(expected[i] ^ packet.payload[i]);
            packet_logs[packet.header.sequence].bit_errors += errors;
            bit_errors += errors;
        }
        bits_compared += common * 8;
    }

    std::size_t received = 0;
    for (const auto& log : packet_logs)
        received += log.received;

    const double pdr = static_cast<double>(received) / NUM_PACKETS;
    const double ber = bits_compared ? static_cast<double>(bit_errors) / bits_compared : 0.0;

    std::cout << "\nTEST RESULTS\n";
    std::cout << "Packets transmitted: " << NUM_PACKETS << '\n';
    std::cout << "Preambles detected:  " << rx_pipeline.stats().preambles_detected << '\n';
    std::cout << "Packets decoded:     " << packets.size() << '\n';
    std::cout << "Unique packets:      " << received << '\n';
    std::cout << "PDR:                 " << pdr * 100.0 << " %\n";
    std::cout << "PER:                 " << (1.0 - pdr) * 100.0 << " %\n";
    std::cout << "Bit errors:          " << bit_errors << '\n';
    std::cout << "Bits compared:       " << bits_compared << '\n';
    std::cout << "BER:                 " << ber << '\n';

    const std::string csv_name = tx_filter_mode == TxFilterMode::Bypass
                                     ? "siso_fpga_rrc_results.csv"
                                     : "siso_software_rrc_results.csv";
    std::ofstream csv(csv_name);
    csv << "sequence,received,bit_errors\n";
    for (std::size_t i = 0; i < packet_logs.size(); ++i)
        csv << i << ',' << packet_logs[i].received << ',' << packet_logs[i].bit_errors << '\n';

    std::cout << "Saved packet log: " << csv_name << '\n';
    return 0;
}
