#include "common/config.h"

#include <uhd/stream.hpp>
#include <uhd/types/metadata.hpp>
#include <uhd/usrp/multi_usrp.hpp>

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <exception>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

namespace {

constexpr std::size_t CHANNEL = 0;
constexpr double TONE_HZ = 100e3;
constexpr std::size_t DEFAULT_TONE_SAMPLES = 2040;
constexpr std::size_t DEFAULT_CHUNK_SIZE = 2040;
constexpr float TONE_AMPLITUDE = 0.5f;

bool parse_options(int argc, char** argv, std::string& fpga_path,
                   std::optional<double>& master_clock_rate, bool& untimed,
                   std::size_t& sample_count, std::size_t& chunk_size) {
    for (int i = 1; i < argc; ++i) {
        const std::string option(argv[i]);
        if (option == "--fpga" && i + 1 < argc) {
            fpga_path = argv[++i];
        } else if (option == "--master-clock-rate" && i + 1 < argc) {
            try {
                master_clock_rate = std::stod(argv[++i]);
            } catch (const std::exception&) {
                return false;
            }
        } else if (option == "--untimed") {
            untimed = true;
        } else if (option == "--samples" && i + 1 < argc) {
            try {
                sample_count = std::stoull(argv[++i]);
            } catch (const std::exception&) {
                return false;
            }
        } else if (option == "--chunk-size" && i + 1 < argc) {
            try {
                chunk_size = std::stoull(argv[++i]);
            } catch (const std::exception&) {
                return false;
            }
        } else {
            return false;
        }
    }
    return sample_count > 0 && chunk_size > 0;
}

} // namespace

int main(int argc, char** argv) {
    std::string fpga_path;
    std::optional<double> master_clock_rate;
    bool untimed = false;
        std::size_t sample_count = DEFAULT_TONE_SAMPLES;
        std::size_t chunk_size = DEFAULT_CHUNK_SIZE;
        if (!parse_options(argc, argv, fpga_path, master_clock_rate, untimed, sample_count,
                                             chunk_size)) {
        std::cerr << "Usage: tx_usb_smoke_test [--fpga <image.bin>] "
                                         "[--master-clock-rate <Hz>] [--untimed] [--samples <count>] "
                                         "[--chunk-size <count>]\n";
        return 2;
    }

    try {
        std::string usrp_args = TX_SERIAL;
        if (!fpga_path.empty())
            usrp_args += ",fpga=" + fpga_path;
        auto usrp = uhd::usrp::multi_usrp::make(usrp_args);
        if (master_clock_rate)
            usrp->set_master_clock_rate(*master_clock_rate);

        std::cout << "FPGA image: " << (fpga_path.empty() ? "UHD default" : fpga_path) << '\n'
                  << "Master clock rate: " << usrp->get_master_clock_rate() << " Hz\n"
                  << "TX start: " << (untimed ? "immediate" : "timed") << '\n';
        usrp->set_clock_source(TX_REF);
        usrp->set_tx_subdev_spec(TX_SUBDEV);
        usrp->set_tx_rate(TX_RATE, CHANNEL);
        usrp->set_tx_freq(TX_FREQ, CHANNEL);
        usrp->set_tx_gain(TX_GAIN, CHANNEL);
        usrp->set_tx_bandwidth(TX_BANDWIDTH, CHANNEL);
        usrp->set_tx_antenna(TX_ANT, CHANNEL);
        std::cout << "Actual TX rate: " << usrp->get_tx_rate(CHANNEL) << " samples/s\n";

        uhd::stream_args_t stream_args("fc32", "sc16");
        stream_args.channels = {CHANNEL};
        const auto tx_stream = usrp->get_tx_stream(stream_args);
        std::cout << "TX streamer channels: " << tx_stream->get_num_channels()
              << ", max samples per packet: " << tx_stream->get_max_num_samps()
              << ", requested samples: " << sample_count
              << ", send chunk size: " << chunk_size << '\n';

        std::vector<std::complex<float>> tone(sample_count);
        for (std::size_t n = 0; n < tone.size(); ++n) {
            const double phase = 2.0 * M_PI * TONE_HZ * static_cast<double>(n) / SAMPLE_FREQ;
            tone[n] = TONE_AMPLITUDE *
                      std::complex<float>(static_cast<float>(std::cos(phase)),
                                          static_cast<float>(std::sin(phase)));
        }

        std::size_t sent = 0;
        std::size_t send_calls = 0;
        try {
            while (sent < tone.size()) {
                uhd::tx_metadata_t metadata;
                metadata.start_of_burst = (sent == 0);
                metadata.end_of_burst = false;
                metadata.has_time_spec = (sent == 0 && !untimed);
                if (sent == 0 && !untimed)
                    metadata.time_spec = usrp->get_time_now() + uhd::time_spec_t(0.05);

                const std::size_t requested = std::min(chunk_size, tone.size() - sent);
                ++send_calls;
                std::cout << "[TX-SEND] Call " << send_calls << ": requesting " << requested
                          << " samples at offset " << sent << '\n';
                std::vector<const void*> buffers = {tone.data() + sent};
                const auto count = tx_stream->send(buffers, requested, metadata, 1.0);
                if (count == 0) {
                    std::cerr << "[TX-SEND-FAIL] UHD accepted zero samples on call " << send_calls
                              << " after " << sent << '/' << tone.size() << " total samples\n";
                    return 1;
                }
                sent += count;
            }
        } catch (const std::exception& error) {
            std::cerr << "[TX-SEND-FAIL] Call " << send_calls << " failed after " << sent << '/'
                      << tone.size() << " samples: " << error.what() << '\n';
            return 1;
        }

        uhd::tx_metadata_t end_metadata;
        end_metadata.start_of_burst = false;
        end_metadata.end_of_burst = true;
        end_metadata.has_time_spec = false;
        const std::vector<const void*> end_buffers = {nullptr};
        try {
            tx_stream->send(end_buffers, 0, end_metadata, 1.0);
        } catch (const std::exception& error) {
            std::cerr << "[TX-EOB-FAIL] Tone sent, but end-of-burst failed: " << error.what() << '\n';
            return 1;
        }

        std::cout << "[PASS] Sent and ended " << sent << " samples at " << TONE_HZ / 1e3
                  << " kHz\n";
        return 0;
    } catch (const std::exception& error) {
        std::cerr << "[UHD-SETUP-FAIL] " << error.what() << '\n';
        return 1;
    }
}
