#pragma once
#include "common/config.h"
#include "common/jpeg.h"
#include "iq_recording.h"
#include "mac/packet.h"
#include "phy/fec.h"
#include "pipeline/rx_pipeline.h"
#include "pipeline/tx_pipeline.h"
#include "radio/receiver.h"
#include "radio/transmitter.h"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstddef>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <optional>
#include <random>
#include <stdexcept>
#include <string>
#include <sys/resource.h>
#include <unordered_map>
#include <vector>

struct UserInput {
    bool is_file = false;
    std::string filename;
    std::size_t num_packets = 0;
};

struct TestConfig {
    std::vector<UserInput> inputs;
    std::size_t payload_size = 32;
    int packet_interval_ms = 10;

    std::string mode;
    bool mu = false;
    H2x2 H{};
    std::size_t tx_channels = 2;
    std::size_t rx_channels = 2;
    bool single_sdr = false;
    std::string tx_serial = "31993E7";
    std::string rx_serial = "31993F0";
    double capture_s = 0.0;

    std::string out_dir = "tests/outlog"; // where the CSV files go
    std::string label = "default";        // groups the runs of one experiment
    std::string run_id;                   // set in main()
    bool record = false;
    std::string replay_file;

    std::size_t LEAD_IN = 2400;
    std::size_t TAIL = 400;

    TxFilterMode tx_filter_mode = TxFilterMode::SoftwareRrc;
    RxFilterMode rx_filter_mode = RxFilterMode::SoftwareRrc;
    int taps = TAPS;
    bool cache_rrc_taps = false;
    bool fec_enabled = true;
    bool random_payload = false;
    uint32_t loopback_seed = 987654;
    std::optional<double> loopback_awgn_snr_db;
    std::size_t loopback_isi_delay = 0;
    double loopback_isi_gain = 0.25;
    bool loopback_isi_gain_set = false;
    std::string rrc_response_csv;
    std::string fpga_path;
};

struct SdrDevices {
    std::unique_ptr<Transmitter> tx;
    std::unique_ptr<Receiver> rx;
};

struct PacketResult {
    std::size_t sequence = 0;
    bool present = false; // some decoded candidate carried this sequence number
    bool valid = false;   // checksum passed
    std::size_t packet_bits = 0;
    std::size_t bit_errors = 0;
    std::size_t preamble_errors = 0;
    std::size_t seq_errors = 0;
    std::size_t length_errors = 0;
    std::size_t payload_errors = 0;
    std::size_t checksum_errors = 0;
    std::size_t rx_payload_bytes = 0;
    std::vector<std::size_t>
        error_positions; // bit index inside the packet (0 = first preamble bit)
};

struct RunInfo {
    std::string run;
    std::string label;
    std::string mode;
    std::string variant; // RX0 only / RX1 only / RX0+RX1 (MRC)
    double tx_gain = 0.0;
    double rx_gain = 0.0;
    double sample_rate = 0.0;
    double symbol_rate = 0.0;
    std::size_t num_packets = 0;
    std::size_t payload_bytes = 0;
    std::size_t detected = 0;
    std::size_t parse_failures = 0;
    std::size_t invalid_seq = 0; // decoded candidates whose sequence number was out of range
    PipelineTimings timings;
};

struct RunSummary {
    std::size_t present = 0;
    std::size_t decoded_valid = 0; // checksum passed
    std::size_t exact = 0;         // bit-exact
    std::size_t lost = 0;          // no candidate at all for this sequence number
    std::size_t bits_compared = 0;
    std::size_t bit_errors = 0;
    double pdr_valid = 0.0;
    double pdr_exact = 0.0;
    double ber = 0.0;
};

/**
 * @brief Generates a payload starting from the given sequence number and counts up, wraps after 255
 *
 * @param sequence sequence number of the packet
 * @param payload_size desired payload size in bytes
 * @return generated payload as a vector of bytes
 */
inline std::vector<uint8_t> make_test_payload(std::size_t sequence, std::size_t payload_size) {
    std::vector<uint8_t> payload(payload_size);

    for (std::size_t i = 0; i < payload_size; ++i) {
        payload[i] = static_cast<uint8_t>((sequence + i) & 0xFF);
    }

    return payload;
}

inline std::vector<uint8_t> make_random_test_payload(std::size_t sequence,
                                                     std::size_t payload_size,
                                                     std::size_t stream = 0) {
    const auto seed = static_cast<uint32_t>(sequence * 0x9e3779b9U) ^
                      static_cast<uint32_t>(stream * 0x85ebca6bU) ^ 0xa341316cU;
    std::mt19937 generator(seed);
    std::uniform_int_distribution<unsigned int> byte_distribution(0, 255);

    std::vector<uint8_t> payload(payload_size);
    for (auto& byte : payload) {
        byte = static_cast<uint8_t>(byte_distribution(generator));
    }
    return payload;
}

inline std::vector<uint8_t> make_test_payload_backwards(std::size_t sequence,
                                                        std::size_t payload_size) {
    std::vector<uint8_t> payload(payload_size);

    for (std::size_t i = 0; i < payload_size; ++i) {
        payload[i] = static_cast<uint8_t>((255 - sequence - i) & 0xFF);
    }

    return payload;
}

/**
 * @brief Counts the number of high bits in a 32-bit integer
 *
 * @param value the int whoch should be counted
 * @return number of bits set to 1
 */
inline std::size_t bit_cnt(uint32_t value) {
    std::size_t count = 0;

    while (value != 0) {
        count += value & 1U;
        value >>= 1;
    }

    return count;
}

/**
 * @brief Reconsytructs byte data from complex samples
 *
 * The real component of the complex sample is the I-value and the imaginary the Q-value.
 *
 * @param captured_samples the raw IQ-samples, grouped by packet and channel
 * @return a byte vector
 */
inline std::vector<uint8_t>
reconstruct_bytes(const std::vector<std::vector<std::complex<float>>>& captured_samples) {
    std::vector<uint8_t> data;

    for (const auto& packet : captured_samples) {
        for (const auto& sample : packet) {
            uint8_t byte_I = static_cast<uint8_t>(std::round(sample.real()));
            uint8_t byte_Q = static_cast<uint8_t>(std::round(sample.imag()));

            data.push_back(byte_I);
            data.push_back(byte_Q);
        }
    }

    return data;
}

struct Reconstruction {
    std::vector<uint8_t> data;
    std::vector<uint8_t> lost; // 1 = byte never received
};

/**
 * @brief Reconstructs the original file from successfully received packets.
 *
 * Missing bytes are set to 0, in order not to shift the entire sequence.
 *
 * @param received_packets packets recived by the receiver, decoded
 * @param transmitted_payloads original transmitted payloads, in sequence order
 * @return reconstructed data and a byte-loss map
 */
inline Reconstruction
reconstruct_file(const std::vector<PacketStruct>& received_packets,
                 const std::vector<std::vector<uint8_t>>& transmitted_payloads) {
    std::vector<std::size_t> start(transmitted_payloads.size() + 1, 0);
    for (std::size_t i = 0; i < transmitted_payloads.size(); ++i)
        start[i + 1] = start[i] + transmitted_payloads[i].size();

    Reconstruction r;
    r.data.assign(start.back(), 0x00);
    r.lost.assign(start.back(), 1);

    for (const auto& packet : received_packets) {
        if (!packet.valid)
            continue;
        const std::size_t seq = packet.header.sequence;
        if (seq >= transmitted_payloads.size())
            continue;

        const std::size_t n = std::min(packet.payload.size(), transmitted_payloads[seq].size());
        std::copy_n(packet.payload.begin(), n, r.data.begin() + start[seq]);
        std::fill_n(r.lost.begin() + start[seq], n, uint8_t{0});
    }
    return r;
}

/**
 * @brief Flattens a vector of byte vectors to a single byte vector
 *
 * @param the vector to be flattened
 * @return a single vector
 */
inline std::vector<uint8_t> flatten(const std::vector<std::vector<uint8_t>>& p) {
    std::vector<uint8_t> out;
    for (const auto& v : p)
        out.insert(out.end(), v.begin(), v.end());
    return out;
}

/**
 * @brief Saves the reconstructed data into a file
 *
 * @param data the data to be written to file
 * @param filename the filename of the output file
 * @param our_dir the directory to save the file
 * @param extension the extension of the file
 */
inline void save_file(const std::vector<uint8_t>& data, const std::string& filename,
                      const std::string& out_dir, const std::string extension) {
    std::filesystem::create_directories(out_dir);
    std::ofstream file(filename + extension, std::ios::binary);

    if (!file.is_open()) {
        throw std::runtime_error("Could not create output file");
    }

    file.write(reinterpret_cast<const char*>(data.data()), data.size());
    file.close();
}

/**
 * @brief Saves the configurations into a csv file
 *
 * @param config the configs to be saved
 * @param out_dir the direcorry to save the file
 */
inline void save_metadata(const TestConfig& config, const std::string& out_dir, const H2x2& H) {
    std::ofstream file(out_dir + "/metadata.csv");

    if (!file)
        throw std::runtime_error("Could not create metadata.csv");

    file << "key,value\n";

    file << "label," << config.label << '\n';
    file << "run_id," << config.run_id << '\n';
    file << "mode," << config.mode << '\n';
    file << "mu," << config.mu << '\n';

    file << "H00_real," << H[0][0].real() << '\n';
    file << "H00_imag," << H[0][0].imag() << '\n';
    file << "H01_real," << H[0][1].real() << '\n';
    file << "H01_imag," << H[0][1].imag() << '\n';
    file << "H10_real," << H[1][0].real() << '\n';
    file << "H10_imag," << H[1][0].imag() << '\n';
    file << "H11_real," << H[1][1].real() << '\n';
    file << "H11_imag," << H[1][1].imag() << '\n';

    file << "tx_channels," << config.tx_channels << '\n';
    file << "rx_channels," << config.rx_channels << '\n';
    file << "single_sdr," << config.single_sdr << '\n';

    file << "tx_serial," << config.tx_serial << '\n';
    file << "rx_serial," << config.rx_serial << '\n';

    if (config.mu) {
        file << "num_packets_user0," << config.inputs[0].num_packets << '\n';
        file << "num_packets_user1," << config.inputs[1].num_packets << '\n';
    } else {
        file << "num_packets," << config.inputs[0].num_packets << '\n';
    }

    file << "payload_size," << config.payload_size << '\n';
    file << "packet_interval_ms," << config.packet_interval_ms << '\n';

    file << "sample_rate," << SAMPLE_FREQ << '\n';
    file << "symbol_rate," << SYMBOL_RATE << '\n';

    file << "tx_gain," << TX_GAIN << '\n';
    file << "rx_gain," << RX_GAIN << '\n';

    file << "capture_s," << config.capture_s << '\n';
    file << "lead_in," << config.LEAD_IN << '\n';
    file << "tail," << config.TAIL << '\n';

    if (!file)
        throw std::runtime_error("Error writing metadata.csv");
}

/**
 * @brief Loads test configurations from a csv file
 *
 * @param input_dir the directory where the metadata file is stored
 * @return a populated TestConfig to be used in replaying a scenario
 */
inline TestConfig load_metadata(const std::string& input_dir) {
    std::ifstream file(input_dir + "/metadata.csv");

    if (!file)
        throw std::runtime_error("Could not open metadata.csv");

    std::unordered_map<std::string, std::string> values;

    std::string line;
    std::getline(file, line); // Skip CSV header

    while (std::getline(file, line)) {
        const auto separator = line.find(',');

        if (separator == std::string::npos)
            continue;

        std::string key = line.substr(0, separator);
        std::string value = line.substr(separator + 1);

        values[key] = value;
    }

    auto get = [&](const std::string& key) -> std::string {
        auto it = values.find(key);

        if (it == values.end())
            throw std::runtime_error("Missing metadata field: " + key);

        return it->second;
    };

    TestConfig config;

    config.label = get("label");
    config.run_id = get("run_id");
    config.mode = get("mode");
    config.mu = std::stoi(get("mu")) != 0;

    config.H[0][0] = cf(std::stod(get("H00_real")), std::stod(get("H00_imag")));
    config.H[0][1] = cf(std::stod(get("H01_real")), std::stod(get("H01_imag")));
    config.H[1][0] = cf(std::stod(get("H10_real")), std::stod(get("H10_imag")));
    config.H[1][1] = cf(std::stod(get("H11_real")), std::stod(get("H11_imag")));

    config.tx_channels = std::stoull(get("tx_channels"));
    config.rx_channels = std::stoull(get("rx_channels"));
    config.single_sdr = std::stoi(get("single_sdr")) != 0;

    config.tx_serial = get("tx_serial");
    config.rx_serial = get("rx_serial");

    if (config.mu) {
        UserInput user0;
        user0.num_packets = std::stoull(get("num_packets_user0"));

        UserInput user1;
        user1.num_packets = std::stoull(get("num_packets_user1"));

        config.inputs.push_back(user0);
        config.inputs.push_back(user1);
    } else {
        UserInput user;
        user.num_packets = std::stoull(get("num_packets"));

        config.inputs.push_back(user);
    }

    config.payload_size = std::stoull(get("payload_size"));
    config.packet_interval_ms = std::stoi(get("packet_interval_ms"));

    // config.capture_s = std::stod(get("capture_s"));
    config.LEAD_IN = std::stoull(get("lead_in"));
    config.TAIL = std::stoull(get("tail"));

    return config;
}

/**
 * @brief Determines which packet field a bit position belongs to
 *
 * For example bit 5 will belong to the preamble and bit 36 to the sequence number
 *
 * @param bit the bit position withing the packet
 * @param payload_bytes the payload size in bytes
 * @return name of the packet the bit belongs to
 */
inline const char* field_of(std::size_t bit, std::size_t payload_bytes) {
    const std::size_t header_end = PREAMBLE_SIZE + HEADER_SIZE;
    const std::size_t payload_end = header_end + payload_bytes * 8;
    if (bit < PREAMBLE_SIZE)
        return "preamble";
    if (bit < PREAMBLE_SIZE + 16)
        return "seq";
    if (bit < header_end)
        return "length";
    if (bit < payload_end)
        return "payload";
    return "checksum";
}

/**
 * @brief Opens a csv file and appends to it, or opens new if it doesn't exist
 *
 * @param path the path to the csv to be opened/created
 * @param header the csv header to write if empty
 * @return open output file stream
 */
inline std::ofstream open_append(const std::string& path, const std::string& header) {
    const bool fresh = !std::filesystem::exists(path) || std::filesystem::file_size(path) == 0;
    std::ofstream f(path, std::ios::app);
    if (fresh)
        f << header << '\n';
    return f;
}

/**
 * @brief Determines the reception status of a packet
 *
 * Possible return values:
 * - "lost": No packet candidate was detected
 * - "invalid": Packet was detected but failed checksum validation
 * - "ok": Packet was received without bit errors
 * - "valid_errors": Checksum passed, but bit errors were detected
 *
 * @param r the evaluation result
 * @return description of packet status
 */
inline const char* status_of(const PacketResult& r) {
    if (!r.present)
        return "lost";
    if (!r.valid)
        return "invalid";                             // checksum failed
    return r.bit_errors == 0 ? "ok" : "valid_errors"; // checksum ok but something else is wrong
}

/**
 * @brief Calculate and writes statistics to csv files
 *
 * Statistsics such as pdr, ber etc.
 *
 * @param out_dir directory of the output csv file
 * @param info the configurations and performance results
 * @param per_seq packet evaluations, indexed per sequence number
 * @return summary of calculated statistics
 */
// per_seq[s] is the result for transmitted sequence number s (present == false -> lost).
inline RunSummary write_results(const std::string& out_dir, const RunInfo& info,
                                const std::vector<PacketResult>& per_seq) {
    std::filesystem::create_directories(out_dir);

    RunSummary s;
    for (const auto& r : per_seq) {
        if (!r.present)
            continue;
        ++s.present;
        if (r.valid)
            ++s.decoded_valid;
        if (r.bit_errors == 0)
            ++s.exact;
        s.bits_compared += r.packet_bits;
        s.bit_errors += r.bit_errors;
    }
    s.lost = info.num_packets - s.present;
    s.pdr_valid = info.num_packets ? double(s.decoded_valid) / double(info.num_packets) : 0.0;
    s.pdr_exact = info.num_packets ? double(s.exact) / double(info.num_packets) : 0.0;
    s.ber = s.bits_compared ? double(s.bit_errors) / double(s.bits_compared) : 0.0;

    const std::string key = info.run + "," + info.label + "," + info.mode + "," + info.variant;
    const std::string key_cols = "run,label,mode,variant";

    {
        auto f = open_append(out_dir + "/summary.csv",
                             key_cols + ",tx_gain,rx_gain,sample_rate,symbol_rate,payload_bytes,"
                                        "num_packets,detected,present,decoded_valid,exact,lost,"
                                        "parse_failures,invalid_seq,pdr_valid,pdr_exact,"
                                        "bits_compared,bit_errors,ber,"
                                        "cfo_correction_ms,rrc_filter_ms,synchronization_ms,"
                                        "demodulation_ms,parsing_ms,total_ms");
        f << key << ',' << TX_GAIN << ',' << RX_GAIN << ',' << info.sample_rate << ','
          << info.symbol_rate << ',' << info.payload_bytes << ',' << info.num_packets << ','
          << info.detected << ',' << s.present << ',' << s.decoded_valid << ',' << s.exact << ','
          << s.lost << ',' << info.parse_failures << ',' << info.invalid_seq << ',' << s.pdr_valid
          << ',' << s.pdr_exact << ',' << s.bits_compared << ',' << s.bit_errors << ',' << s.ber
          << ',' << info.timings.cfo_correction_ms << ',' << info.timings.rrc_filter_ms << ','
          << info.timings.synchronization_ms << ',' << info.timings.demodulation_ms << ','
          << info.timings.parsing_ms << ',' << info.timings.total_ms << '\n';
    }

    {
        auto f = open_append(out_dir + "/packets.csv",
                             key_cols + ",sequence,status,valid,bit_errors,preamble_errors,"
                                        "seq_errors,length_errors,payload_errors,checksum_errors,"
                                        "packet_bits,rx_payload_bytes");
        for (std::size_t seq = 0; seq < per_seq.size(); ++seq) {
            const auto& r = per_seq[seq];
            f << key << ',' << seq << ',' << status_of(r) << ',' << (r.present && r.valid ? 1 : 0)
              << ',' << r.bit_errors << ',' << r.preamble_errors << ',' << r.seq_errors << ','
              << r.length_errors << ',' << r.payload_errors << ',' << r.checksum_errors << ','
              << r.packet_bits << ',' << r.rx_payload_bytes << '\n';
        }
    }

    {
        auto f = open_append(out_dir + "/bit_errors.csv", key_cols + ",sequence,bit_index,field");
        for (std::size_t seq = 0; seq < per_seq.size(); ++seq) {
            for (std::size_t pos : per_seq[seq].error_positions) {
                f << key << ',' << seq << ',' << pos << ',' << field_of(pos, info.payload_bytes)
                  << '\n';
            }
        }
    }

    return s;
}

// ---------------------- Evaluate ------------------------
/**
 * @brief Compares a transmitted packet with the received one
 *
 * @param tx the transmitted packets (original)
 * @param rx the received packet (decoded)
 * @return result containing statistics
 */
inline PacketResult compare_packets(const PacketStruct& tx, const PacketStruct& rx) {
    Packet builder;
    const auto tx_bits = builder.packet_to_bits(tx);
    const auto rx_bits = builder.packet_to_bits(rx);

    PacketResult r;
    r.sequence = tx.header.sequence;
    r.present = true;
    r.valid = rx.valid;
    r.packet_bits = tx_bits.size();
    r.rx_payload_bytes = rx.payload.size();

    const std::size_t seq_end = PREAMBLE_SIZE + 16;
    const std::size_t header_end = PREAMBLE_SIZE + HEADER_SIZE;
    const std::size_t payload_end = header_end + tx.payload.size() * 8;

    for (std::size_t i = 0; i < tx_bits.size(); ++i) {
        const bool wrong = (i >= rx_bits.size()) || (rx_bits[i] != tx_bits[i]);
        if (!wrong)
            continue;

        ++r.bit_errors;
        r.error_positions.push_back(i);

        if (i < PREAMBLE_SIZE)
            ++r.preamble_errors;
        else if (i < seq_end)
            ++r.seq_errors;
        else if (i < header_end)
            ++r.length_errors;
        else if (i < payload_end)
            ++r.payload_errors;
        else
            ++r.checksum_errors;
    }

    return r;
}

/**
 * @brief Decided which of the two packets is better.
 *
 * For the MRC to give more weight to a valid packet, and packets with less bit errors
 *
 * @param a first packet
 * @param b second packet
 * @return true if a is better than b
 */
// Several candidates can carry the same sequence number (duplicate detections, or a corrupted
// sequence field). Keep the best one: checksum-valid first, then fewest bit errors.
inline bool better(const PacketResult& a, const PacketResult& b) {
    if (a.valid != b.valid)
        return a.valid;
    return a.bit_errors < b.bit_errors;
}

/**
 * @brief Evaluates received packets, with selected channels.
 *
 * Decodes, calculate statistics, writes to files.
 *
 * @param name name of the evaluation
 * @param use0 enables the RX2 channel
 * @param use1 enables the RX1 channel
 * @param config the configs for the tests
 * @param transmitted_payloads the original transmitted payload
 * @param captured_samples the complex samples received from the receiver
 */
inline void evaluate(const char* name, bool use0, bool use1, const TestConfig& config,
                     const std::vector<std::vector<std::vector<uint8_t>>>& messages,
                     const std::vector<std::vector<std::complex<float>>>& captured_samples,
                     const H2x2& H) {
    auto in = captured_samples;

    // channel masking
    if (!config.mu) {
        if (!(use0 && in.size() >= 1) && !in.empty())
            std::fill(in[0].begin(), in[0].end(), std::complex<float>{});
        if (!(use1 && in.size() >= 2) && in.size() >= 2)
            std::fill(in[1].begin(), in[1].end(), std::complex<float>{});
    }

    RxPipeline rx_pipeline(config.rx_filter_mode, config.taps, config.cache_rrc_taps,
                           config.fec_enabled);
    rx_pipeline.set_H(H);

    std::cout << "Decoding packets started" << std::endl;
    const auto received_packets = rx_pipeline.decode_packets(in, config.mu);
    const auto& rejected_packets = rx_pipeline.rejected();
    const auto& detected_per_user = rx_pipeline.detected();
    std::cout << "Finished decoding, starting comparison" << std::endl;

    const auto& rx_stats = rx_pipeline.stats();

    if (received_packets.empty()) {
        std::cerr << "[EVAL] decode_packets returned no streams\n";
        return;
    }

    const std::size_t num_users = received_packets.size();
    if (messages.size() < num_users) {
        std::cerr << "[EVAL] " << num_users << " streams decoded but only " << messages.size()
                  << " message sets given\n";
        return;
    }

    RunInfo info;

    for (std::size_t u = 0; u < num_users; ++u) {
        const auto& payloads = messages[u];
        const std::string variant =
            config.mu ? std::string(name) + " user " + std::to_string(u) : std::string(name);

        std::vector<PacketStruct> all_packets = received_packets[u];
        if (u < rejected_packets.size())
            all_packets.insert(all_packets.end(), rejected_packets[u].begin(),
                               rejected_packets[u].end());

        const std::size_t parse_failures =
            u < rejected_packets.size() ? rejected_packets[u].size() : 0;
        const std::size_t detected = u < detected_per_user.size() ? detected_per_user[u] : 0;

        std::cout << variant << ": decoded " << received_packets[u].size() << " / "
                  << payloads.size() << ", parser failures "
                  << (config.mu ? (u < rejected_packets.size() ? rejected_packets[u].size() : 0)
                                : parse_failures)
                  << std::endl;

        std::vector<PacketResult> per_seq(payloads.size());
        for (std::size_t s = 0; s < per_seq.size(); ++s) {
            per_seq[s].sequence = s;
        }

        Packet builder;
        int invalid_seq = 0;

        for (const auto& packet : all_packets) {
            const std::size_t sequence = packet.header.sequence;

            if (sequence >= per_seq.size()) {
                ++invalid_seq;
                continue;
            }

            const auto original =
                builder.build(payloads[sequence], 0, static_cast<uint16_t>(sequence));
            PacketResult r = compare_packets(original, packet);
            if (r.bit_errors != 0) {
                std::cout << " -> MISMATCH for packet " << sequence << ", valid: " << packet.valid
                          << "\n total bit errors: " << r.bit_errors << " of " << r.packet_bits
                          << "\n preamble: " << r.preamble_errors << ", seq: " << r.seq_errors
                          << ", length: " << r.length_errors << ", payload: " << r.payload_errors
                          << ", checksum: " << r.checksum_errors << std::endl;
            }

            if (!per_seq[sequence].present || better(r, per_seq[sequence]))
                per_seq[sequence] = std::move(r);
        }

        info.run = config.run_id;
        info.label = config.label;
        info.mode = config.mode;
        info.variant = variant;
        info.tx_gain = TX_GAIN;
        info.rx_gain = RX_GAIN;
        info.sample_rate = SAMPLE_FREQ;
        info.symbol_rate = SYMBOL_RATE;
        info.num_packets = payloads.size();
        info.payload_bytes = config.payload_size;
        info.detected = detected;
        info.parse_failures = config.mu
                                  ? (u < rejected_packets.size() ? rejected_packets[u].size() : 0)
                                  : parse_failures;
        info.invalid_seq = invalid_seq;
        info.timings.cfo_correction_ms = rx_stats.timings.cfo_correction_ms;
        info.timings.rrc_filter_ms = rx_stats.timings.rrc_filter_ms;
        info.timings.synchronization_ms = rx_stats.timings.synchronization_ms;
        info.timings.demodulation_ms = rx_stats.timings.demodulation_ms;
        info.timings.parsing_ms = rx_stats.timings.parsing_ms;
        info.timings.total_ms = rx_stats.timings.total_ms;

        std::string output_dir =
            config.record ? "tests/recordings/" + config.label : config.out_dir;
        const RunSummary s = write_results(output_dir, info, per_seq);

        if (config.mode == "siso" || config.mu || (use0 && use1)) { // SISO, ZF or MRC
            std::cout << "\n========================================\n";
            std::cout << "TEST RESULTS" << (config.mu ? " (user " + std::to_string(u) + ")" : "")
                      << "\n========================================\n";

            std::cout << "Packets transmitted:                  " << payloads.size() << std::endl;
            std::cout << "Detected preambles:                   " << detected << std::endl;
            std::cout << "Successfully decoded packets:         " << s.decoded_valid << std::endl;
            std::cout << "Parser failures:                      " << parse_failures << std::endl;
            std::cout << "Packets lost:                         " << s.lost << std::endl;
            std::cout << "Packets with invalid sequence:        " << invalid_seq << std::endl;
            std::cout << "Duplicate sequence (nothing decoded): "
                      << static_cast<long>(detected) - static_cast<long>(s.present) - invalid_seq
                      << std::endl;

            std::cout << "\nPDR (checksum ok): " << s.pdr_valid * 100.0 << " %" << std::endl;
            std::cout << "PDR (bit-exact):   " << s.pdr_exact * 100.0 << " %" << std::endl;

            std::cout << "\nBits compared: " << s.bits_compared << std::endl;
            std::cout << "Bit errors:    " << s.bit_errors << std::endl;
            std::cout << "BER:           " << s.ber * 100.0 << " %\n" << std::endl;

            if (u < config.inputs.size() && config.inputs[u].is_file) {
                const std::string extension =
                    std::filesystem::path(config.inputs[u].filename).extension().string();
                if (extension == ".jpg" || extension == ".jpeg" || extension == ".txt") {
                    auto rec = reconstruct_file(received_packets[u], payloads);

                    std::string filename =
                        std::filesystem::path(config.inputs[u].filename).stem().string();
                    std::string output_path = output_dir + "/" + filename + "_reconstructed";

                    save_file(rec.data, output_path, output_dir, extension);

                    const std::size_t lost_bytes =
                        std::count(rec.lost.begin(), rec.lost.end(), uint8_t{1});
                    std::cout << "Lost bytes: " << lost_bytes << " / " << rec.data.size() << "\n";

                    if (extension == ".jpg" || extension == ".jpeg") {
                        try {
                            auto damaged =
                                jpegres::find_damaged_intervals(flatten(payloads), rec.lost);
                            auto img = jpegres::decode_and_mark(rec.data, damaged);
                            save_ppm(img, output_path + "_marked.ppm");
                            std::cout << "Marked image saved to: " << output_path
                                      << "_marked.png\n";
                        } catch (const std::exception& e) {
                            std::cerr
                                << "Could not decode image (header packets lost?): " << e.what()
                                << "\n";
                        }
                    }
                }
            }
        }
    }
    if (config.mode == "siso" || config.mu || (use0 && use1)) {
        std::cout << "Time for CFO correction:   " << info.timings.cfo_correction_ms << " ms\n";
        std::cout << "Time for filter:             " << info.timings.rrc_filter_ms << " ms\n";
        std::cout << "Time for synchronization:    " << info.timings.synchronization_ms << " ms\n";
        std::cout << "Time for demodulation:       " << info.timings.demodulation_ms << " ms\n";
        std::cout << "Time for parsing:            " << info.timings.parsing_ms << " ms\n";
        std::cout << "Total time for decoding:     " << info.timings.total_ms << " ms\n";
    }
}

/**
 * @brief Replays a previously recorded test
 *
 * @param recording_dir the directory of the recorded bit-file with IQ-samples, payloads.bin and
 * metadata.csv
 * @return 0 if successful
 */
inline int run_replay_test(const std::string& recording_dir) {
    TestConfig replay_config = load_metadata(recording_dir);

    std::cout << "\n========== REPLAYING RECORDING ==========\n";
    std::cout << "Label:        " << replay_config.label << '\n';
    std::cout << "Mode:         " << replay_config.mode << '\n';
    std::cout << "MU:           " << (replay_config.mu ? "yes" : "no") << '\n';
    std::cout << "Packets:      ";
    if (replay_config.mu) {
        std::cout << "User 0: " << replay_config.inputs[0].num_packets
                  << " User 1: " << replay_config.inputs[1].num_packets;
    } else {
        std::cout << replay_config.inputs[0].num_packets;
    }
    std::cout << '\n';
    std::cout << "Payload size: " << replay_config.payload_size << '\n';

    std::vector<std::vector<std::complex<float>>> captured_samples;
    for (std::size_t ch = 0; ch < replay_config.rx_channels; ++ch) {
        captured_samples.push_back(
            iq_recording::load_channel(recording_dir + "/rx" + std::to_string(ch) + ".iq"));
    }

    std::vector<std::vector<std::vector<uint8_t>>> message(2);
    message[0] = iq_recording::load_transmitted_payloads(recording_dir + "/payloads.bin");
    if (replay_config.mu)
        message[1] = iq_recording::load_transmitted_payloads(recording_dir + "/payloads1.bin");
    else
        message[1] = message[0]; // non-MU: both TX channels transmit the same message

    if (replay_config.mode == "siso") {
        evaluate("RX0 only", true, false, replay_config, message, captured_samples, {});
    } else if (replay_config.mode == "simo") {
        evaluate("RX0 only", true, false, replay_config, message, captured_samples, {});
        evaluate("RX1 only", false, true, replay_config, message, captured_samples, {});
        evaluate("RX0+RX1 (MRC)", true, true, replay_config, message, captured_samples, {});
    } else if (replay_config.mode == "mimo") {
        if (replay_config.mu) {
            evaluate("ZF", true, true, replay_config, message, captured_samples, replay_config.H);
        } else {
            evaluate("RX0 only", true, false, replay_config, message, captured_samples, {});
            evaluate("RX1 only", false, true, replay_config, message, captured_samples, {});
            evaluate("RX0+RX1 (MRC)", true, true, replay_config, message, captured_samples, {});
        }
    }

    return 0;
}

enum class Node { TX, RX, TXRX };

inline void print_option(const std::string& option, const std::string& description) {
    std::cout << "  " << std::left << std::setw(25) << option << "\t" << description << '\n';
}

inline void print_options(Node node) {
    switch (node) {
    case Node::TX:
        std::cout << "Usage: ./transmitter --tx-serial <TX_SERIAL> "
                     "--tx-channels <NUMBER> --input <FILEPATH or NUMBER> [--fpga <FILEPATH>]\n";
        break;

    case Node::RX:
        std::cout << "Usage: ./receiver --rx-serial <RX_SERIAL> "
                     "--rx-channels <NUMBER> --tx_channels <1 or 2> --label <TEXT> --input <NUMBER "
                     ">\n";
        break;

    case Node::TXRX:
        std::cout << "Usage normal run: ./txrx --tx-serial <TX_SERIAL> --tx_channels <1 or 2>"
                     "--rx-serial <RX_SERIAL> --rx_channels <1 or 2> --label <TEXT> "
                     "--input <FILEPATH or NUMBER>"
                  << std::endl;
        std::cout << "Usage recording run: ./txrx --tx-serial <TX_SERIAL> --tx_channels <1 or 2>"
                     "--rx-serial <RX_SERIAL> --rx_channels <1 or 2> --label <TEXT> "
                     "--input <FILEPATH or NUMBER> --record"
                  << std::endl;
        std::cout << "Usage replay run: ./txrx --replay <FILEPATH> " << std::endl;
        break;
    }

    std::cout << "\nOptions:\n";

    switch (node) {
    case Node::TX:
        print_option("--tx-serial <SERIAL>",
                     "Specify the serial number of the TX SDR (default: 3199E7)");
        print_option("--tx-channels <NUMBER> ", "Number of TX channels, 1 channel = TX/RX A and 2 "
                                                "channels = TX/RX A & TX/RX B (default: 2)");
        print_option("--input <FILEPATH or NUMBER>",
                     "The filepath to the input file to transmit (.txt or .jpeg/.jpg) or the "
                     "number of packets sent from a synthetic counter as data");
        print_option("--fpga <filepath>", "Load this FPGA image instead of UHD's default");
        break;

    case Node::RX:
        print_option("--rx-serial <SERIAL>",
                     "Specify the serial number of the RX SDR (default: 3199F0)");
        print_option(
            "--rx-channels <NUMBER>",
            "Number of RX channels, 1 channel = RX2 A and 2 channels = RX2 A & RX2 B (default: 2)");
        print_option("--tx-channels <NUMBER> ",
                     "Number of TX channels (only for logging siso, simo, mimo) (default: 2)");
        print_option("--label <TEXT>", "Experiment name stored in every CSV row");
        print_option("--input <NUMBER>",
                     "The number of packets transmitted, will decide capture time");
        print_option("--fpga <filepath>", "Load this FPGA image instead of UHD's default");
        break;

    case Node::TXRX:
        print_option("--loopback", "Run a loopback test without SDR hardware");
        print_option("--loopback-noise", "Run loopback test with added noise");
        print_option("--no-fec", "Disable forward-error correction for baseline comparison");
        print_option("--random-payload", "Use deterministic random payload bytes in synthetic runs");
        print_option("--awgn-db <SNR>", "Add deterministic-seed AWGN at this loopback SNR in dB");
        print_option("--seed <INTEGER>", "Set the loopback AWGN seed (default: 987654)");
        print_option("--isi-delay <SAMPLES>", "Add a delayed echo in loopback to model ISI");
        print_option("--isi-gain <0..1>", "Delayed echo amplitude (default: 0.25)");
        print_option("--mu",
                     "Multi-user mode, Base station = TX node, User = RX node, needs 2 SDRs");
        print_option("--replay <FILEPATH>", "Run a replay test of recorded IQ-samples, without SDR "
                                            "hardware, filepath to recording");
        print_option("--record", "Record raw IQ-samples and save in file (default output directory "
                                 "is tests/recordings/--label)");
        print_option("--payload-size", "Payload size of each packet (default: 32 bytes)");
        print_option("--tx-serial <SERIAL>", "Specify the serial number of the TX (or base station "
                                             "if mu mode) SDR (default: 3199E7)");
        print_option(
            "--rx-serial <SERIAL>",
            "Specify the serial number of the RX (or user if mu mode) SDR (default: 3199F0)");
        print_option("--tx-channels <NUMBER> ", "Number of TX channels, 1 channel = TX/RX A and 2 "
                                                "channels = TX/RX A & TX/RX B (default: 2)");
        print_option(
            "--rx-channels <NUMBER>",
            "Number of RX channels, 1 channel = RX2 A and 2 channels = RX2 A & RX2 B (default: 2)");
        print_option("--label <TEXT>", "Experiment name stored in every CSV row");
        print_option("--input <FILEPATH or NUMBER>",
                     "The filepath to the input file to transmit (.txt or .jpeg/.jpg) or the "
                     "number of packets sent from a synthetic counter as data");
        print_option("--output <FILEPATH>", "Output directory (default: tests/outlog)");
        print_option("--no-tx-rrc", "Bypass the software TX RRC filter");
        print_option("--no-rx-rrc", "Bypass the software RX RRC filter");
        print_option("--taps <NUMBER>", "Odd number of taps for software TX/RX RRC filters (default: " +
                              std::to_string(TAPS) + ")");
        print_option("--cache-rrc", "Cache RRC coefficients instead of recalculating them");
        print_option("--fpga <filepath>", "Load this FPGA image instead of UHD's default");
        break;
    }

    std::cout << '\n';
}

inline bool parse_arguments(int argc, char** argv, TestConfig& options, Node node) {
    if (argc < 2) {
        std::cerr << "Error: arguments missing" << std::endl;
        print_options(node);
        return false;
    }

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];

        if (arg == "--loopback") {
            options.mode = "loopback";
        } else if (arg == "--loopback-noise") {
            options.mode = "loopback-noise";
        } else if (arg == "--mu") {
            options.mu = true;
        } else if (arg == "--replay" && i + 1 < argc) {
            options.replay_file = argv[++i];
        } else if (arg == "--record") {
            options.record = true;
        } else if (arg == "--payload-size" && i + 1 < argc) {
            options.payload_size = static_cast<size_t>(std::stoull(argv[++i]));
        } else if (arg == "--tx-serial" && i + 1 < argc) {
            options.tx_serial = argv[++i];
        } else if (arg == "--tx-channels" && i + 1 < argc) {
            options.tx_channels = static_cast<size_t>(std::stoull(argv[++i]));
        } else if (arg == "--rx-serial" && i + 1 < argc) {
            options.rx_serial = argv[++i];
        } else if (arg == "--rx-channels" && i + 1 < argc) {
            options.rx_channels = static_cast<size_t>(std::stoull(argv[++i]));
        } else if (arg == "--label" && i + 1 < argc) {
            options.label = argv[++i];
        } else if (arg == "--input" && i + 1 < argc) {
            while (i + 1 < argc && argv[i + 1][0] != '-') {
                std::string input = argv[++i];

                bool is_number =
                    !input.empty() && std::all_of(input.begin(), input.end(),
                                                  [](unsigned char c) { return std::isdigit(c); });

                UserInput user_input;

                if (is_number) {
                    user_input.num_packets = std::stoull(input);

                    if (user_input.num_packets == 0) {
                        std::cerr << "Number of packets must be greater than zero\n";
                        return false;
                    }
                } else {
                    const std::string extension = std::filesystem::path(input).extension().string();

                    if (extension != ".txt" && extension != ".jpeg" && extension != ".jpg") {
                        std::cerr << "Unsupported input file format\n";
                        return false;
                    }

                    if (!std::filesystem::exists(input) ||
                        !std::filesystem::is_regular_file(input)) {
                        std::cerr << "Input file does not exist: " << input << '\n';
                        return false;
                    }

                    user_input.is_file = true;
                    user_input.filename = input;
                }

                options.inputs.push_back(user_input);
            }
        } else if (arg == "--output" && i + 1 < argc) {
            options.out_dir = argv[++i];
        } else if (arg == "--no-tx-rrc") {
            options.tx_filter_mode = TxFilterMode::Bypass;
        } else if (arg == "--no-rx-rrc") {
            options.rx_filter_mode = RxFilterMode::Bypass;
        } else if (arg == "--taps" && i + 1 < argc && node == Node::TXRX) {
            const std::string value = argv[++i];
            try {
                std::size_t parsed = 0;
                const int taps = std::stoi(value, &parsed);
                if (parsed != value.size() || taps <= 0 || taps % 2 == 0) {
                    std::cerr << "--taps must be a positive odd integer\n";
                    return false;
                }
                options.taps = taps;
            } catch (const std::exception&) {
                std::cerr << "--taps must be a positive odd integer\n";
                return false;
            }
        } else if (arg == "--cache-rrc" && node == Node::TXRX) {
            options.cache_rrc_taps = true;
        } else if (arg == "--no-fec" && node == Node::TXRX) {
            options.fec_enabled = false;
        } else if (arg == "--random-payload" && node == Node::TXRX) {
            options.random_payload = true;
        } else if (arg == "--seed" && i + 1 < argc && node == Node::TXRX) {
            try {
                const auto seed = std::stoull(argv[++i]);
                if (seed > std::numeric_limits<uint32_t>::max()) {
                    throw std::out_of_range("seed out of range");
                }
                options.loopback_seed = static_cast<uint32_t>(seed);
            } catch (const std::exception&) {
                std::cerr << "--seed must be an integer from 0 to "
                          << std::numeric_limits<uint32_t>::max() << '\n';
                return false;
            }
        } else if (arg == "--awgn-db" && i + 1 < argc && node == Node::TXRX) {
            const std::string value = argv[++i];
            try {
                std::size_t parsed = 0;
                const double snr_db = std::stod(value, &parsed);
                if (parsed != value.size() || !std::isfinite(snr_db))
                    throw std::invalid_argument("SNR must be finite");
                options.loopback_awgn_snr_db = snr_db;
            } catch (const std::exception&) {
                std::cerr << "--awgn-db must be a finite number\n";
                return false;
            }
        } else if (arg == "--isi-delay" && i + 1 < argc && node == Node::TXRX) {
            const std::string value = argv[++i];
            try {
                std::size_t parsed = 0;
                const auto delay = std::stoull(value, &parsed);
                if (parsed != value.size() || value.empty() || value.front() == '-' || delay == 0 ||
                    delay > std::numeric_limits<std::size_t>::max()) {
                    std::cerr << "--isi-delay must be a positive sample count\n";
                    return false;
                }
                options.loopback_isi_delay = static_cast<std::size_t>(delay);
            } catch (const std::exception&) {
                std::cerr << "--isi-delay must be a positive sample count\n";
                return false;
            }
        } else if (arg == "--isi-gain" && i + 1 < argc && node == Node::TXRX) {
            const std::string value = argv[++i];
            try {
                std::size_t parsed = 0;
                const double gain = std::stod(value, &parsed);
                if (parsed != value.size() || !std::isfinite(gain) || gain < 0.0 || gain > 1.0)
                    throw std::invalid_argument("echo gain must be between zero and one");
                options.loopback_isi_gain = gain;
                options.loopback_isi_gain_set = true;
            } catch (const std::exception&) {
                std::cerr << "--isi-gain must be between zero and one\n";
                return false;
            }
        } else if (arg == "--fpga" && i + 1 < argc) {
            options.fpga_path = argv[++i];
        } else {
            std::cerr << "Unknown or incomplete argument: " << arg << '\n';
            print_options(node);
            return false;
        }
    }

    const std::size_t expected_inputs = options.mu ? 2 : 1;

    if (options.inputs.size() != expected_inputs && options.replay_file.empty()) {
        std::cerr << (options.mu ? "MU mode requires exactly two inputs\n"
                                 : "Non-MU mode requires exactly one input\n");
        return false;
    }

    if (options.mu) {
        if (options.tx_channels != 2 || options.rx_channels != 2) {
            std::cout << "For MU mode, both Base station (TX) and User (RX) must havve 2 channels "
                         "each, overriding user input"
                      << std::endl;
            options.tx_channels = 2;
            options.rx_channels = 2;
        }
    }

    if (options.mode != "loopback" && options.mode != "loopback-noise" &&
        options.replay_file.empty()) {
        if (options.tx_serial == options.rx_serial) {
            options.single_sdr = true;
        }

        options.mode = options.tx_channels == 1 ? (options.rx_channels == 1 ? "siso" : "simo")
                                                : (options.rx_channels == 1 ? "miso" : "mimo");
    }

    const bool loopback_impairments = options.loopback_awgn_snr_db.has_value() ||
                                      options.loopback_isi_delay > 0 ||
                                      options.loopback_isi_gain_set;
    if (loopback_impairments && options.mode != "loopback" &&
        options.mode != "loopback-noise") {
        std::cerr << "AWGN and ISI options require --loopback or --loopback-noise\n";
        return false;
    }
    if (options.loopback_isi_gain_set && options.loopback_isi_delay == 0) {
        std::cerr << "--isi-gain requires --isi-delay\n";
        return false;
    }

    if (options.record) {
        options.out_dir = "tests/recordings/" + options.label;
    }

    options.run_id = std::to_string(std::time(nullptr));

    return true;
}

inline double capture_time(TestConfig& config) {
    FecCodec fec;
    const std::size_t packet_bits =
        config.fec_enabled
            ? PREAMBLE_SIZE + fec.encoded_size(HEADER_SIZE) +
                  fec.encoded_size(config.payload_size * 8 + CHECKSUM_SIZE)
            : MIN_PACKET_SIZE + config.payload_size * 8;
    const double per_packet_s = (config.LEAD_IN + config.TAIL) / double(SAMPLE_FREQ) +
                                packet_bits / double(SYMBOL_RATE) +
                                TX_DELAY_MS / 1000.0;
    const auto most_packets =
        config.mu ? std::max(config.inputs[0].num_packets, config.inputs[1].num_packets)
                  : config.inputs[0].num_packets;
    std::cout << "Capture time: " << most_packets * per_packet_s * 2.0 + 2.0 << " s" << std::endl;
    return most_packets * per_packet_s * 2.0 + 2.0; // margin
}