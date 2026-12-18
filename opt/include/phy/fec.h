#include <cstddef>
#include <cstdint>
#include <vector>

struct FecDecodeDiagnostics {
    std::vector<uint8_t> decoded;
    double path_metric = 0.0;
    std::size_t sign_flip_estimate = 0;
    std::size_t longest_unreliable_run = 0;
    double mean_soft_magnitude = 0.0;
    double soft_rms = 0.0;
    double low_confidence_threshold = 0.0;
};

class FecCodec {
    public:
        std::size_t encoded_size(std::size_t information_bit_count) const;
        std::vector<uint8_t> encode(const std::vector<uint8_t>& bits) const;

        std::vector<uint8_t> interleave(const std::vector<uint8_t>& bits) const;
        std::vector<uint8_t> deinterleave(const std::vector<uint8_t>& bits) const;
        std::vector<float> deinterleave_soft(const std::vector<float>& soft_bits) const;
        std::vector<float> normalize_soft(const std::vector<float>& soft_bits) const;

        std::vector<uint8_t> decode_soft(const std::vector<float>& soft_bits,
                                         std::size_t information_bit_count) const;

        FecDecodeDiagnostics decode_soft_detailed(
            const std::vector<float>& soft_bits,
            std::size_t information_bit_count) const;
};