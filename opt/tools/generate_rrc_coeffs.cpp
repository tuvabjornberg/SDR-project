#include "common/config.h"
#include "phy/filter.h"

#include <algorithm>
#include <cstdint>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>

int main(int argc, char* argv[]) {
    if (argc > 3) {
        std::cerr << "Usage: rrc_coeffs [odd-tap-count [output.csv]]\n";
        return 2;
    }

    int tap_count = static_cast<int>(FILTER_SPAN * SAMPLES_PER_SYMBOL + 1);
    if (argc >= 2) {
        try {
            std::size_t parsed_chars = 0;
            const auto parsed_count = std::stoul(argv[1], &parsed_chars);
            if (parsed_chars != std::string(argv[1]).size() || parsed_count == 0 ||
                parsed_count % 2 == 0 || parsed_count > static_cast<unsigned long>(std::numeric_limits<int>::max())) {
                throw std::invalid_argument("tap count must be a positive odd integer");
            }
            tap_count = static_cast<int>(parsed_count);
        } catch (const std::exception&) {
            std::cerr << "Tap count must be a positive odd integer.\n"
                      << "Usage: rrc_coeffs [odd-tap-count [output.csv]]\n";
            return 2;
        }
    }

    const std::string output_path = argc == 3 ? argv[2]
                                  : argc == 2 ? "rrc_coefficients_" + std::to_string(tap_count) + "tap.csv"
                                              : "rrc_coefficients.csv";
    std::ofstream output(output_path);
    if (!output) {
        std::cerr << "Could not open output file: " << output_path << '\n';
        return 1;
    }

    RRCFilter filter;
    const auto coefficients = filter.root_raised_cosine(
        GAIN, SAMPLE_FREQ, SYMBOL_RATE, ROLL_OFF_FACTOR, tap_count);

    output << "index,float,q1_15\n" << std::setprecision(std::numeric_limits<float>::max_digits10);
    for (std::size_t index = 0; index < coefficients.size(); ++index) {
        const auto q1_15 = std::clamp(std::lround(coefficients[index] * 32768.0f),
                                      static_cast<long>(std::numeric_limits<std::int16_t>::min()),
                                      static_cast<long>(std::numeric_limits<std::int16_t>::max()));
        output << index << ',' << coefficients[index] << ',' << q1_15 << '\n';
    }

    if (!output) {
        std::cerr << "Failed while writing output file: " << output_path << '\n';
        return 1;
    }

    std::cout << "Wrote " << coefficients.size() << " RRC taps to " << output_path << '\n';
    return 0;
}