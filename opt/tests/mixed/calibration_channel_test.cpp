
#include <array>
#include <cmath>
#include <complex>
#include <cstdint>
#include <iomanip>
#include <iostream>
#include <limits>
#include <random>
#include <stdexcept>
#include <string>
#include <vector>


using cd = std::complex<double>;
using Matrix = std::array<std::array<cd, 2>, 2>; 
constexpr double PI = 3.1415926535897932384626433832795;
constexpr double FS = 2'000'000.0;
constexpr int REPEATS = 20;
constexpr std::size_t SLOT_LEN = 50'000; 


struct Observation {
    int tx;
    std::size_t offset;
    double estimated_cfo_hz;
    std::array<cd, 2> g;
};
struct Scenario {
    std::string name;
    double actual_cfo_hz = 0;
    double cfo_bias_hz = 0;
    double phase_jitter_rad = 0;
    double noise_std = 0;
    bool channel_changed = false;
    bool near_singular = false;
};


Matrix true_channel() {
    return {{{cd{1.0, 0.3}, cd{0.35, -0.2}},
             {cd{0.25, 0.15}, cd{0.8, 0.4}}}};
}
Matrix difficult_channel() {
    return {{{cd{1, 0}, cd{0.98, 0.01}},
             {cd{0.5, 0}, cd{0.49, 0.005}}}};
}
Matrix changed_channel(Matrix h) {
    h[0][1] *= std::polar(1.25, 0.4);
    h[1][0] *= std::polar(0.8, -0.3);
    return h;
}


// Copy of the essential phase-averaging rule from the supplied estimate_H().
Matrix estimate_absolute(const std::vector<Observation>& observations) {
    Matrix sum{};
    std::array<int, 2> counts{};
    for (const auto& o : observations) {
        const cd rotation = std::polar(1.0, -2 * PI * o.estimated_cfo_hz *
                                              static_cast<double>(o.offset) / FS);
        for (int rx = 0; rx < 2; ++rx) sum[rx][o.tx] += o.g[rx] * rotation;
        ++counts[o.tx];
    }
    for (int tx = 0; tx < 2; ++tx) {
        if (!counts[tx]) throw std::runtime_error("Missing calibration column");
        for (int rx = 0; rx < 2; ++rx) sum[rx][tx] /= counts[tx];
    }
    return sum;
}


// Relative spatial signatures; a separate arbitrary complex scale per column
// does not affect ideal ZF cross-stream leakage, but affects output amplitude.
Matrix estimate_relative(const std::vector<Observation>& observations) {
    std::array<cd, 2> ratios{};
    std::array<int, 2> counts{};
    for (const auto& o : observations) {
        if (std::abs(o.g[0]) < 1e-10) continue;
        ratios[o.tx] += o.g[1] / o.g[0];
        ++counts[o.tx];
    }
    Matrix h{};
    for (int tx = 0; tx < 2; ++tx) {
        if (!counts[tx]) throw std::runtime_error("Missing spatial ratio");
        h[0][tx] = 1.0;
        h[1][tx] = ratios[tx] / static_cast<double>(counts[tx]);
    }
    return h;
}


cd determinant(const Matrix& h) { return h[0][0]*h[1][1] - h[0][1]*h[1][0]; }
Matrix inverse(const Matrix& h) {
    cd d = determinant(h);
    if (std::abs(d) < 1e-12) throw std::runtime_error("Singular estimated H");
    return {{{h[1][1]/d, -h[0][1]/d}, {-h[1][0]/d, h[0][0]/d}}};
}
Matrix multiply(const Matrix& a, const Matrix& b) {
    Matrix out{};
    for (int r=0; r<2; ++r)
        for (int c=0; c<2; ++c)
            for (int k=0; k<2; ++k) out[r][c] += a[r][k]*b[k][c];
    return out;
}
double frobenius(const Matrix& h) {
    double s=0;
    for (const auto& row : h) for (cd z : row) s += std::norm(z);
    return std::sqrt(s);
}
double relative_matrix_error(const Matrix& estimate, const Matrix& truth) {
    Matrix diff{};
    for (int r=0;r<2;++r) for (int c=0;c<2;++c)
        diff[r][c]=estimate[r][c]-truth[r][c];
    return frobenius(diff)/frobenius(truth);
}
double spatial_ratio_error(const Matrix& estimate, const Matrix& truth) {
    double sum=0;
    for (int tx=0;tx<2;++tx) {
        cd actual=truth[1][tx]/truth[0][tx];
        cd measured=estimate[1][tx]/estimate[0][tx];
        sum += std::norm(measured-actual)/std::norm(actual);
    }
    return std::sqrt(sum/2);
}
// True 2-norm condition number from eigenvalues of H^H H (2x2).
double condition_number(const Matrix& h) {
    double tr=std::pow(frobenius(h),2);
    double det2=std::norm(determinant(h));
    double disc=std::sqrt(std::max(0.0, tr*tr-4*det2));
    double largest=(tr+disc)/2;
    double smallest=det2/largest;
    return smallest > 0 ? std::sqrt(largest/smallest) : std::numeric_limits<double>::infinity();
}
// After estimated ZF, desired and undesired stream coefficients are columns
// of W*H_true. Leakage is normalized to desired coefficient power.
double leakage_db(const Matrix& estimate, const Matrix& actual, int stream) {
    Matrix effective;
    try { effective=multiply(inverse(estimate),actual); }
    catch (const std::runtime_error&) { return std::numeric_limits<double>::infinity(); }
    double desired=std::norm(effective[stream][stream]);
    double interference=std::norm(effective[stream][1-stream]);
    return 10*std::log10((interference+1e-20)/(desired+1e-20));
}
std::vector<Observation> generate(const Scenario& s, const Matrix& h, uint32_t seed) {
    std::mt19937 rng(seed);
    std::normal_distribution<double> jitter(0, s.phase_jitter_rad);
    std::normal_distribution<double> noise(0, s.noise_std);
    std::vector<Observation> observations;
    for (int repeat=0; repeat<REPEATS; ++repeat) {
        for (int tx=0;tx<2;++tx) {
            std::size_t slot=static_cast<std::size_t>(2*repeat+tx);
            std::size_t offset=1000+slot*SLOT_LEN;
            double phase=2*PI*s.actual_cfo_hz*static_cast<double>(offset)/FS+jitter(rng);
            cd common=std::polar(1.0,phase);
            Observation o{tx,offset,s.actual_cfo_hz+s.cfo_bias_hz,{}};
            for (int rx=0;rx<2;++rx)
                o.g[rx]=h[rx][tx]*common+cd{noise(rng),noise(rng)};
            observations.push_back(o);
        }
    }
    return observations;
}


struct Result { double abs_error, abs_ratio_error, rel_ratio_error, abs_leak0, abs_leak1, rel_leak0, rel_leak1; };
Result evaluate(const std::vector<Observation>& observations, const Matrix& truth,
                const Matrix& data_channel) {
    auto a=estimate_absolute(observations);
    auto r=estimate_relative(observations);
    return {relative_matrix_error(a,truth),spatial_ratio_error(a,truth),
            spatial_ratio_error(r,truth),leakage_db(a,data_channel,0),
            leakage_db(a,data_channel,1),leakage_db(r,data_channel,0),
            leakage_db(r,data_channel,1)};
}
void show(const Scenario& s, const Result& v, const Matrix& h) {
    std::cout << "\n" << s.name << " | true H condition number: " << condition_number(h) << '\n';
    std::cout << "  Absolute: matrix error " << v.abs_error
              << ", ratio error " << v.abs_ratio_error
              << ", leakage TX0/TX1 " << v.abs_leak0 << "/" << v.abs_leak1 << " dB\n";
    std::cout << "  Relative: ratio error " << v.rel_ratio_error
              << ", leakage TX0/TX1 " << v.rel_leak0 << "/" << v.rel_leak1 << " dB\n";
}
int main() {
    try {
        std::cout << std::fixed << std::setprecision(4);
        const std::vector<Scenario> scenarios = {
            {"No CFO, noiseless"},
            {"Constant CFO, exact estimate",100.0},
            {"CFO estimate biased by +2 Hz",100.0,2.0},
            {"CFO estimate biased by +20 Hz",100.0,20.0},
            {"Random common phase per burst",0,0,1.0},
            {"Independent observation noise",100,0,0,0.03},
            {"Changed channel during data",100,0,0,0.01,true},
            {"Nearly singular channel",0,0,0,0.002,false,true}
        };
        int failures=0;
        for (std::size_t i=0;i<scenarios.size();++i) {
            const auto& s=scenarios[i];
            Matrix h=s.near_singular ? difficult_channel() : true_channel();
            auto obs=generate(s,h,0x1234U+static_cast<uint32_t>(i));
            Matrix data=s.channel_changed ? changed_channel(h) : h;
            Result v=evaluate(obs,h,data);
            show(s,v,h);
            if (!std::isfinite(v.rel_ratio_error) || !std::isfinite(v.abs_ratio_error)) ++failures;
            if (i==0 && (v.abs_error>1e-9 || v.rel_ratio_error>1e-9 ||
                         v.abs_leak0>-100 || v.rel_leak0>-100)) ++failures;
            if (i==2 && !(v.abs_error > 0.1 && v.rel_ratio_error < 1e-9)) ++failures;
            if (i==4 && !(v.abs_error > 0.1 && v.rel_ratio_error < 1e-9)) ++failures;
        }
        std::cout << "\n" << (failures==0 ? "PASS" : "FAIL")
                  << ": deterministic synthetic estimator checks (" << failures << " failures)\n";
        std::cout << "NOTE: Synthetic g values are assumed, not generated by your Synchronizer.\n"
                     "A pass demonstrates a possible estimator failure mode, not its occurrence on hardware.\n";
        return failures==0 ? 0 : 1;
    } catch (const std::exception& e) {
        std::cerr << "FAIL: " << e.what() << '\n';
        return 1;
    }
}



