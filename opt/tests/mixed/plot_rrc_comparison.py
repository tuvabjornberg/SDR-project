import argparse

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd

SAMPLE_RATE = 2_000_000
SAMPLES_PER_SYMBOL = 8
SOFTWARE_TX_TAPS = 65
FPGA_TX_TAPS = 49


def read_samples(data, column):
    return data[column].dropna().to_numpy(dtype=float)


def plot_spectrum(axis, samples, label):
    samples = np.asarray(samples, dtype=float)
    samples = samples - np.mean(samples)
    window = np.hanning(samples.size)
    fft_size = max(65536, 1 << (samples.size - 1).bit_length())
    spectrum = np.fft.fftshift(np.fft.fft(samples * window, n=fft_size))
    power_db = 20 * np.log10(np.maximum(np.abs(spectrum) / np.max(np.abs(spectrum)), 1e-12))
    frequency = np.fft.fftshift(np.fft.fftfreq(fft_size, 1 / SAMPLE_RATE))
    axis.plot(frequency / 1e3, power_db, label=label)


def plot_eye(axis, samples, group_delay, label):
    samples = np.asarray(samples, dtype=float)
    scale = np.max(np.abs(samples))
    if scale == 0:
        return
    samples = samples / scale
    symbol_count = (samples.size - group_delay) // SAMPLES_PER_SYMBOL
    for symbol in range(8, symbol_count - 1):
        center = group_delay + symbol * SAMPLES_PER_SYMBOL
        start = center - SAMPLES_PER_SYMBOL
        end = center + SAMPLES_PER_SYMBOL + 1
        axis.plot(np.linspace(-1, 1, 2 * SAMPLES_PER_SYMBOL + 1),
                  samples[start:end], color=label, alpha=0.16, linewidth=0.8)


def main():
    parser = argparse.ArgumentParser(description="Plot software and 49-tap RRC comparison data")
    parser.add_argument("csv", nargs="?", default="rrc_comparison.csv")
    args = parser.parse_args()
    data = pd.read_csv(args.csv)

    software_tx = read_samples(data, "software_tx_i")
    fpga_tx = read_samples(data, "fpga_tx_i")
    software_rx = read_samples(data, "software_rx_i")
    fpga_rx = read_samples(data, "fpga_rx_i")

    software_tx_delay = (SOFTWARE_TX_TAPS - 1) // 2
    fpga_tx_delay = (FPGA_TX_TAPS - 1) // 2
    software_rx_delay = SOFTWARE_TX_TAPS - 1
    fpga_rx_delay = FPGA_TX_TAPS - 1

    figure, axes = plt.subplots(2, 2, figsize=(13, 9))

    sample_limit = min(320, len(software_tx), len(fpga_tx))
    axes[0, 0].plot(np.arange(sample_limit) - software_tx_delay,
                    software_tx[:sample_limit], label="C++ TX: 65 taps")
    axes[0, 0].plot(np.arange(sample_limit) - fpga_tx_delay,
                    fpga_tx[:sample_limit], label="FPGA model TX: 49 taps", alpha=0.8)
    axes[0, 0].set_title("TX pulse-shaped samples")
    axes[0, 0].set_xlabel("Sample relative to filter delay")
    axes[0, 0].set_ylabel("I amplitude")
    axes[0, 0].grid(True, alpha=0.3)
    axes[0, 0].legend()

    plot_spectrum(axes[0, 1], software_tx, "C++ TX: 65 taps")
    plot_spectrum(axes[0, 1], fpga_tx, "FPGA model TX: 49 taps")
    axes[0, 1].set_xlim(-500, 500)
    axes[0, 1].set_ylim(-80, 3)
    axes[0, 1].set_title("TX spectrum (normalized)")
    axes[0, 1].set_xlabel("Frequency (kHz)")
    axes[0, 1].set_ylabel("Relative magnitude (dB)")
    axes[0, 1].grid(True, alpha=0.3)
    axes[0, 1].legend()

    sample_limit = min(480, len(software_rx), len(fpga_rx))
    axes[1, 0].plot(np.arange(sample_limit) - software_rx_delay,
                    software_rx[:sample_limit], label="C++ TX+RX: 65 + 65 taps")
    axes[1, 0].plot(np.arange(sample_limit) - fpga_rx_delay,
                    fpga_rx[:sample_limit], label="49-tap TX+RX model", alpha=0.8)
    axes[1, 0].set_title("Matched-filter RX output")
    axes[1, 0].set_xlabel("Sample relative to combined filter delay")
    axes[1, 0].set_ylabel("I amplitude")
    axes[1, 0].grid(True, alpha=0.3)
    axes[1, 0].legend()

    plot_eye(axes[1, 1], software_rx, software_rx_delay, "tab:blue")
    plot_eye(axes[1, 1], fpga_rx, fpga_rx_delay, "tab:orange")
    axes[1, 1].set_title("RX eye diagram (blue: C++, orange: 49-tap model)")
    axes[1, 1].set_xlabel("Time (symbols)")
    axes[1, 1].set_ylabel("Normalized I amplitude")
    axes[1, 1].grid(True, alpha=0.3)

    figure.tight_layout()
    plt.show()


if __name__ == "__main__":
    main()