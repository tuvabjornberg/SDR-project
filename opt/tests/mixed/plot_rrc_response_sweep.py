import argparse
from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd


def main():
    parser = argparse.ArgumentParser(
        description="Plot RRC frequency-response and compute-cost sweeps."
    )
    parser.add_argument("response_csv", help="response.csv from rrc_response_sweep")
    parser.add_argument("metrics_csv", help="metrics.csv from rrc_response_sweep")
    parser.add_argument("--output-dir", help="plot destination (defaults beside the input CSVs)")
    args = parser.parse_args()

    response = pd.read_csv(args.response_csv)
    metrics = pd.read_csv(args.metrics_csv).sort_values("tap_count")
    required_response = {
        "tap_count", "frequency_hz", "rrc_db", "tx_rx_db", "ideal_rrc_db", "ideal_tx_rx_db"
    }
    required_metrics = {
        "tap_count", "passband_ripple_db", "stopband_attenuation_db",
        "cascade_passband_ripple_db", "cascade_stopband_attenuation_db",
        "peak_symbol_isi_db", "filter_ns_per_sample"
    }
    missing_response = required_response.difference(response.columns)
    missing_metrics = required_metrics.difference(metrics.columns)
    if missing_response or missing_metrics:
        missing = sorted(missing_response | missing_metrics)
        raise SystemExit("Missing CSV columns: " + ", ".join(missing))

    output_dir = Path(args.output_dir) if args.output_dir else Path(args.metrics_csv).parent
    output_dir.mkdir(parents=True, exist_ok=True)

    figure, axes = plt.subplots(1, 2, figsize=(14, 5), sharex=True)
    ideal_drawn = False
    for tap_count, group in response.groupby("tap_count"):
        group = group.sort_values("frequency_hz")
        frequency_khz = group["frequency_hz"] / 1e3
        axes[0].plot(frequency_khz, group["rrc_db"], label=f"{tap_count} taps")
        axes[1].plot(frequency_khz, group["tx_rx_db"], label=f"{tap_count} taps")
        if not ideal_drawn:
            axes[0].plot(frequency_khz, group["ideal_rrc_db"], "k--", label="Ideal RRC")
            axes[1].plot(frequency_khz, group["ideal_tx_rx_db"], "k--",
                         label="Ideal raised cosine")
            ideal_drawn = True

    for axis, title in zip(axes, ["Single RRC filter", "TX/RX matched-filter cascade"]):
        axis.set_title(title)
        axis.set_xlabel("Frequency (kHz)")
        axis.set_ylabel("Magnitude (dB)")
        axis.set_ylim(-100, 4)
        axis.grid(True, alpha=0.3)
        axis.legend()
    figure.tight_layout()
    response_plot = output_dir / "rrc_sweep_response.png"
    figure.savefig(response_plot, dpi=200, bbox_inches="tight")

    figure, axes = plt.subplots(2, 2, figsize=(12, 8))
    metrics = metrics.sort_values("tap_count")
    axes[0, 0].plot(metrics.tap_count, metrics.filter_ns_per_sample, marker="o")
    axes[0, 0].set_ylabel("Median filter time (ns/input sample)")
    axes[0, 1].plot(metrics.tap_count, metrics.passband_ripple_db, marker="o",
                    label="Single filter")
    axes[0, 1].plot(metrics.tap_count, metrics.cascade_passband_ripple_db, marker="o",
                    label="TX/RX cascade")
    axes[0, 1].set_ylabel("Passband ripple (dB)")
    axes[0, 1].legend()
    axes[1, 0].plot(metrics.tap_count, metrics.stopband_attenuation_db, marker="o",
                    label="Single filter")
    axes[1, 0].plot(metrics.tap_count, metrics.cascade_stopband_attenuation_db, marker="o",
                    label="TX/RX cascade")
    axes[1, 0].set_ylabel("Stopband attenuation (dB; higher is better)")
    axes[1, 0].legend()
    axes[1, 1].plot(metrics.tap_count, metrics.peak_symbol_isi_db, marker="o")
    axes[1, 1].set_ylabel("Peak symbol-spaced ISI (dB; lower is better)")

    for axis in axes.flat:
        axis.set_xlabel("RRC tap count")
        axis.grid(True, alpha=0.3)
    figure.tight_layout()
    metrics_plot = output_dir / "rrc_sweep_metrics.png"
    figure.savefig(metrics_plot, dpi=200, bbox_inches="tight")

    print(metrics.to_string(index=False))
    print(f"Saved plots: {response_plot} and {metrics_plot}")
    plt.show()


if __name__ == "__main__":
    main()
