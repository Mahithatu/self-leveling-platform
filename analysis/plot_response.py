import pandas as pd
import matplotlib.pyplot as plt


def load_data(filename):
    df = pd.read_csv(
        filename,
        header=None,
        encoding="utf-8-sig"
    )[0].str.split(",", expand=True)

    df = df.iloc[1:].apply(
        pd.to_numeric, errors="coerce"
    ).dropna()

    df.columns = [
        "Time",
        "Tilt",
        "AngularVelocity",
        "ServoPosition"
    ]

    # Identify maximum absolute tilt
    peak_idx = df["Tilt"].abs().idxmax()
    peak_time = df.loc[peak_idx, "Time"]

    # Align peak disturbance at t = 0
    df["AlignedTime"] = (
        df["Time"] - peak_time
    ) / 1000

    return df


controllers = {
    "I": "../experiments/i_controller.csv",
    "PI": "../experiments/pi_controller.csv",
    "PID": "../experiments/pid_controller.csv"
}

plt.figure(figsize=(10, 6))

for label, filename in controllers.items():
    df = load_data(filename)

    peak = df.loc[
        df["Tilt"].abs().idxmax(), "Tilt"
    ]

    plt.plot(
        df["AlignedTime"],
        df["Tilt"],
        label=f"{label} (peak {peak:.1f}°)",
        linewidth=2
    )

plt.axhspan(
    -1, 1,
    color="gray",
    alpha=0.15,
    label="±1° tolerance"
)

plt.axvline(0, linestyle="--", color="gray")
plt.axhline(0, color="gray", linewidth=0.8)

plt.xlim(left=-1)

plt.xlabel("Time relative to peak disturbance (s)")
plt.ylabel("Platform tilt (degrees)")
plt.title("ZeroTilt: Controller Response Comparison")

plt.legend()
plt.grid(alpha=0.2)
plt.tight_layout()

plt.savefig(
    "controller_comparison.png",
    dpi=300,
    bbox_inches="tight"
)

plt.show()
