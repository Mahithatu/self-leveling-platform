import pandas as pd
import matplotlib.pyplot as plt
import csv

def load_data(filename):
    df = pd.read_csv(
        filename,
        quoting=csv.QUOTE_NONE,
        encoding="utf-8-sig"
    )

    df.columns = df.columns.str.strip('" ')

    for col in df.columns:
        df[col] = pd.to_numeric(
            df[col].astype(str).str.strip('" '),
            errors="coerce"
        )

    df = df.dropna(subset=["Time", "Tilt"]).copy()

    # Convert milliseconds to seconds
    df["Time"] = (df["Time"] - df["Time"].iloc[0]) / 1000

    return df


pid = load_data("../experiments/pid_controller.csv")
pi = load_data("../experiments/pi_controller.csv")
i = load_data("../experiments/i_controller.csv")

plt.figure(figsize=(12, 6))

plt.plot(pid["Time"], pid["Tilt"],
         label="PID (Kp=0.2, Ki=1, Kd=0.1)",
         linewidth=1.8)

plt.plot(pi["Time"], pi["Tilt"],
         label="PI (Kp=0.2, Ki=1, Kd=0)",
         linewidth=1.8)

plt.plot(i["Time"], i["Tilt"],
         label="I (Kp=0, Ki=1, Kd=0)",
         linewidth=1.8)

# Target equilibrium
plt.axhline(y=0, linestyle="--", color="black",
            linewidth=1, label="Target equilibrium")

# Acceptable tolerance band
plt.axhspan(-1, 1, color="gray", alpha=0.12,
            label="±1° tolerance")

plt.xlabel("Time (seconds)")
plt.ylabel("Platform tilt (degrees)")
plt.title("Comparative Analysis of I, PI and PID Controllers")

plt.legend()
plt.grid(True, alpha=0.25)
plt.tight_layout()

# High-resolution image for GitHub and Medium
plt.savefig("../controller_comparison.png",
            dpi=300, bbox_inches="tight")

plt.show()