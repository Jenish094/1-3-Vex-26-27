from pathlib import Path

import matplotlib.pyplot as plt
import pandas as pd


ROOT = Path(__file__).resolve().parent
REQUIRED_COLUMNS = {
    "time_ms",
    "subsystem",
    "target",
    "actual",
    "error",
    "voltage_mv",
}


def response_metrics(step: pd.DataFrame) -> tuple[float | None, float, float]:
    target = float(step["target"].iloc[0])
    initial = float(step["actual"].iloc[0])
    direction = 1.0 if target >= initial else -1.0
    change = abs(target - initial)

    rise_time = None
    if change > 0:
        start_level = initial + direction * change * 0.1
        end_level = initial + direction * change * 0.9
        crossed_start = step.loc[
            direction * (step["actual"] - start_level) >= 0, "time_ms"
        ]
        crossed_end = step.loc[
            direction * (step["actual"] - end_level) >= 0, "time_ms"
        ]
        if not crossed_start.empty and not crossed_end.empty:
            rise_time = float(crossed_end.iloc[0] - crossed_start.iloc[0])

    peak = float(step["actual"].max() if direction > 0 else step["actual"].min())
    overshoot = max(0.0, direction * (peak - target)) / change * 100 if change else 0.0
    steady_samples = max(1, len(step) // 10)
    steady_actual = float(step["actual"].tail(steady_samples).mean())
    steady_error = target - steady_actual
    return rise_time, overshoot, steady_error


def metric_text(data: pd.DataFrame) -> str:
    annotations = []
    active_steps = data[~data["subsystem"].str.endswith("_pause")]
    for (subsystem, _target), step in active_steps.groupby(
        ["subsystem", "target"], sort=False
    ):
        rise_time, overshoot, steady_error = response_metrics(step)
        rise_label = "N/A" if rise_time is None else f"{rise_time:.0f} ms"
        annotations.append(
            f"{subsystem}: Rise Time {rise_label}, Overshoot {overshoot:.1f}%, "
            f"Steady-State Error {steady_error:.2f}"
        )
    return "\n".join(annotations)


def plot_csv(csv_name: str, output_name: str, title: str) -> None:
    csv_path = ROOT / csv_name
    data = pd.read_csv(csv_path)
    missing = REQUIRED_COLUMNS.difference(data.columns)
    if missing:
        raise ValueError(f"{csv_path} is missing columns: {', '.join(sorted(missing))}")
    if data.empty:
        raise ValueError(f"{csv_path} contains no samples")

    data = data.copy()
    data["time_s"] = data["time_ms"] / 1000.0
    figure, (position_axis, voltage_axis) = plt.subplots(
        2, 1, figsize=(12, 8), sharex=True, constrained_layout=True
    )

    heading_axis = None
    for subsystem, step in data.groupby("subsystem", sort=False):
        axis = position_axis
        if subsystem.startswith("turn"):
            if heading_axis is None:
                heading_axis = position_axis.twinx()
            axis = heading_axis
        axis.plot(
            step["time_s"], step["target"], linestyle="--", label=f"{subsystem} target"
        )
        axis.plot(step["time_s"], step["actual"], label=f"{subsystem} actual")

    position_axis.set_title(title)
    position_axis.set_ylabel("Distance (in)" if heading_axis is not None else "Position (deg)")
    position_axis.grid(True, alpha=0.3)
    if heading_axis is None:
        position_axis.legend(loc="best")
    else:
        heading_axis.set_ylabel("Heading (deg)")
        axes = [position_axis, heading_axis]
        lines = [line for axis in axes for line in axis.get_lines()]
        position_axis.legend(lines, [line.get_label() for line in lines], loc="best")
    position_axis.text(
        0.99,
        0.98,
        metric_text(data),
        transform=position_axis.transAxes,
        ha="right",
        va="top",
        fontsize=8,
        bbox={"boxstyle": "round", "facecolor": "white", "alpha": 0.85},
    )

    error_axis = voltage_axis.twinx()
    voltage_line, = voltage_axis.plot(
        data["time_s"], data["voltage_mv"], color="tab:purple", label="Voltage"
    )
    error_line, = error_axis.plot(
        data["time_s"], data["error"], color="tab:orange", label="Error"
    )
    voltage_axis.set_ylabel("Voltage (mV)")
    error_axis.set_ylabel("Error (position units)")
    voltage_axis.set_xlabel("Time (s)")
    voltage_axis.grid(True, alpha=0.3)
    voltage_axis.legend(
        [voltage_line, error_line], [voltage_line.get_label(), error_line.get_label()]
    )

    figure.savefig(ROOT / output_name, dpi=300)
    plt.close(figure)


def main() -> None:
    plot_csv("cascade.csv", "cascade_plot.png", "Cascade PID Step Response")
    plot_csv("chainbar.csv", "chainbar_plot.png", "Chainbar PID Step Response")
    plot_csv("dt.csv", "dt_plot.png", "Drivetrain PID Step Response")


if __name__ == "__main__":
    main()
