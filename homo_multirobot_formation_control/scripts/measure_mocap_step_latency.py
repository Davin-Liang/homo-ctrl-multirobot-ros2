#!/usr/bin/env python3
"""Run a repeated 0 -> 0.3 -> 0.6 -> 0.3 -> 0 speed profile and measure latency.

Every command publish is timestamped. Latency is measured from the first publish
of a speed change to the first motion-capture sample that crosses 10% / 90% of
the step from the measured pre-change speed to the commanded target speed.
Motion-capture receive time is used, so the value includes motion-capture, DDS
and transport latency.
"""

import argparse
import csv
import json
import math
import time
from datetime import datetime
from pathlib import Path

import numpy as np

DEFAULT_SEQUENCE = "0.0,0.3,0.6,0.3,0.0"
SAMPLE_FIELDS = ("trial", "stage", "stage_value", "elapsed_s", "unix_time",
                 "vx_map", "vy_map", "wz", "response")
COMMAND_FIELDS = ("trial", "stage", "stage_value", "publish_index", "is_edge",
                  "elapsed_s", "unix_time")
LATENCY_FIELDS = ("trial", "stage", "transition", "from_value", "to_value",
                  "measured_baseline", "onset_latency_ms", "reach_latency_ms",
                  "status")
SUMMARY_FIELDS = ("stage", "transition", "metric", "count", "mean_ms", "std_ms",
                  "min_ms", "max_ms", "p50_ms")


def parse_sequence(text):
    values = [float(part) for part in text.replace(",", " ").split()]
    if len(values) < 2:
        raise ValueError("sequence needs at least two speed values")
    if any(value < 0.0 for value in values):
        raise ValueError("sequence supports forward speeds only (non-negative)")
    return values


def first_crossing(times, values, start, end, baseline, target, fraction):
    change = target - baseline
    if abs(change) < 1e-12:
        return None
    for timestamp, value in zip(times, values):
        if timestamp < start:
            continue
        if timestamp > end:
            break
        if (value - baseline) / change >= fraction:
            return float(timestamp)
    return None


def command_edges(commands):
    return {(command["trial"], command["stage"]): command["elapsed_s"]
            for command in commands if command.get("is_edge")}


def analyse_transitions(samples, commands, stages, onset_fraction=0.1,
                        reach_fraction=0.9, baseline_window=0.2):
    edges = command_edges(commands)
    rows = []
    for trial in sorted({sample["trial"] for sample in samples}):
        trial_samples = sorted(
            (sample for sample in samples if sample["trial"] == trial),
            key=lambda sample: sample["elapsed_s"])
        for stage, target in enumerate(stages):
            previous = stages[stage - 1] if stage > 0 else 0.0
            if abs(target - previous) < 1e-9:
                continue
            edge = edges.get((trial, stage))
            if edge is None:
                continue
            part = [sample for sample in trial_samples
                    if sample["stage"] == stage and sample["elapsed_s"] >= edge]
            transition = f"{previous:.2f}->{target:.2f}"
            if not part:
                rows.append({"trial": trial, "stage": stage,
                             "transition": transition, "from_value": previous,
                             "to_value": target, "measured_baseline": None,
                             "onset_latency_ms": None, "reach_latency_ms": None,
                             "status": "no_samples"})
                continue
            before = [sample["response"] for sample in trial_samples
                      if edge - baseline_window <= sample["elapsed_s"] < edge]
            baseline = float(np.median(before)) if before else previous
            times = [sample["elapsed_s"] for sample in part]
            responses = [sample["response"] for sample in part]
            onset = first_crossing(times, responses, edge, times[-1],
                                   baseline, target, onset_fraction)
            reach = first_crossing(times, responses, edge, times[-1],
                                   baseline, target, reach_fraction)
            onset_ms = None if onset is None else (onset - edge) * 1000.0
            reach_ms = None if reach is None else (reach - edge) * 1000.0
            if onset is not None and reach is not None:
                status = "ok"
            elif onset is not None or reach is not None:
                status = "partial"
            else:
                status = "missing"
            rows.append({"trial": trial, "stage": stage,
                         "transition": transition, "from_value": previous,
                         "to_value": target,
                         "measured_baseline": baseline if before else None,
                         "onset_latency_ms": onset_ms,
                         "reach_latency_ms": reach_ms, "status": status})
    return rows


def summarize_latency(rows):
    groups = {}
    for row in rows:
        for metric, field in (("onset", "onset_latency_ms"),
                              ("reach", "reach_latency_ms")):
            value = row.get(field)
            if value is None:
                continue
            groups.setdefault((row["stage"], row["transition"], metric), []).append(value)
    summary = []
    for stage, transition, metric in sorted(groups):
        values = np.asarray(groups[(stage, transition, metric)], dtype=float)
        summary.append({"stage": stage, "transition": transition,
                        "metric": metric, "count": len(values),
                        "mean_ms": float(np.mean(values)),
                        "std_ms": float(np.std(values)),
                        "min_ms": float(np.min(values)),
                        "max_ms": float(np.max(values)),
                        "p50_ms": float(np.median(values))})
    return summary


def _write_csv(path, rows, fields):
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(fields))
        writer.writeheader()
        for row in rows:
            writer.writerow({key: row.get(key) for key in fields})


def write_outputs(output_dir, samples, commands, latency_rows, summary_rows,
                  metadata):
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=True)
    _write_csv(output_dir / "samples.csv", samples, SAMPLE_FIELDS)
    _write_csv(output_dir / "commands.csv", commands, COMMAND_FIELDS)
    _write_csv(output_dir / "latency_trials.csv", latency_rows, LATENCY_FIELDS)
    _write_csv(output_dir / "latency_summary.csv", summary_rows, SUMMARY_FIELDS)
    (output_dir / "metadata.json").write_text(
        json.dumps(metadata, ensure_ascii=False, indent=2), encoding="utf-8")


def _import_pyplot():
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    return plt


def plot_sequence(output_dir, samples, commands, stages):
    if not samples:
        return
    plt = _import_pyplot()
    trials = sorted({sample["trial"] for sample in samples})
    figure, axes = plt.subplots(len(trials), 1, squeeze=False,
                                figsize=(10.0, 2.6 * len(trials)))
    edges_by_trial = {}
    for command in commands:
        if command.get("is_edge"):
            edges_by_trial.setdefault(command["trial"], []).append(
                (command["elapsed_s"], command["stage_value"]))
    for index, trial in enumerate(trials):
        axis = axes[index][0]
        part = sorted((sample for sample in samples if sample["trial"] == trial),
                      key=lambda sample: sample["elapsed_s"])
        if not part:
            continue
        times = [sample["elapsed_s"] for sample in part]
        responses = [sample["response"] for sample in part]
        edges = sorted(edges_by_trial.get(trial, []))
        if edges:
            if times[-1] > edges[-1][0]:
                edges.append((times[-1], edges[-1][1]))
            command_line, = axis.step([edge[0] for edge in edges],
                                      [edge[1] for edge in edges],
                                      where="post", color="tab:blue", label="cmd")
        else:
            command_line = None
        response_line, = axis.plot(times, responses, color="tab:orange",
                                   linewidth=1.0, label="mocap speed")
        edge_line = None
        if edges:
            edge_line = axis.axvline(edges[0][0], color="0.45", linestyle=":",
                                     linewidth=0.8, label="cmd publish")
            for edge, _value in edges[1:]:
                axis.axvline(edge, color="0.45", linestyle=":", linewidth=0.8)
        peak = max([max(responses)] + [value for _time, value in edges] + [0.05])
        axis.set_ylim(0.0, peak * 1.15)
        axis.set_ylabel("speed (m/s)")
        axis.set_xlabel("elapsed within trial (s)")
        axis.set_title(f"Trial {trial} — speed staircase")
        axis.grid(True, alpha=0.3)
        if index == 0:
            handles = [line for line in (command_line, response_line, edge_line)
                       if line is not None]
            axis.legend(handles=handles, loc="upper right", fontsize=8)
    figure.tight_layout()
    figure.savefig(Path(output_dir) / "sequence.png", dpi=150)
    plt.close(figure)


def _transition_list(stages):
    transitions = []
    for stage, target in enumerate(stages):
        previous = stages[stage - 1] if stage > 0 else 0.0
        if abs(target - previous) > 1e-9:
            transitions.append((stage, previous, target))
    return transitions


def plot_step_responses(output_dir, samples, commands, stages, onset_fraction,
                        reach_fraction, window_seconds, baseline_window=0.2):
    if not samples:
        return
    plt = _import_pyplot()
    edges = command_edges(commands)
    transitions = _transition_list(stages)
    if not transitions:
        return
    trials = sorted({sample["trial"] for sample in samples})
    figure, axes = plt.subplots(len(transitions), 1, squeeze=False,
                                figsize=(9.5, 2.9 * len(transitions)))
    for index, (stage, previous, target) in enumerate(transitions):
        axis = axes[index][0]
        baselines = []
        plotted = False
        for trial in trials:
            edge = edges.get((trial, stage))
            if edge is None:
                continue
            before = [sample["response"] for sample in samples
                      if sample["trial"] == trial
                      and edge - baseline_window <= sample["elapsed_s"] < edge]
            if before:
                baselines.append(float(np.median(before)))
            part = sorted((sample for sample in samples
                           if sample["trial"] == trial and sample["stage"] == stage
                           and edge <= sample["elapsed_s"] <= edge + window_seconds),
                          key=lambda sample: sample["elapsed_s"])
            if not part:
                continue
            axis.plot([sample["elapsed_s"] - edge for sample in part],
                      [sample["response"] for sample in part],
                      linewidth=0.9, alpha=0.85, label=f"trial {trial}")
            plotted = True
        if not plotted:
            continue
        baseline = float(np.median(baselines)) if baselines else previous
        axis.axhline(baseline + onset_fraction * (target - baseline),
                     color="tab:green", linestyle="--", linewidth=0.9,
                     label=f"onset ({onset_fraction * 100:.0f}%)")
        axis.axhline(baseline + reach_fraction * (target - baseline),
                     color="tab:red", linestyle="-.", linewidth=0.9,
                     label=f"reach ({reach_fraction * 100:.0f}%)")
        axis.axvline(0.0, color="0.2", linewidth=0.8)
        axis.set_xlim(0.0, window_seconds)
        axis.set_ylim(0.0, max(previous, target) * 1.2 + 0.03)
        axis.set_xlabel("time since command publish (s)")
        axis.set_ylabel("speed (m/s)")
        axis.set_title(f"{previous:.2f} -> {target:.2f} m/s")
        axis.grid(True, alpha=0.3)
        if index == 0:
            axis.legend(loc="lower right", fontsize=7, ncol=2)
    figure.tight_layout()
    figure.savefig(Path(output_dir) / "step_latency.png", dpi=150)
    plt.close(figure)


def plot_latency_summary(output_dir, summary_rows):
    if not summary_rows:
        return
    plt = _import_pyplot()
    keys = sorted({(row["stage"], row["transition"]) for row in summary_rows})
    lookup = {(row["stage"], row["transition"], row["metric"]): row
              for row in summary_rows}
    positions = np.arange(len(keys))
    width = 0.36
    figure, axis = plt.subplots(figsize=(8.0, 4.0))
    for offset, metric, color, label in (
            (-width / 2, "onset", "tab:green", "onset (10%)"),
            (width / 2, "reach", "tab:red", "reach (90%)")):
        heights = []
        errors = []
        for stage, transition in keys:
            row = lookup.get((stage, transition, metric))
            heights.append(row["mean_ms"] if row else np.nan)
            errors.append(row["std_ms"] if row else 0.0)
        axis.bar(positions + offset, heights, width, yerr=errors,
                 color=color, alpha=0.8, capsize=3, label=label)
    axis.set_xticks(positions)
    axis.set_xticklabels([transition for _stage, transition in keys])
    axis.set_xlabel("commanded speed step (m/s)")
    axis.set_ylabel("latency (ms)")
    axis.set_title("Motion-capture speed step latency")
    axis.grid(True, axis="y", alpha=0.3)
    axis.legend()
    figure.tight_layout()
    figure.savefig(Path(output_dir) / "latency_summary.png", dpi=150)
    plt.close(figure)


def print_summary(summary_rows, onset_fraction, reach_fraction):
    if not summary_rows:
        print("No valid latency samples were measured.")
        return
    lookup = {(row["stage"], row["transition"], row["metric"]): row
              for row in summary_rows}
    keys = sorted({(row["stage"], row["transition"]) for row in summary_rows})
    print("\nLatency report "
          f"(onset={onset_fraction * 100:.0f}%, reach={reach_fraction * 100:.0f}% "
          "of commanded step)")
    for stage, transition in keys:
        parts = []
        for metric, label in (("onset", "onset"), ("reach", "reach")):
            row = lookup.get((stage, transition, metric))
            if row is None:
                parts.append(f"{label}=N/A")
            else:
                parts.append(f"{label}={row['mean_ms']:.1f}+/-{row['std_ms']:.1f} ms"
                             f" (n={row['count']})")
        print(f"  {transition}: " + ", ".join(parts))


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--namespace", default="/robot2")
    parser.add_argument("--sequence", default=DEFAULT_SEQUENCE,
                        help="comma or space separated forward speed targets in m/s")
    parser.add_argument("--trials", type=int, default=5)
    parser.add_argument("--hold-seconds", type=float, default=3.0)
    parser.add_argument("--settle-seconds", type=float, default=2.0)
    parser.add_argument("--cmd-rate", type=float, default=20.0,
                        help="cmd_vel publish rate in Hz")
    parser.add_argument("--mocap-timeout", type=float, default=0.2)
    parser.add_argument("--baseline-window", type=float, default=0.2)
    parser.add_argument("--onset-fraction", type=float, default=0.1)
    parser.add_argument("--target-fraction", type=float, default=0.9)
    parser.add_argument("--plot-window-seconds", type=float, default=2.0)
    parser.add_argument("--out-dir", default="")
    args = parser.parse_args(argv)
    try:
        args.stages = parse_sequence(args.sequence)
    except ValueError as error:
        parser.error(str(error))
    if args.trials < 1:
        parser.error("--trials must be at least 1")
    if args.hold_seconds <= 0.0 or args.settle_seconds < 0.0:
        parser.error("stage durations must be positive")
    if args.cmd_rate <= 0.0:
        parser.error("--cmd-rate must be positive")
    if not 0.0 < args.onset_fraction < args.target_fraction < 1.0:
        parser.error("require 0 < onset-fraction < target-fraction < 1")
    if args.stages[-1] != 0.0:
        args.stages.append(0.0)
    return args


def main():
    args = parse_args()
    import rclpy
    from geometry_msgs.msg import Twist
    from geometry_msgs.msg import TwistStamped
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data

    class Meter(Node):
        def __init__(self):
            super().__init__("mocap_step_latency_meter")
            ns = args.namespace.rstrip("/")
            self.publisher = self.create_publisher(Twist, f"{ns}/cmd_vel", 10)
            self.latest = None
            self.samples = []
            self.commands = []
            self.recording = None
            self.trial_start = None
            self.period = 1.0 / args.cmd_rate
            self.create_subscription(TwistStamped, f"{ns}/mocap/twist",
                                     self.callback, qos_profile_sensor_data)

        def callback(self, message):
            now = time.monotonic()
            self.latest = now
            if self.recording is None or self.trial_start is None:
                return
            trial, stage, value = self.recording
            self.samples.append({
                "trial": trial, "stage": stage, "stage_value": value,
                "elapsed_s": now - self.trial_start, "unix_time": time.time(),
                "vx_map": message.twist.linear.x,
                "vy_map": message.twist.linear.y,
                "wz": message.twist.angular.z,
                "response": math.hypot(message.twist.linear.x,
                                       message.twist.linear.y)})

        def publish_stop(self):
            self.publisher.publish(Twist())

        def wait_for_mocap(self, timeout):
            deadline = time.monotonic() + timeout
            while self.latest is None and time.monotonic() < deadline:
                rclpy.spin_once(self, timeout_sec=0.02)
            if self.latest is None:
                raise RuntimeError("no motion-capture velocity received")

        def check_mocap(self):
            if self.latest is None or time.monotonic() - self.latest > args.mocap_timeout:
                raise RuntimeError("motion-capture velocity timed out")

        def run_stage(self, trial, stage, value, duration):
            started = time.monotonic()
            self.recording = (trial, stage, value)
            next_publish = started
            publish_index = 0
            while time.monotonic() - started < duration:
                now = time.monotonic()
                if now >= next_publish:
                    command_time = time.monotonic()
                    message = Twist()
                    message.linear.x = float(value)
                    self.publisher.publish(message)
                    self.commands.append({
                        "trial": trial, "stage": stage, "stage_value": value,
                        "publish_index": publish_index,
                        "is_edge": publish_index == 0,
                        "elapsed_s": command_time - self.trial_start,
                        "unix_time": time.time()})
                    publish_index += 1
                    next_publish += self.period
                    if next_publish < now:
                        next_publish = now + self.period
                rclpy.spin_once(self, timeout_sec=0.002)
                self.check_mocap()

    rclpy.init()
    meter = Meter()
    root = Path(args.out_dir) if args.out_dir else (
        Path(__file__).resolve().parents[1] / "robot_traj/real/step_latency")
    output = root / datetime.now().strftime("%Y%m%d_%H%M%S")
    try:
        meter.wait_for_mocap(5.0)
        meter.get_logger().info(
            f"stages={args.stages}, trials={args.trials}, "
            f"hold={args.hold_seconds}s, settle={args.settle_seconds}s")
        for trial in range(1, args.trials + 1):
            meter.get_logger().info(f"Trial {trial}/{args.trials}")
            meter.trial_start = time.monotonic()
            meter.run_stage(trial, -1, 0.0, args.settle_seconds)
            for stage, value in enumerate(args.stages):
                meter.run_stage(trial, stage, value, args.hold_seconds)
            meter.recording = None
        latency_rows = analyse_transitions(
            meter.samples, meter.commands, args.stages,
            args.onset_fraction, args.target_fraction, args.baseline_window)
        summary_rows = summarize_latency(latency_rows)
        metadata = vars(args) | {
            "completed": True,
            "cmd_topic": f"{args.namespace.rstrip('/')}/cmd_vel",
            "mocap_topic": f"{args.namespace.rstrip('/')}/mocap/twist",
            "latency_definition": (
                "time from first cmd_vel publish of a speed change to the first "
                "motion-capture velocity sample crossing the given fraction of "
                "the step from the measured pre-change speed to the commanded "
                "target; uses local receive time, so it includes motion-capture "
                "and ROS transport latency"),
            "note": "stage -1 is the pre-trial zero-speed settle interval"}
        write_outputs(output, meter.samples, meter.commands, latency_rows,
                      summary_rows, metadata)
        plot_sequence(output, meter.samples, meter.commands, args.stages)
        plot_step_responses(output, meter.samples, meter.commands, args.stages,
                            args.onset_fraction, args.target_fraction,
                            args.plot_window_seconds, args.baseline_window)
        plot_latency_summary(output, summary_rows)
        print_summary(summary_rows, args.onset_fraction, args.target_fraction)
        print(output)
    finally:
        meter.publish_stop()
        meter.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
