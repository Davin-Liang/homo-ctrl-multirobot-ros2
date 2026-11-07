"""Metrics, CSV evidence, and plots for numerical experiments."""

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np


def _window_metrics(log, indices, prefix):
    position = np.linalg.norm(log.position_error[indices], axis=1)
    velocity = np.linalg.norm(
        log.follower_map_velocity[indices] - log.leader_map_velocity[indices], axis=1
    )
    return {
        f"{prefix}_position_mae_m": float(np.mean(position)),
        f"{prefix}_yaw_rms_rad": float(np.sqrt(np.mean(log.yaw_error[indices] ** 2))),
        f"{prefix}_velocity_mae_mps": float(np.mean(velocity)),
    }


def compute_metrics(log, tail_window):
    tail = np.flatnonzero(log.time >= log.time[-1] - tail_window - 1e-12)
    metrics = {"sample_count": int(len(log.time))}
    metrics.update(_window_metrics(log, np.arange(len(log.time)), "full"))
    metrics.update(_window_metrics(log, tail, "tail"))
    command_excess = np.maximum(np.abs(log.sent_body) - log.command_abs, 0.0)
    changes = np.diff(np.vstack((log.initial_body_command, log.sent_body)), axis=0) / log.dt
    command_rate_excess = np.maximum(np.abs(changes) - log.command_rate, 0.0)
    actual_rate = np.diff(log.follower_state[:, 3:], axis=0) / log.dt
    actual_rate_excess = np.maximum(np.abs(actual_rate) - log.actual_velocity_rate_limit, 0.0)
    activation_tolerance = 1e-3
    violation_tolerance = 1e-4
    command_active = np.abs(np.abs(log.sent_body) - log.command_abs) <= activation_tolerance
    command_rate_active = np.abs(np.abs(changes) - log.command_rate) <= activation_tolerance
    actual_rate_active = np.abs(np.abs(actual_rate) - log.actual_velocity_rate_limit) <= activation_tolerance
    metrics.update({
        "command_active_count": int(np.count_nonzero(command_active)),
        "command_violation_count": int(np.count_nonzero(command_excess > violation_tolerance)),
        "command_violation_max": float(np.max(command_excess, initial=0.0)),
        "command_rate_active_count": int(np.count_nonzero(command_rate_active)),
        "command_rate_violation_count": int(np.count_nonzero(command_rate_excess > violation_tolerance)),
        "command_rate_violation_max": float(np.max(command_rate_excess, initial=0.0)),
        "actual_rate_active_count": int(np.count_nonzero(actual_rate_active)),
        "actual_rate_violation_count": int(np.count_nonzero(actual_rate_excess > violation_tolerance)),
        "actual_rate_violation_max": float(np.max(actual_rate_excess, initial=0.0)),
        "fallback_count": int(np.count_nonzero(log.fallbacks)),
        "qp_success_rate": float(1.0 - np.mean(log.fallbacks)) if len(log.fallbacks) else 1.0,
        "iterations_mean": float(np.mean(log.iterations)) if len(log.iterations) else 0.0,
        "build_ms_mean": float(1000.0 * np.mean(log.timings["qp_build_s"])),
        "solve_ms_mean": float(1000.0 * np.mean(log.timings["solve_s"])),
        "total_ms_mean": float(1000.0 * np.mean(log.timings["total_s"])),
        "total_ms_max": float(1000.0 * np.max(log.timings["total_s"], initial=0.0)),
        "periods_over_50ms": int(np.count_nonzero(log.timings["total_s"] > 0.05)),
    })
    return metrics


def _write_rows(path, fieldnames, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fieldnames)
        writer.writeheader()
        writer.writerows(rows)


def _save(path, name, x, series, ylabel, bounds=None):
    figure, axes = plt.subplots(len(series), 1, figsize=(8, 2.5 * len(series)), sharex=True)
    axes = np.atleast_1d(axes)
    for index, (axis, (label, values)) in enumerate(zip(axes, series)):
        axis.plot(x, values, label=label)
        if bounds is not None:
            bound = np.asarray(bounds).reshape(-1)[index]
            axis.axhline(bound, color="k", linestyle="--")
            axis.axhline(-bound, color="k", linestyle="--")
        axis.set_ylabel(ylabel)
        axis.legend()
    axes[-1].set_xlabel("Time (s)")
    figure.tight_layout()
    figure.savefig(path / name, dpi=140)
    plt.close(figure)


def write_case_results(path, log, metrics):
    path = Path(path)
    path.mkdir(parents=True, exist_ok=True)
    body_rate = np.diff(log.follower_state[:, 3:], axis=0) / log.dt
    generator = np.array([[0.0, -1.0], [1.0, 0.0]])
    map_acceleration = np.empty((len(body_rate), 2))
    for index in range(len(body_rate)):
        state = log.follower_state[index]
        c, s = np.cos(state[2]), np.sin(state[2])
        map_acceleration[index] = np.array([[c, -s], [s, c]]) @ (
            body_rate[index, :2] + state[5] * generator @ state[3:5]
        )
    rows = []
    for index, time in enumerate(log.time):
        row = {"time_s": time, "leader_x_m": log.leader_state[index, 0],
               "leader_y_m": log.leader_state[index, 1], "leader_yaw_rad": log.leader_state[index, 2],
               "follower_x_m": log.follower_state[index, 0], "follower_y_m": log.follower_state[index, 1],
               "follower_yaw_rad": log.follower_state[index, 2], "error_x_m": log.position_error[index, 0],
               "error_y_m": log.position_error[index, 1], "yaw_error_rad": log.yaw_error[index]}
        for channel, label in enumerate(("x", "y", "w")):
            row[f"follower_body_{label}"] = log.follower_state[index, 3 + channel]
            row[f"sent_body_{label}"] = log.sent_body[index, channel] if index < len(log.sent_body) else ""
        row["map_accel_x_mps2"] = map_acceleration[index, 0] if index < len(map_acceleration) else ""
        row["map_accel_y_mps2"] = map_acceleration[index, 1] if index < len(map_acceleration) else ""
        rows.append(row)
    _write_rows(path / "timeseries.csv", list(rows[0]), rows)
    _write_rows(path / "metrics.csv", list(metrics), [metrics])
    solver_rows = []
    for index, status in enumerate(log.statuses):
        solver_rows.append({"time_s": log.time[index], "status": status,
                            "fallback": int(log.fallbacks[index]), "iterations": log.iterations[index],
                            "build_ms": 1000 * log.timings["qp_build_s"][index],
                            "osqp_update_ms": 1000 * log.timings["osqp_update_s"][index],
                            "solve_ms": 1000 * log.timings["solve_s"][index],
                            "total_ms": 1000 * log.timings["total_s"][index]})
    _write_rows(path / "solver_statistics.csv", list(solver_rows[0]) if solver_rows else ["time_s"], solver_rows)

    figure, axis = plt.subplots(figsize=(6, 5))
    axis.plot(log.leader_state[:, 0], log.leader_state[:, 1], label="Leader")
    axis.plot(log.follower_state[:, 0], log.follower_state[:, 1], label="Follower")
    axis.set(xlabel="Map x (m)", ylabel="Map y (m)"); axis.axis("equal"); axis.legend(); figure.tight_layout()
    figure.savefig(path / "trajectory.png", dpi=140); plt.close(figure)
    _save(path, "position_error.png", log.time, [("norm", np.linalg.norm(log.position_error, axis=1))], "Error (m)")
    _save(path, "yaw_error.png", log.time, [("yaw", log.yaw_error)], "Error (rad)")
    velocity_error = log.follower_map_velocity - log.leader_map_velocity
    _save(
        path,
        "velocity_error.png",
        log.time,
        [("velocity error norm", np.linalg.norm(velocity_error, axis=1))],
        "Error norm (m/s)",
    )
    command_time = log.time[:-1]
    _save(path, "body_command_response.png", command_time,
          [("cmd vx", log.sent_body[:, 0]), ("cmd vy", log.sent_body[:, 1]), ("cmd w", log.sent_body[:, 2])], "Command")
    command_rate = np.diff(np.vstack((log.initial_body_command, log.sent_body)), axis=0) / log.dt
    _save(path, "command_rate.png", command_time,
          [("vx", command_rate[:, 0]), ("vy", command_rate[:, 1]), ("w", command_rate[:, 2])],
          "Rate", log.command_rate)
    actual_rate = np.diff(log.follower_state[:, 3:], axis=0) / log.dt
    _save(path, "actual_velocity_rate.png", command_time,
          [("vx", actual_rate[:, 0]), ("vy", actual_rate[:, 1]), ("w", actual_rate[:, 2])],
          "Rate", log.actual_velocity_rate_limit)
    _save(path, "map_acceleration.png", command_time,
          [("ax", map_acceleration[:, 0]), ("ay", map_acceleration[:, 1])], "Acceleration (m/s^2)")
    _save(path, "solver_timing.png", command_time,
          [("build", 1000 * log.timings["qp_build_s"]), ("solve", 1000 * log.timings["solve_s"]),
           ("total", 1000 * log.timings["total_s"])], "Time (ms)")
