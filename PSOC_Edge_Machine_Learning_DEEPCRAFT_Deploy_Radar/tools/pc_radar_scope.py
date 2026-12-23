"""PC 2-panel live Radar Scope + BMI270 IMU dashboard for KIT_PSE84_AI.

Connects to KitProg3 USB-UART (CM33 MicroPython running radar_usb_stream.py),
which reads the 64-byte CM55 shared-SRAM IPC mailbox at 0x262FC000.

Supports both:
  Extended (this repo):
    RADAR,dist_cm,az_deg,mag,vel_mms,el_deg,snr_db,flags
    IMU,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_c
  Legacy (notebook format):
    RADAR,dist_cm,ang_deg,mag
    IMU,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps

Press 'r' in the plot window to zero the relative Yaw estimate.
"""

import argparse
import math
import time
from collections import deque

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import numpy as np
import serial
import serial.tools.list_ports

FLAG_TARGET_VALID = 1 << 0
FLAG_VEL_VALID = 1 << 6
FLAG_EL_VALID = 1 << 7

DEFAULT_BAUD = 115200
DEFAULT_MAX_CM = 450.0  # Matches Preset P1 tuned range (~0.3–4.0 m)
DEFAULT_SCRIPT = "radar_usb_stream.py"
IMU_HIST = 150
YAW_DEADBAND_DPS = 1.0


def parse_radar_line(raw: str):
    """Parse a RADAR CSV line (4-field legacy or 8-field extended)."""
    if not raw.startswith("RADAR,"):
        return None
    parts = raw.split(",")
    if len(parts) not in (4, 8):
        return None
    try:
        dist_cm = float(parts[1])
        az_deg = float(parts[2])
        mag = int(parts[3])
        if len(parts) == 8:
            vel_mms = int(parts[4])
            el_deg = float(parts[5])
            snr_db = float(parts[6])
            flags = int(parts[7], 0)
            valid = bool(flags & FLAG_TARGET_VALID) and dist_cm > 0.0
            vel_valid = bool(flags & FLAG_VEL_VALID)
            el_valid = bool(flags & FLAG_EL_VALID)
        else:
            vel_mms = 0
            el_deg = 0.0
            snr_db = 0.0
            flags = FLAG_TARGET_VALID if dist_cm > 0.0 else 0
            valid = dist_cm > 0.0
            vel_valid = False
            el_valid = False
    except ValueError:
        return None

    return {
        "dist_cm": dist_cm,
        "az_deg": az_deg,
        "mag": mag,
        "vel_mms": vel_mms,
        "el_deg": el_deg,
        "snr_db": snr_db,
        "flags": flags,
        "valid": valid,
        "vel_valid": vel_valid,
        "el_valid": el_valid,
    }


def parse_imu_line(raw: str):
    """Parse an IMU CSV line (7-field legacy or 8-field with temp_c)."""
    if not raw.startswith("IMU,"):
        return None
    parts = raw.split(",")
    if len(parts) not in (7, 8):
        return None
    try:
        ax = float(parts[1])
        ay = float(parts[2])
        az = float(parts[3])
        gx = float(parts[4])
        gy = float(parts[5])
        gz = float(parts[6])
        temp_c = float(parts[7]) if len(parts) == 8 else math.nan
    except ValueError:
        return None

    return {
        "ax": ax,
        "ay": ay,
        "az": az,
        "gx": gx,
        "gy": gy,
        "gz": gz,
        "temp_c": temp_c,
    }


def find_port(preferred: str | None) -> str:
    ports = list(serial.tools.list_ports.comports())
    print("Available serial ports:")
    for p in ports:
        print(f"  {p.device} — {p.description}")
    if preferred:
        return preferred
    for p in ports:
        desc = (p.description or "").lower()
        if any(k in desc for k in ("kitprog", "cypress", "infineon", "usb serial")):
            return p.device
    if ports:
        return ports[0].device
    raise RuntimeError("No serial ports found. Close Thonny and check USB on J1.")


def _velocity_color(vel_mms: int, vel_valid: bool) -> str:
    if not vel_valid:
        return "#FF1E96"
    if vel_mms < -80:
        return "#FF1E96"  # Approaching
    if vel_mms > 80:
        return "#00FF9C"  # Receding
    return "#FFB800"      # Near-stationary


def _make_ticks(max_cm: float):
    step = 50.0 if max_cm <= 250.0 else 100.0
    ticks = list(np.arange(step, max_cm + 0.1, step))
    if not ticks or ticks[-1] < max_cm - 10.0:
        ticks.append(max_cm)
    labels = [f"{int(round(t))} cm" for t in ticks]
    return ticks, labels


def _rate_hz(timestamps: deque) -> float:
    if len(timestamps) < 2:
        return 0.0
    dt = timestamps[-1] - timestamps[0]
    if dt <= 1e-6:
        return 0.0
    return (len(timestamps) - 1) / dt


def main():
    parser = argparse.ArgumentParser(description="KIT_PSE84_AI Radar + BMI270 IMU Live Scope")
    parser.add_argument("--port", default=None, help="Serial port (e.g. COM5 or /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=DEFAULT_BAUD, help="Baud rate (default: 115200)")
    parser.add_argument("--max-cm", type=float, default=DEFAULT_MAX_CM, help="Radar range limit in cm")
    parser.add_argument("--mirror-x", action="store_true", help="Mirror azimuth sign left/right")
    parser.add_argument("--no-launch", action="store_true", help="Do not send exec(...) to start streamer")
    parser.add_argument("--script", default=DEFAULT_SCRIPT, help="On-device MicroPython script name")
    args = parser.parse_args()

    port_name = find_port(args.port)
    print(f"\nConnecting to {port_name} at {args.baud} baud...")
    ser = serial.Serial(port_name, args.baud, timeout=0.05)
    time.sleep(0.2)

    if not args.no_launch:
        # Ctrl+C (stop running script) + Ctrl+B (exit raw REPL into normal REPL)
        ser.write(b"\x03\x03\x02\r\n")
        time.sleep(0.3)
        probe = ser.read(ser.in_waiting or 256)
        if not probe:
            print(
                f"[WARN] No response from {port_name} after Ctrl+C/Ctrl+B (0 bytes).\n"
                "       Press the E84 Reset button (or replug J1 USB), ensure Thonny is closed,\n"
                "       and confirm cm33_micropython.hex is flashed on CM33."
            )
        else:
            ser.reset_input_buffer()

        if args.script.endswith(".py") and args.script[:-3].isidentifier():
            mod = args.script[:-3]
            launch = (
                f"import gc,sys; sys.modules.pop('{mod}',None); "
                f"gc.collect(); import {mod}\r\n"
            )
        else:
            launch = f"import gc; gc.collect(); exec(open('{args.script}').read())\r\n"
        ser.write(launch.encode("utf-8"))

    # --- 2-Panel Cyberpunk Dashboard Setup ---
    plt.style.use("dark_background")
    fig = plt.figure(figsize=(13.5, 6.4), facecolor="#060B10")
    gs = fig.add_gridspec(1, 2, width_ratios=[1.1, 1.0], wspace=0.24)

    # Left Panel: Polar Radar Scope
    ax_rad = fig.add_subplot(gs[0, 0], projection="polar", facecolor="#08121A")
    ax_rad.set_theta_zero_location("N")
    ax_rad.set_theta_direction(-1)
    ax_rad.set_thetamin(-65)
    ax_rad.set_thetamax(65)
    ax_rad.set_ylim(0, args.max_cm)
    ticks, tick_labels = _make_ticks(args.max_cm)
    ax_rad.set_yticks(ticks)
    ax_rad.set_yticklabels(tick_labels, color="#00B8B8", fontsize=9)
    ax_rad.set_xticks([math.radians(a) for a in (-60, -45, -30, -15, 0, 15, 30, 45, 60)])
    ax_rad.tick_params(axis="x", colors="#00E5FF", labelsize=9)
    ax_rad.grid(color="#005566", linestyle="--", linewidth=0.8)
    ax_rad.spines["polar"].set_color("#00B8B8")
    ax_rad.set_title("BGT60TR13C 60 GHz Range-Doppler Scope", color="#00F5FF", pad=16, fontsize=12)

    trail = deque(maxlen=20)
    trail_scatter = ax_rad.scatter([], [], s=[], c=[], cmap="cool", vmin=0, vmax=1, zorder=4)
    live_dot, = ax_rad.plot([], [], "o", color="#FF1E96", markersize=12, markeredgecolor="#FFFFFF", zorder=5)

    # Right Panel: Live BMI270 IMU Orientation (Roll, Pitch, Yaw)
    ax_imu = fig.add_subplot(gs[0, 1], facecolor="#08121A")
    ax_imu.set_title("BMI270 6-Axis IMU Orientation (deg)  [press 'r' to zero yaw]", color="#00F5FF", pad=12, fontsize=11)
    ax_imu.set_xlim(0, IMU_HIST)
    ax_imu.set_ylim(-180, 180)
    ax_imu.set_ylabel("Angle (°)", color="#00B8B8")
    ax_imu.set_xlabel("Samples", color="#00B8B8")
    ax_imu.grid(color="#005566", linestyle="--", linewidth=0.6)
    for spine in ax_imu.spines.values():
        spine.set_color("#00B8B8")

    roll_hist = deque([0.0] * IMU_HIST, maxlen=IMU_HIST)
    pitch_hist = deque([0.0] * IMU_HIST, maxlen=IMU_HIST)
    yaw_hist = deque([0.0] * IMU_HIST, maxlen=IMU_HIST)
    x_axis = np.arange(IMU_HIST)

    line_roll, = ax_imu.plot(x_axis, roll_hist, color="#00F5FF", linewidth=1.8, label="Roll")
    line_pitch, = ax_imu.plot(x_axis, pitch_hist, color="#FF1E96", linewidth=1.8, label="Pitch")
    line_yaw, = ax_imu.plot(x_axis, yaw_hist, color="#FFB800", linewidth=1.8, label="Yaw (rel)")
    ax_imu.legend(loc="upper right", facecolor="#060B10", edgecolor="#005566", fontsize=9)

    hud_radar = fig.text(0.28, 0.03, "Waiting for RADAR packets...", ha="center",
                         color="#00F5FF", fontsize=9.5, family="monospace")
    hud_imu = fig.text(0.74, 0.03, "Waiting for IMU packets...", ha="center",
                       color="#FFB800", fontsize=9.5, family="monospace")

    state = {
        "r": 0.0, "az": 0.0, "el": 0.0, "vel_mms": 0, "snr_db": 0.0,
        "mag": 0, "valid": False, "vel_valid": False, "el_valid": False,
        "last_seen": 0.0, "radar_pkts": 0, "radar_ts": deque(maxlen=60),
        "ax": 0.0, "ay": 0.0, "az_g": 1.0, "gx": 0.0, "gy": 0.0, "gz": 0.0,
        "temp_c": math.nan, "roll": 0.0, "pitch": 0.0, "yaw": 0.0,
        "imu_pkts": 0, "last_imu_t": None, "imu_ts": deque(maxlen=60),
    }

    def on_key(event):
        if event.key == "r":
            state["yaw"] = 0.0
            yaw_hist.clear()
            yaw_hist.extend([0.0] * IMU_HIST)

    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_frame):
        now = time.time()
        while ser.in_waiting:
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw:
                continue

            rad = parse_radar_line(raw)
            if rad is not None:
                az_deg = -rad["az_deg"] if args.mirror_x else rad["az_deg"]
                state["radar_pkts"] += 1
                state["radar_ts"].append(now)
                state["mag"] = rad["mag"]
                state["vel_mms"] = rad["vel_mms"]
                state["vel_valid"] = rad["vel_valid"]
                state["el"] = rad["el_deg"]
                state["el_valid"] = rad["el_valid"]
                state["snr_db"] = rad["snr_db"]
                state["valid"] = rad["valid"]

                if rad["valid"]:
                    if (now - state["last_seen"]) > 0.5:
                        state["r"] = rad["dist_cm"]
                        state["az"] = az_deg
                    else:
                        state["r"] = 0.65 * state["r"] + 0.35 * rad["dist_cm"]
                        state["az"] = 0.65 * state["az"] + 0.35 * az_deg
                    state["last_seen"] = now
                    trail.append((math.radians(state["az"]), min(args.max_cm, state["r"])))
                continue

            imu = parse_imu_line(raw)
            if imu is not None:
                dt = 0.033 if state["last_imu_t"] is None else max(0.001, min(0.25, now - state["last_imu_t"]))
                state["last_imu_t"] = now
                state["imu_pkts"] += 1
                state["imu_ts"].append(now)
                state["ax"], state["ay"], state["az_g"] = imu["ax"], imu["ay"], imu["az"]
                state["gx"], state["gy"], state["gz"] = imu["gx"], imu["gy"], imu["gz"]
                state["temp_c"] = imu["temp_c"]

                acc_roll = math.degrees(math.atan2(imu["ay"], imu["az"]))
                acc_pitch = math.degrees(math.atan2(-imu["ax"], math.sqrt(imu["ay"] ** 2 + imu["az"] ** 2)))
                state["roll"] = 0.92 * (state["roll"] + imu["gx"] * dt) + 0.08 * acc_roll
                state["pitch"] = 0.92 * (state["pitch"] + imu["gy"] * dt) + 0.08 * acc_pitch

                if abs(imu["gz"]) > YAW_DEADBAND_DPS:
                    state["yaw"] = ((state["yaw"] + imu["gz"] * dt + 180.0) % 360.0) - 180.0

                roll_hist.append(state["roll"])
                pitch_hist.append(state["pitch"])
                yaw_hist.append(state["yaw"])
                continue

            print("[E84]", raw)

        rad_hz = _rate_hz(state["radar_ts"])
        if state["radar_pkts"] == 0:
            hud_radar.set_text("Waiting for RADAR packets... (check terminal for [E84])")
        elif (now - state["last_seen"]) > 0.55:
            if trail:
                trail.popleft()
            live_dot.set_data([], [])
            hud_radar.set_text(
                f"NO TARGET | Mag:{state['mag']:4d} | {rad_hz:4.1f}Hz | Pkts:{state['radar_pkts']}"
            )
        else:
            theta = math.radians(state["az"])
            r = state["r"]
            x = r * math.sin(theta)
            y = r * math.cos(theta)
            live_dot.set_data([theta], [min(args.max_cm, r)])
            live_dot.set_color(_velocity_color(state["vel_mms"], state["vel_valid"]))
            el_str = f"El:{state['el']:+4.1f}° " if state["el_valid"] else ""
            vel_str = f"V:{state['vel_mms'] / 1000.0:+4.2f}m/s " if state["vel_valid"] else ""
            snr_str = f"SNR:{state['snr_db']:4.1f}dB " if state["snr_db"] > 0 else ""
            hud_radar.set_text(
                f"R:{r:5.1f}cm Az:{state['az']:+5.1f}° {el_str}{vel_str}{snr_str}| "
                f"X:{x:+5.1f} Y:{y:5.1f} | {rad_hz:4.1f}Hz"
            )

        if trail:
            pts = np.array(trail, dtype=float)
            n = len(pts)
            trail_scatter.set_offsets(pts)
            trail_scatter.set_sizes(np.linspace(20.0, 95.0, n))
            trail_scatter.set_array(np.linspace(0.0, 1.0, n))
        else:
            trail_scatter.set_offsets(np.empty((0, 2)))

        if state["imu_pkts"] > 0:
            line_roll.set_ydata(roll_hist)
            line_pitch.set_ydata(pitch_hist)
            line_yaw.set_ydata(yaw_hist)
            g_tot = math.sqrt(state["ax"] ** 2 + state["ay"] ** 2 + state["az_g"] ** 2)
            imu_hz = _rate_hz(state["imu_ts"])
            t_str = f"T:{state['temp_c']:4.1f}°C " if not math.isnan(state["temp_c"]) else ""
            hud_imu.set_text(
                f"R:{state['roll']:+5.1f}° P:{state['pitch']:+5.1f}° Y:{state['yaw']:+6.1f}° | "
                f"|G|:{g_tot:4.2f}g {t_str}| {imu_hz:4.1f}Hz"
            )

        return live_dot, trail_scatter, line_roll, line_pitch, line_yaw, hud_radar, hud_imu

    _ani = FuncAnimation(fig, update, interval=30, blit=False, cache_frame_data=False)

    try:
        plt.show()
    finally:
        if not args.no_launch:
            ser.write(b"\x03\r\n")
        ser.close()
        print("Disconnected cleanly.")


if __name__ == "__main__":
    main()
