"""PC 2-panel live Radar Scope + BMI270 IMU dashboard for KIT_PSE84_AI.

Connects to KitProg3 USB-UART (CM33 MicroPython running radar_usb_stream.py),
which reads the 64-byte CM55 shared-SRAM IPC mailbox at 0x262FC000.

Supports:
  Extended (this repo):
    RADAR,dist_cm,az_deg,mag,vel_mms,el_deg,snr_db,flags
    IMU,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps,temp_c[,dt_s,n]
    MAG,mx_ut,my_ut,mz_ut,temp_c
    BARO,press_pa,temp_c
    BTN,press_cnt,pressed
  Legacy (notebook format):
    RADAR,dist_cm,ang_deg,mag
    IMU,ax_g,ay_g,az_g,gx_dps,gy_dps,gz_dps

Press SW1 on the E84 (or 'w' / Space) at static surfaces to capture waypoints.
Press 'r' to zero origin (X/Y/Z, velocity, displayed yaw, baro Z, waypoints).
Press 'c' to recalibrate IMU bias & gravity vector (hold still ~1 s).
Press 'm' to start/finish BMM350 hard-iron mag calibration (slow 3D spin).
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

from imu_tracker import ImuPositionTracker

FLAG_TARGET_VALID = 1 << 0
FLAG_VEL_VALID = 1 << 6
FLAG_EL_VALID = 1 << 7

DEFAULT_BAUD = 115200
DEFAULT_MAX_CM = 450.0  # Matches Preset P1 tuned range (~0.3–4.0 m)
DEFAULT_POS_CM = 50.0   # Initial half-span of top-down IMU XY plot (auto-expands)
DEFAULT_SCRIPT = "radar_usb_stream.py"
IMU_HIST = 150
POS_HIST = 300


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
    """Parse an IMU CSV line (7-field, 8-field w/ temp, or 10-field w/ FIFO dt_s,n)."""
    if not raw.startswith("IMU,"):
        return None
    parts = raw.split(",")
    if len(parts) not in (7, 8, 10):
        return None
    try:
        ax = float(parts[1])
        ay = float(parts[2])
        az = float(parts[3])
        gx = float(parts[4])
        gy = float(parts[5])
        gz = float(parts[6])
        temp_c = float(parts[7]) if len(parts) >= 8 else math.nan
        dt_s = float(parts[8]) if len(parts) == 10 else None
        fifo_n = int(parts[9]) if len(parts) == 10 else 0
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
        "dt_s": dt_s,
        "fifo_n": fifo_n,
    }


def parse_mag_line(raw: str):
    """Parse a MAG CSV line: MAG,mx_ut,my_ut,mz_ut[,temp_c]."""
    if not raw.startswith("MAG,"):
        return None
    parts = raw.split(",")
    if len(parts) not in (4, 5):
        return None
    try:
        mx = float(parts[1])
        my = float(parts[2])
        mz = float(parts[3])
        temp_c = float(parts[4]) if len(parts) == 5 else math.nan
    except ValueError:
        return None
    return {"mx": mx, "my": my, "mz": mz, "temp_c": temp_c}


def parse_baro_line(raw: str):
    """Parse a BARO CSV line: BARO,press_pa[,temp_c]."""
    if not raw.startswith("BARO,"):
        return None
    parts = raw.split(",")
    if len(parts) not in (2, 3):
        return None
    try:
        press_pa = float(parts[1])
        temp_c = float(parts[2]) if len(parts) == 3 else math.nan
    except ValueError:
        return None
    return {"press_pa": press_pa, "temp_c": temp_c}


def parse_btn_line(raw: str):
    """Parse a BTN CSV line: BTN,press_cnt,pressed."""
    if not raw.startswith("BTN,"):
        return None
    parts = raw.split(",")
    if len(parts) != 3:
        return None
    try:
        press_cnt = int(parts[1])
        pressed = bool(int(parts[2]))
    except ValueError:
        return None
    return {"press_cnt": press_cnt, "pressed": pressed}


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
    if not ticks or (max_cm - ticks[-1]) > 0.6 * step:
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
    parser.add_argument("--log", default=None, help="Optional file to log raw timestamped packets for analysis")
    args = parser.parse_args()

    log_fp = open(args.log, "w", encoding="utf-8") if args.log else None
    t_start = time.time()
    if log_fp:
        print(f"Logging raw packets to {args.log}")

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

    # --- 3-Panel Cyberpunk Dashboard Setup ---
    plt.style.use("dark_background")
    fig = plt.figure(figsize=(16.8, 6.4), facecolor="#060B10")
    gs = fig.add_gridspec(1, 3, width_ratios=[1.05, 1.0, 1.0], wspace=0.34)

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
    ax_rad.set_title("BGT60TR13C 60 GHz Range-Doppler Scope", color="#00F5FF", pad=16, fontsize=11)

    trail = deque(maxlen=20)
    trail_scatter = ax_rad.scatter([], [], s=[], c=[], cmap="cool", vmin=0, vmax=1, zorder=4)
    live_dot, = ax_rad.plot([], [], "o", color="#FF1E96", markersize=12, markeredgecolor="#FFFFFF", zorder=5)

    # Middle Panel: Live IMU Relative Position (Top-Down XY path, cm)
    ax_pos = fig.add_subplot(gs[0, 1], facecolor="#08121A")
    ax_pos.set_title("IMU XY (cm)  [SW1/'w'=wp  'r'=zero  'c'=cal]", color="#00F5FF", pad=12, fontsize=10.5)
    ax_pos.set_xlim(-DEFAULT_POS_CM, DEFAULT_POS_CM)
    ax_pos.set_ylim(-DEFAULT_POS_CM, DEFAULT_POS_CM)
    ax_pos.set_aspect("equal", adjustable="box")
    ax_pos.set_xlabel("X (cm)", color="#00B8B8")
    ax_pos.set_ylabel("Y (cm)", color="#00B8B8")
    ax_pos.grid(color="#005566", linestyle="--", linewidth=0.6)
    for spine in ax_pos.spines.values():
        spine.set_color("#00B8B8")

    pos_path = deque([(0.0, 0.0)], maxlen=POS_HIST)
    ax_pos.plot([0.0], [0.0], "+", color="#FFB800", markersize=12, markeredgewidth=1.8, zorder=3)
    pos_line, = ax_pos.plot([0.0], [0.0], color="#00F5FF", linewidth=1.4, alpha=0.65, zorder=4)
    wp_line, = ax_pos.plot([], [], "-D", color="#FFB800", linewidth=2.0, markersize=7,
                           markeredgecolor="#FFFFFF", zorder=6)
    wp_labels = []
    pos_dot, = ax_pos.plot([0.0], [0.0], "o", color="#00FF9C", markersize=10,
                           markeredgecolor="#FFFFFF", zorder=5)

    # Right Panel: Live BMI270 (+ BMM350) Orientation (Roll, Pitch, Yaw)
    ax_imu = fig.add_subplot(gs[0, 2], facecolor="#08121A")
    ax_imu.set_title("Quaternion AHRS (deg)  ['m'=mag cal]", color="#00F5FF", pad=12, fontsize=11)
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

    hud_radar = fig.text(0.19, 0.025, "Waiting for RADAR packets...", ha="center",
                         color="#00F5FF", fontsize=8.8, family="monospace")
    hud_pos = fig.text(0.51, 0.025, "Hold board still to calibrate IMU...", ha="center",
                       color="#00FF9C", fontsize=8.8, family="monospace")
    hud_imu = fig.text(0.83, 0.025, "Waiting for IMU packets...", ha="center",
                       color="#FFB800", fontsize=8.8, family="monospace")

    tracker = ImuPositionTracker()
    state = {
        "r": 0.0, "az": 0.0, "el": 0.0, "vel_mms": 0, "snr_db": 0.0,
        "mag": 0, "valid": False, "vel_valid": False, "el_valid": False,
        "last_seen": 0.0, "radar_pkts": 0, "radar_ts": deque(maxlen=60),
        "ax": 0.0, "ay": 0.0, "az_g": 1.0, "temp_c": math.nan,
        "mag_ut": None, "press_pa": None, "baro_temp_c": math.nan,
        "imu_pkts": 0, "last_imu_t": None, "imu_ts": deque(maxlen=60),
        "pos_span": DEFAULT_POS_CM, "snap": tracker.snapshot(),
    }

    def _clear_trails():
        pos_path.clear()
        pos_path.append((0.0, 0.0))
        wp_line.set_data([], [])
        for lbl in wp_labels:
            lbl.remove()
        wp_labels.clear()
        state["pos_span"] = DEFAULT_POS_CM
        ax_pos.set_xlim(-DEFAULT_POS_CM, DEFAULT_POS_CM)
        ax_pos.set_ylim(-DEFAULT_POS_CM, DEFAULT_POS_CM)

    def _capture_waypoint(source: str):
        wp = tracker.mark_waypoint()
        if wp is None:
            print(f"[WP] Ignored {source} press — IMU still calibrating.")
            return
        state["snap"] = tracker.snapshot()
        pos_path.append((wp["x_cm"], wp["y_cm"]))
        wxs = [w["x_cm"] for w in tracker.waypoints]
        wys = [w["y_cm"] for w in tracker.waypoints]
        wp_line.set_data(wxs, wys)
        lbl = ax_pos.text(
            wp["x_cm"], wp["y_cm"], f" W{wp['index']}",
            color="#FFB800", fontsize=8.5, fontweight="bold", zorder=7,
        )
        wp_labels.append(lbl)
        if wp["leg"] is None:
            print(
                f"[WP W{wp['index']}] ({source}) anchor "
                f"R:{wp['roll']:+5.1f}° P:{wp['pitch']:+5.1f}° Y:{wp['yaw']:+6.1f}°"
            )
        else:
            lg = wp["leg"]
            print(
                f"[WP W{wp['index']}] ({source}) "
                f"pos=({wp['x_cm']:+5.1f},{wp['y_cm']:+5.1f},{wp['z_cm']:+5.1f})cm | "
                f"leg=({lg['dx_cm']:+5.1f},{lg['dy_cm']:+5.1f},{lg['dz_cm']:+5.1f})cm "
                f"({lg['dist_cm']:5.1f}cm, {lg['dur_s']:.2f}s) | "
                f"R:{wp['roll']:+5.1f}° P:{wp['pitch']:+5.1f}° Y:{wp['yaw']:+6.1f}° "
                f"(dR:{lg['droll']:+4.1f}° dP:{lg['dpitch']:+4.1f}° dY:{lg['dyaw']:+5.1f}°)"
            )

    def on_key(event):
        if event.key == "r":
            tracker.reset_origin()
            state["snap"] = tracker.snapshot()
            _clear_trails()
            yaw_hist.clear()
            yaw_hist.extend([0.0] * IMU_HIST)
        elif event.key in ("w", " "):
            _capture_waypoint("key")
        elif event.key == "c":
            tracker.start_calibration()
            state["snap"] = tracker.snapshot()
            _clear_trails()
            roll_hist.clear()
            pitch_hist.clear()
            yaw_hist.clear()
            roll_hist.extend([0.0] * IMU_HIST)
            pitch_hist.extend([0.0] * IMU_HIST)
            yaw_hist.extend([0.0] * IMU_HIST)
        elif event.key == "m":
            if state["mag_ut"] is None:
                print("[MAG] No MAG packets received yet (check BMM350 init on I3C0 via RTT).")
                return
            started = tracker.toggle_mag_calibration()
            state["snap"] = tracker.snapshot()
            if started:
                print("[MAG] Hard-iron calibration started — rotate board slowly in 3D, press 'm' when done.")
            elif tracker.mag_calibrated:
                off = tracker.mag_offset_ut
                print(
                    f"[MAG] Hard-iron calibration locked: "
                    f"offset=({off[0]:+.1f}, {off[1]:+.1f}, {off[2]:+.1f}) uT, "
                    f"ref={tracker.mag_ref_norm_ut:.1f} uT"
                )
            else:
                print("[MAG] Hard-iron calibration canceled (insufficient rotation/samples).")

    fig.canvas.mpl_connect("key_press_event", on_key)

    def update(_frame):
        now = time.time()
        imu_batch = []
        btn_events = 0
        while ser.in_waiting:
            raw = ser.readline().decode("utf-8", errors="ignore").strip()
            if not raw:
                continue
            if log_fp:
                log_fp.write(f"{now - t_start:.4f},{raw}\n")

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
                imu_batch.append(imu)
                continue

            mag = parse_mag_line(raw)
            if mag is not None:
                state["mag_ut"] = (mag["mx"], mag["my"], mag["mz"])
                continue

            baro = parse_baro_line(raw)
            if baro is not None:
                state["press_pa"] = baro["press_pa"]
                state["baro_temp_c"] = baro["temp_c"]
                continue

            btn = parse_btn_line(raw)
            if btn is not None:
                btn_events += 1
                continue

            print("[E84]", raw)

        if imu_batch:
            n_imu = len(imu_batch)
            if state["last_imu_t"] is None:
                dt_each = 0.033
            else:
                total_dt = max(0.001 * n_imu, min(0.25 * n_imu, now - state["last_imu_t"]))
                dt_each = total_dt / n_imu
            state["last_imu_t"] = now

            for imu in imu_batch:
                state["imu_pkts"] += 1
                state["imu_ts"].append(now)
                state["ax"], state["ay"], state["az_g"] = imu["ax"], imu["ay"], imu["az"]
                state["temp_c"] = imu["temp_c"]

                dt_use = imu["dt_s"] if (imu["dt_s"] is not None and imu["dt_s"] > 0.0) else dt_each
                snap = tracker.update(
                    imu["ax"], imu["ay"], imu["az"],
                    imu["gx"], imu["gy"], imu["gz"],
                    dt_use,
                    mag_ut=state["mag_ut"],
                    press_pa=state["press_pa"],
                )
                state["snap"] = snap

                if snap["calibrated"]:
                    roll_hist.append(snap["roll"])
                    pitch_hist.append(snap["pitch"])
                    yaw_hist.append(snap["yaw"])
                    pos_path.append((snap["x_cm"], snap["y_cm"]))

        for _ in range(btn_events):
            _capture_waypoint("SW1")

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
            snap = state["snap"]
            g_tot = math.sqrt(state["ax"] ** 2 + state["ay"] ** 2 + state["az_g"] ** 2)
            imu_hz = _rate_hz(state["imu_ts"])
            t_str = f"T:{state['temp_c']:4.1f}°C " if not math.isnan(state["temp_c"]) else ""

            if not snap["calibrated"]:
                hud_pos.set_text(
                    f"CALIBRATING {snap['calib_count']}/{snap['calib_total']} — hold board still..."
                )
                hud_imu.set_text(f"|G|:{g_tot:4.2f}g {t_str}| {imu_hz:4.1f}Hz")
            else:
                xs = [p[0] for p in pos_path]
                ys = [p[1] for p in pos_path]
                pos_line.set_data(xs, ys)
                pos_dot.set_data([snap["x_cm"]], [snap["y_cm"]])
                pos_dot.set_color("#00FF9C" if snap["stationary"] else "#FF1E96")

                max_abs = max(abs(snap["x_cm"]), abs(snap["y_cm"]))
                if max_abs > 0.85 * state["pos_span"]:
                    new_span = max(DEFAULT_POS_CM, math.ceil((max_abs * 1.35) / 25.0) * 25.0)
                    state["pos_span"] = new_span
                    ax_pos.set_xlim(-new_span, new_span)
                    ax_pos.set_ylim(-new_span, new_span)

                tag = "ZUPT" if snap["stationary"] else "MOVE"
                baro_str = f"Zb:{snap['baro_z_cm']:+5.1f}cm " if snap["baro_active"] else ""
                wp_str = f"WP:{len(tracker.waypoints)} " if tracker.waypoints else ""
                hud_pos.set_text(
                    f"X:{snap['x_cm']:+5.1f} Y:{snap['y_cm']:+5.1f} Z:{snap['z_cm']:+5.1f}cm {baro_str}"
                    f"{wp_str}| [{tag}]"
                )

                if snap["mag_calibrating"]:
                    mode = f"MAGCAL:{snap['mag_cal_samples']}"
                elif snap["mag_active"]:
                    mode = "9DOF"
                elif snap["mag_disturbed"]:
                    mode = "6DOF!"
                else:
                    mode = "6DOF"

                line_roll.set_ydata(roll_hist)
                line_pitch.set_ydata(pitch_hist)
                line_yaw.set_ydata(yaw_hist)
                hud_imu.set_text(
                    f"R:{snap['roll']:+5.1f}° P:{snap['pitch']:+5.1f}° Y:{snap['yaw']:+6.1f}° [{mode}] | "
                    f"{imu_hz:4.1f}Hz"
                )

        return (
            live_dot, trail_scatter,
            pos_line, wp_line, pos_dot,
            line_roll, line_pitch, line_yaw,
            hud_radar, hud_pos, hud_imu,
        )

    _ani = FuncAnimation(fig, update, interval=30, blit=False, cache_frame_data=False)

    try:
        plt.show()
    finally:
        if log_fp:
            log_fp.close()
        if not args.no_launch:
            ser.write(b"\x03\r\n")
        ser.close()
        print("Disconnected cleanly.")


if __name__ == "__main__":
    main()
