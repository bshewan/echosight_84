"""6-DOF / 9-DOF relative position & attitude tracker for KIT_PSE84_AI.

Fuses:
  - BMI270 6-axis IMU (accel in g, gyro in deg/s)
  - Optional BMM350 3-axis magnetometer (uT) -> eliminates yaw/heading drift
    with norm-gated magnetic disturbance rejection + hard-iron min/max cal.
  - Optional DPS368 barometer (Pa) -> bounds vertical Z elevation drift via
    relative hypsometric altitude.

Architecture:
  1. Stationary startup calibration (gyro bias + resting gravity vector)
     so world +Z always points UP regardless of PCB mounting orientation.
  2. Unit-quaternion Mahony complementary filter with gravity-gated accel
     correction (low gain during motion to prevent fake-tilt gravity leak).
  3. Zero-Velocity Update (ZUPT) with slow in-place gyro bias adaptation to
     eliminate velocity drift between move-and-stop segments.
  4. Trapezoidal integration in the world frame (meters / centimeters).

Note: Even in 9-DOF + barometer mode, horizontal (X/Y) translation still relies
on ZUPT / accelerometer integration until anchored by M88B laser or radar.
"""

import math

G_TO_MPS2 = 9.80665
DEG_TO_RAD = math.pi / 180.0
RAD_TO_DEG = 180.0 / math.pi


def _clamp(val: float, lo: float, hi: float) -> float:
    return lo if val < lo else (hi if val > hi else val)


def _wrap_deg(angle: float) -> float:
    return ((angle + 180.0) % 360.0) - 180.0


def _quat_mul(a: tuple[float, float, float, float],
              b: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    aw, ax, ay, az = a
    bw, bx, by, bz = b
    return (
        aw * bw - ax * bx - ay * by - az * bz,
        aw * bx + ax * bw + ay * bz - az * by,
        aw * by - ax * bz + ay * bw + az * bx,
        aw * bz + ax * by - ay * bx + az * bw,
    )


def _quat_norm(q: tuple[float, float, float, float]) -> tuple[float, float, float, float]:
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    if n < 1e-12:
        return (1.0, 0.0, 0.0, 0.0)
    inv = 1.0 / n
    return (w * inv, x * inv, y * inv, z * inv)


def _quat_rotate(q: tuple[float, float, float, float],
                 v: tuple[float, float, float]) -> tuple[float, float, float]:
    """Rotate body-frame vector v into the world frame: v_w = R(q) * v."""
    w, x, y, z = q
    vx, vy, vz = v
    tx = 2.0 * (y * vz - z * vy)
    ty = 2.0 * (z * vx - x * vz)
    tz = 2.0 * (x * vy - y * vx)
    return (
        vx + w * tx + (y * tz - z * ty),
        vy + w * ty + (z * tx - x * tz),
        vz + w * tz + (x * ty - y * tx),
    )


def _quat_rotate_inv(q: tuple[float, float, float, float],
                     v: tuple[float, float, float]) -> tuple[float, float, float]:
    """Rotate world-frame vector v into the body frame: v_b = R(q)^T * v."""
    w, x, y, z = q
    return _quat_rotate((w, -x, -y, -z), v)


def _quat_from_gravity(gx: float, gy: float, gz: float) -> tuple[float, float, float, float]:
    """Return unit quaternion q such that R(q) * normalize(g_body) = (0, 0, 1)."""
    n = math.sqrt(gx * gx + gy * gy + gz * gz)
    if n < 1e-9:
        return (1.0, 0.0, 0.0, 0.0)
    ux, uy, uz = gx / n, gy / n, gz / n
    if uz < -0.9999:
        return (0.0, 1.0, 0.0, 0.0)
    return _quat_norm((1.0 + uz, uy, -ux, 0.0))


def _quat_to_euler_deg(q: tuple[float, float, float, float]) -> tuple[float, float, float]:
    w, x, y, z = q
    sinr_cosp = 2.0 * (w * x + y * z)
    cosr_cosp = 1.0 - 2.0 * (x * x + y * y)
    roll = math.atan2(sinr_cosp, cosr_cosp)

    sinp = _clamp(2.0 * (w * y - z * x), -1.0, 1.0)
    pitch = math.asin(sinp)

    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    yaw = math.atan2(siny_cosp, cosy_cosp)

    return (roll * RAD_TO_DEG, pitch * RAD_TO_DEG, yaw * RAD_TO_DEG)


class ImuPositionTracker:
    """Tracks 3D orientation and relative position from BMI270 (+ optional BMM350 & DPS368)."""

    def __init__(
        self,
        calib_samples: int = 30,
        mahony_kp: float = 1.2,
        mahony_kp_moving: float = 0.05,
        mahony_kp_mag: float = 0.30,
        acc_gate_g: float = 0.12,
        mag_min_ut: float = 15.0,
        mag_max_ut: float = 85.0,
        zupt_gyro_dps: float = 3.0,
        zupt_acc_mps2: float = 0.35,
        zupt_hold_samples: int = 5,
        zupt_fallback_gyro_dps: float = 2.5,
        zupt_fallback_acc_g: float = 0.08,
        zupt_fallback_delta_g: float = 0.015,
        zupt_fallback_hold_samples: int = 20,
        lin_acc_deadband_mps2: float = 0.12,
        gyro_bias_adapt: float = 0.015,
        baro_alpha: float = 0.15,
        baro_z_gain: float = 0.03,
        vel_damping_per_s: float = 0.0,
    ):
        self.calib_samples = max(5, int(calib_samples))
        self.mahony_kp = mahony_kp
        self.mahony_kp_moving = mahony_kp_moving
        self.mahony_kp_mag = mahony_kp_mag
        self.acc_gate_g = acc_gate_g
        self.mag_min_ut = mag_min_ut
        self.mag_max_ut = mag_max_ut
        self.zupt_gyro_dps = zupt_gyro_dps
        self.zupt_acc_mps2 = zupt_acc_mps2
        self.zupt_hold_samples = max(1, int(zupt_hold_samples))
        self.zupt_fallback_gyro_dps = zupt_fallback_gyro_dps
        self.zupt_fallback_acc_g = zupt_fallback_acc_g
        self.zupt_fallback_delta_g = zupt_fallback_delta_g
        self.zupt_fallback_hold_samples = max(1, int(zupt_fallback_hold_samples))
        self.lin_acc_deadband_mps2 = lin_acc_deadband_mps2
        self.gyro_bias_adapt = gyro_bias_adapt
        self.baro_alpha = baro_alpha
        self.baro_z_gain = baro_z_gain
        self.vel_damping_per_s = vel_damping_per_s

        # Magnetometer hard-iron calibration persists across IMU recal/zero
        self.mag_offset_ut = [0.0, 0.0, 0.0]
        self.mag_ref_norm_ut = None
        self.mag_calibrated = False
        self.mag_calibrating = False
        self._mag_min = [math.inf, math.inf, math.inf]
        self._mag_max = [-math.inf, -math.inf, -math.inf]
        self._mag_cal_samples = 0

        self._reset_calibration_state()

    def _reset_calibration_state(self):
        self.calibrated = False
        self._calib_count = 0
        self._acc_sum = [0.0, 0.0, 0.0]
        self._gyr_sum = [0.0, 0.0, 0.0]
        self.gyro_bias_dps = [0.0, 0.0, 0.0]
        self.gravity_g = 1.0
        self.q = (1.0, 0.0, 0.0, 0.0)
        self.roll_deg = 0.0
        self.pitch_deg = 0.0
        self.yaw_deg = 0.0
        self.yaw_offset_deg = 0.0
        self.mag_active = False
        self.mag_disturbed = False
        self.mag_norm_ut = 0.0
        self._mag_yaw_initialized = False
        self.baro_p0_pa = None
        self.baro_alt_m = None
        self.baro_active = False
        self.pos_m = [0.0, 0.0, 0.0]
        self.vel_mps = [0.0, 0.0, 0.0]
        self.acc_world_mps2 = [0.0, 0.0, 0.0]
        self._prev_acc_mps2 = [0.0, 0.0, 0.0]
        self._prev_acc_body_g = None
        self._still_count = 0
        self._fallback_still_count = 0
        self.is_stationary = True
        self._last_press_pa = None
        self.waypoints = []
        self._hop_samples = []
        self._hop_start_att = None
        self._hop_start_baro_m = None
        self._last_lin_world = (0.0, 0.0, 0.0)

    def start_calibration(self):
        """Restart stationary IMU bias + gravity alignment calibration."""
        self._reset_calibration_state()

    def toggle_mag_calibration(self) -> bool:
        """Start or finish hard-iron magnetometer min/max calibration."""
        if not self.mag_calibrating:
            self.mag_calibrating = True
            self._mag_min = [math.inf, math.inf, math.inf]
            self._mag_max = [-math.inf, -math.inf, -math.inf]
            self._mag_cal_samples = 0
            return True

        self.mag_calibrating = False
        spans = [self._mag_max[i] - self._mag_min[i] for i in range(3)]
        if self._mag_cal_samples >= 15 and all(s >= 10.0 for s in spans):
            self.mag_offset_ut = [0.5 * (self._mag_min[i] + self._mag_max[i]) for i in range(3)]
            self.mag_ref_norm_ut = sum(0.5 * s for s in spans) / 3.0
            self.mag_calibrated = True
        return False

    @property
    def calib_progress(self) -> tuple[int, int]:
        return (self._calib_count, self.calib_samples)

    def reset_origin(self):
        """Zero relative position, velocity, displayed yaw, and baro Z baseline."""
        self.pos_m = [0.0, 0.0, 0.0]
        self.vel_mps = [0.0, 0.0, 0.0]
        self._prev_acc_mps2 = [0.0, 0.0, 0.0]
        self._still_count = self.zupt_hold_samples
        self._fallback_still_count = self.zupt_fallback_hold_samples
        self.is_stationary = True

        # Subtract displayed yaw offset instead of fighting the magnetometer's North lock
        self.yaw_offset_deg = self.yaw_deg
        if self._last_press_pa is not None and self._last_press_pa > 0.0:
            self.baro_p0_pa = self._last_press_pa
            self.baro_alt_m = 0.0
        self.clear_waypoints()

    def clear_waypoints(self):
        """Clear locked static waypoints and any in-progress hop buffer."""
        self.waypoints = []
        self._hop_samples = []
        self._hop_start_att = None
        self._hop_start_baro_m = None

    def mark_waypoint(self, trim_tail_samples: int = 6) -> dict | None:
        """Lock a static waypoint (e.g. on SW1 press) using ZUPT boundary smoothing.

        First press locks W0 at (0, 0, 0). Each subsequent press enforces
        v(start)=0 and v(end)=0 across the hop buffer (trimming the last few
        samples to reject the button-press impulse itself), fuses barometer dZ
        when available, snaps live position to the smoothed waypoint, and
        returns the waypoint + leg summary.
        """
        if not self.calibrated:
            return None

        cur_yaw = _wrap_deg(self.yaw_deg - self.yaw_offset_deg)
        cur_att = (self.roll_deg, self.pitch_deg, cur_yaw)
        cur_baro_m = self.baro_alt_m

        if not self.waypoints:
            wp = {
                "index": 0,
                "x_cm": 0.0,
                "y_cm": 0.0,
                "z_cm": 0.0,
                "roll": cur_att[0],
                "pitch": cur_att[1],
                "yaw": cur_att[2],
                "leg": None,
            }
            self.waypoints.append(wp)
            self.pos_m = [0.0, 0.0, 0.0]
            self.vel_mps = [0.0, 0.0, 0.0]
            self._prev_acc_mps2 = [0.0, 0.0, 0.0]
            self._hop_samples = []
            self._hop_start_att = cur_att
            self._hop_start_baro_m = cur_baro_m
            return wp

        prev_wp = self.waypoints[-1]
        samples = self._hop_samples
        if trim_tail_samples > 0 and len(samples) > trim_tail_samples + 4:
            samples = samples[:-trim_tail_samples]

        # Enforce zero-velocity boundary condition v(t_start)=0, v(t_end)=0 by
        # subtracting the mean world-frame accel residual across the hop.
        total_dt = sum(s[0] for s in samples)
        dx_m = dy_m = dz_m = 0.0
        if total_dt > 0.05 and len(samples) >= 2:
            bx = sum(s[0] * s[1] for s in samples) / total_dt
            by = sum(s[0] * s[2] for s in samples) / total_dt
            bz = sum(s[0] * s[3] for s in samples) / total_dt

            vx = vy = vz = 0.0
            pax = samples[0][1] - bx
            pay = samples[0][2] - by
            paz = samples[0][3] - bz
            for dt_i, ax_i, ay_i, az_i in samples:
                cax = ax_i - bx
                cay = ay_i - by
                caz = az_i - bz
                vnx = vx + 0.5 * (pax + cax) * dt_i
                vny = vy + 0.5 * (pay + cay) * dt_i
                vnz = vz + 0.5 * (paz + caz) * dt_i
                dx_m += 0.5 * (vx + vnx) * dt_i
                dy_m += 0.5 * (vy + vny) * dt_i
                dz_m += 0.5 * (vz + vnz) * dt_i
                vx, vy, vz = vnx, vny, vnz
                pax, pay, paz = cax, cay, caz

        if cur_baro_m is not None and self._hop_start_baro_m is not None:
            dz_m = cur_baro_m - self._hop_start_baro_m

        nx_cm = prev_wp["x_cm"] + dx_m * 100.0
        ny_cm = prev_wp["y_cm"] + dy_m * 100.0
        nz_cm = prev_wp["z_cm"] + dz_m * 100.0

        prev_att = self._hop_start_att or cur_att
        leg = {
            "dx_cm": dx_m * 100.0,
            "dy_cm": dy_m * 100.0,
            "dz_cm": dz_m * 100.0,
            "dist_cm": math.sqrt(dx_m * dx_m + dy_m * dy_m + dz_m * dz_m) * 100.0,
            "droll": cur_att[0] - prev_att[0],
            "dpitch": cur_att[1] - prev_att[1],
            "dyaw": _wrap_deg(cur_att[2] - prev_att[2]),
            "dur_s": total_dt,
        }

        wp = {
            "index": len(self.waypoints),
            "x_cm": nx_cm,
            "y_cm": ny_cm,
            "z_cm": nz_cm,
            "roll": cur_att[0],
            "pitch": cur_att[1],
            "yaw": cur_att[2],
            "leg": leg,
        }
        self.waypoints.append(wp)

        # Snap live state to locked waypoint for clean continuation
        self.pos_m = [nx_cm / 100.0, ny_cm / 100.0, nz_cm / 100.0]
        self.vel_mps = [0.0, 0.0, 0.0]
        self._prev_acc_mps2 = [0.0, 0.0, 0.0]
        self._hop_samples = []
        self._hop_start_att = cur_att
        self._hop_start_baro_m = cur_baro_m
        return wp

    def _update_mag_cal(self, mag: tuple[float, float, float]):
        for i in range(3):
            if mag[i] < self._mag_min[i]:
                self._mag_min[i] = mag[i]
            if mag[i] > self._mag_max[i]:
                self._mag_max[i] = mag[i]
        self._mag_cal_samples += 1

    def _update_baro(self, press_pa: float | None):
        if press_pa is None or press_pa <= 0.0 or math.isnan(press_pa):
            return
        self._last_press_pa = press_pa
        self.baro_active = True
        if self.baro_p0_pa is None:
            self.baro_p0_pa = press_pa
            self.baro_alt_m = 0.0
            return
        raw_alt_m = 44330.0 * (1.0 - (press_pa / self.baro_p0_pa) ** 0.190295)
        if self.baro_alt_m is None:
            self.baro_alt_m = raw_alt_m
        else:
            self.baro_alt_m += self.baro_alpha * (raw_alt_m - self.baro_alt_m)

    def update(
        self,
        ax_g: float, ay_g: float, az_g: float,
        gx_dps: float, gy_dps: float, gz_dps: float,
        dt: float,
        mag_ut: tuple[float, float, float] | None = None,
        press_pa: float | None = None,
    ) -> dict:
        """Feed one IMU sample (+ optional BMM350 uT & DPS368 Pa)."""
        dt = _clamp(dt, 0.001, 0.25)

        if mag_ut is not None and self.mag_calibrating:
            self._update_mag_cal(mag_ut)

        if not self.calibrated:
            raw_g = math.sqrt(ax_g * ax_g + ay_g * ay_g + az_g * az_g)
            raw_w = math.sqrt(gx_dps * gx_dps + gy_dps * gy_dps + gz_dps * gz_dps)
            if raw_w > 10.0 or abs(raw_g - 1.0) > 0.25:
                # Board was moved/bumped during startup calibration; restart accumulation
                self._acc_sum = [0.0, 0.0, 0.0]
                self._gyr_sum = [0.0, 0.0, 0.0]
                self._calib_count = 0
                return self.snapshot()

            self._acc_sum[0] += ax_g
            self._acc_sum[1] += ay_g
            self._acc_sum[2] += az_g
            self._gyr_sum[0] += gx_dps
            self._gyr_sum[1] += gy_dps
            self._gyr_sum[2] += gz_dps
            self._calib_count += 1
            self._update_baro(press_pa)

            if self._calib_count >= self.calib_samples:
                inv = 1.0 / self._calib_count
                mx, my, mz = (c * inv for c in self._acc_sum)
                self.gyro_bias_dps = [c * inv for c in self._gyr_sum]
                g_mag = math.sqrt(mx * mx + my * my + mz * mz)
                self.gravity_g = g_mag if g_mag > 0.5 else 1.0
                self.q = _quat_from_gravity(mx, my, mz)
                self.roll_deg, self.pitch_deg, self.yaw_deg = _quat_to_euler_deg(self.q)
                self.yaw_offset_deg = self.yaw_deg
                self._prev_acc_body_g = (mx, my, mz)
                self.calibrated = True
                self._still_count = self.zupt_hold_samples
                self._fallback_still_count = self.zupt_fallback_hold_samples
                self.is_stationary = True

            return self.snapshot()

        self._update_baro(press_pa)

        # 1. Bias-corrected angular rate (deg/s -> rad/s)
        bx, by, bz = self.gyro_bias_dps
        cx_dps = gx_dps - bx
        cy_dps = gy_dps - by
        cz_dps = gz_dps - bz
        gyro_norm_dps = math.sqrt(cx_dps * cx_dps + cy_dps * cy_dps + cz_dps * cz_dps)

        wx = cx_dps * DEG_TO_RAD
        wy = cy_dps * DEG_TO_RAD
        wz = cz_dps * DEG_TO_RAD

        # 2. Gravity-gated Mahony accel correction (body frame)
        acc_norm_g = math.sqrt(ax_g * ax_g + ay_g * ay_g + az_g * az_g)
        if acc_norm_g > 1e-6 and abs(acc_norm_g - self.gravity_g) < self.acc_gate_g:
            inv_a = 1.0 / acc_norm_g
            ahx, ahy, ahz = ax_g * inv_a, ay_g * inv_a, az_g * inv_a
            qw, qx, qy, qz = self.q
            gex = 2.0 * (qx * qz - qw * qy)
            gey = 2.0 * (qy * qz + qw * qx)
            gez = qw * qw - qx * qx - qy * qy + qz * qz
            kp = self.mahony_kp if self.is_stationary else self.mahony_kp_moving
            # Error = cross(a_hat, g_est_body) rotates R(q)*a_hat toward world +Z
            wx += kp * (ahy * gez - ahz * gey)
            wy += kp * (ahz * gex - ahx * gez)
            wz += kp * (ahx * gey - ahy * gex)

        # 3. Norm-gated Mahony magnetometer correction (horizontal plane only -> zero tilt pull)
        self.mag_active = False
        self.mag_disturbed = False
        if mag_ut is not None and not self.mag_calibrating:
            mcx = mag_ut[0] - self.mag_offset_ut[0]
            mcy = mag_ut[1] - self.mag_offset_ut[1]
            mcz = mag_ut[2] - self.mag_offset_ut[2]
            m_norm = math.sqrt(mcx * mcx + mcy * mcy + mcz * mcz)
            self.mag_norm_ut = m_norm

            in_range = self.mag_min_ut <= m_norm <= self.mag_max_ut
            if in_range and self.mag_ref_norm_ut is not None:
                in_range = abs(m_norm - self.mag_ref_norm_ut) <= 0.40 * self.mag_ref_norm_ut

            if in_range and m_norm > 1e-6:
                inv_m = 1.0 / m_norm
                mhx, mhy, mhz = mcx * inv_m, mcy * inv_m, mcz * inv_m
                hx, hy, _hz = _quat_rotate(self.q, (mhx, mhy, mhz))
                b_horiz = math.sqrt(hx * hx + hy * hy)
                if b_horiz > 0.1:
                    yaw_err = -math.atan2(hy, hx)
                    if not self._mag_yaw_initialized:
                        # Snap initial heading to magnetic North in one step so stationary
                        # yaw stays at 0.0 deg instead of slowly spinning during startup.
                        half_y = 0.5 * yaw_err
                        q_yaw = (math.cos(half_y), 0.0, 0.0, math.sin(half_y))
                        self.q = _quat_norm(_quat_mul(q_yaw, self.q))
                        self.roll_deg, self.pitch_deg, self.yaw_deg = _quat_to_euler_deg(self.q)
                        self.yaw_offset_deg = self.yaw_deg
                        self._mag_yaw_initialized = True
                    else:
                        # Pure world-Z heading correction: zero roll/pitch coupling
                        mbx, mby, mbz = _quat_rotate_inv(self.q, (0.0, 0.0, self.mahony_kp_mag * yaw_err))
                        wx += mbx
                        wy += mby
                        wz += mbz
                    self.mag_active = True
            else:
                self.mag_disturbed = True

        # 4. Quaternion integration
        qw, qx, qy, qz = self.q
        half_dt = 0.5 * dt
        dw, dx, dy, dz = _quat_mul((qw, qx, qy, qz), (0.0, wx, wy, wz))
        self.q = _quat_norm((
            qw + dw * half_dt,
            qx + dx * half_dt,
            qy + dy * half_dt,
            qz + dz * half_dt,
        ))
        self.roll_deg, self.pitch_deg, self.yaw_deg = _quat_to_euler_deg(self.q)

        # 5. World-frame linear acceleration (m/s^2), gravity removed
        awx, awy, awz = _quat_rotate(self.q, (ax_g, ay_g, az_g))
        lx = awx * G_TO_MPS2
        ly = awy * G_TO_MPS2
        lz = (awz - self.gravity_g) * G_TO_MPS2
        lin_norm = math.sqrt(lx * lx + ly * ly + lz * lz)
        self._last_lin_world = (lx, ly, lz)
        if self.waypoints:
            self._hop_samples.append((dt, lx, ly, lz))
            if len(self._hop_samples) > 1200:  # Cap at ~40 s @ 30 Hz
                self._hop_samples.pop(0)

        # 6. Zero-Velocity Update (ZUPT) detection & slow gyro bias adaptation
        #    Fast path: low gyro + low world linear accel.
        #    Fallback path (tilt-error-proof): low gyro + constant ~1g body accel
        #    prevents ZUPT lockout if q ever develops a tilt error.
        if self._prev_acc_body_g is None:
            acc_delta_g = 0.0
        else:
            dx_g = ax_g - self._prev_acc_body_g[0]
            dy_g = ay_g - self._prev_acc_body_g[1]
            dz_g = az_g - self._prev_acc_body_g[2]
            acc_delta_g = math.sqrt(dx_g * dx_g + dy_g * dy_g + dz_g * dz_g)
        self._prev_acc_body_g = (ax_g, ay_g, az_g)

        if gyro_norm_dps < self.zupt_gyro_dps and lin_norm < self.zupt_acc_mps2:
            self._still_count += 1
        else:
            self._still_count = 0

        if (gyro_norm_dps < self.zupt_fallback_gyro_dps
                and abs(acc_norm_g - self.gravity_g) < self.zupt_fallback_acc_g
                and acc_delta_g < self.zupt_fallback_delta_g):
            self._fallback_still_count += 1
        else:
            self._fallback_still_count = 0

        if (self._still_count >= self.zupt_hold_samples
                or self._fallback_still_count >= self.zupt_fallback_hold_samples):
            self.is_stationary = True
            self.vel_mps = [0.0, 0.0, 0.0]
            self.acc_world_mps2 = [0.0, 0.0, 0.0]
            self._prev_acc_mps2 = [0.0, 0.0, 0.0]
            a = self.gyro_bias_adapt
            self.gyro_bias_dps[0] += a * (gx_dps - self.gyro_bias_dps[0])
            self.gyro_bias_dps[1] += a * (gy_dps - self.gyro_bias_dps[1])
            self.gyro_bias_dps[2] += a * (gz_dps - self.gyro_bias_dps[2])
        else:
            self.is_stationary = False
            a_curr = [
                0.0 if abs(lx) < self.lin_acc_deadband_mps2 else lx,
                0.0 if abs(ly) < self.lin_acc_deadband_mps2 else ly,
                0.0 if abs(lz) < self.lin_acc_deadband_mps2 else lz,
            ]
            self.acc_world_mps2 = a_curr
            damp = max(0.0, 1.0 - self.vel_damping_per_s * dt) if self.vel_damping_per_s > 0.0 else 1.0
            for i in range(3):
                v_prev = self.vel_mps[i]
                v_new = (v_prev + 0.5 * (self._prev_acc_mps2[i] + a_curr[i]) * dt) * damp
                self.pos_m[i] += 0.5 * (v_prev + v_new) * dt
                self.vel_mps[i] = v_new
            self._prev_acc_mps2 = a_curr

        # 7. Barometer Z-height fusion (bounds vertical double-integration drift)
        if self.baro_alt_m is not None:
            self.pos_m[2] += self.baro_z_gain * (self.baro_alt_m - self.pos_m[2])

        return self.snapshot()

    def snapshot(self) -> dict:
        px, py, pz = self.pos_m
        vx, vy, vz = self.vel_mps
        return {
            "calibrated": self.calibrated,
            "calib_count": self._calib_count,
            "calib_total": self.calib_samples,
            "roll": self.roll_deg,
            "pitch": self.pitch_deg,
            "yaw": _wrap_deg(self.yaw_deg - self.yaw_offset_deg),
            "yaw_abs": self.yaw_deg,
            "x_cm": px * 100.0,
            "y_cm": py * 100.0,
            "z_cm": pz * 100.0,
            "baro_z_cm": (self.baro_alt_m * 100.0) if self.baro_alt_m is not None else math.nan,
            "dist_cm": math.sqrt(px * px + py * py + pz * pz) * 100.0,
            "speed_mps": math.sqrt(vx * vx + vy * vy + vz * vz),
            "stationary": self.is_stationary,
            "mag_active": self.mag_active,
            "mag_disturbed": self.mag_disturbed,
            "mag_calibrating": self.mag_calibrating,
            "mag_calibrated": self.mag_calibrated,
            "mag_cal_samples": self._mag_cal_samples,
            "mag_norm_ut": self.mag_norm_ut,
            "baro_active": self.baro_active,
            "acc_world": tuple(self.acc_world_mps2),
            "gyro_bias_dps": tuple(self.gyro_bias_dps),
        }
