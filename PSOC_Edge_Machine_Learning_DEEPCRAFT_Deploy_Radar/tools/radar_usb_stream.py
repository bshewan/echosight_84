import gc, time, machine

MB = 0x262FC000
M_INIT = 0xCAFE0001
M_ACT = 0x52414452
F_IMU = 1 << 8
F_TEMP = 1 << 9
F_MAG = 1 << 10
F_BARO = 1 << 11
F_FIFO = 1 << 12
F_BTN = 1 << 13
ACC_S = 16384.0
GYR_S = 16.384
MIN_MS = 33  # ~30 Hz max

m32 = machine.mem32


def s32(v):
    v &= 0xFFFFFFFF
    return v - 0x100000000 if (v & 0x80000000) else v


def s16(v):
    v &= 0xFFFF
    return v - 0x10000 if (v & 0x8000) else v


def start_cm55():
    mg = m32[MB] & 0xFFFFFFFF
    if mg == M_INIT or mg == M_ACT:
        return
    try:
        from machine import IPC
        IPC().enable_core(IPC.CM55)
    except ValueError:
        pass
    except Exception as e:
        print("WARN:", e)


def read_mb():
    for _ in range(4):
        fe = m32[MB + 4] & 0xFFFFFFFF
        mg = m32[MB] & 0xFFFFFFFF
        bd = m32[MB + 8] & 0xFFFFFFFF
        mag = m32[MB + 12] & 0xFFFFFFFF
        az = s32(m32[MB + 16])
        flg = m32[MB + 24] & 0xFFFFFFFF
        vel = s32(m32[MB + 32])
        el = s32(m32[MB + 36])
        ds = m32[MB + 44] & 0xFFFFFFFF
        axy = m32[MB + 48] & 0xFFFFFFFF
        azt = m32[MB + 52] & 0xFFFFFFFF
        gxy = m32[MB + 56] & 0xFFFFFFFF
        gzr = m32[MB + 60] & 0xFFFFFFFF
        mxy = m32[MB + 64] & 0xFFFFFFFF
        mzt = m32[MB + 68] & 0xFFFFFFFF
        bp = m32[MB + 72] & 0xFFFFFFFF
        bt = s32(m32[MB + 76])
        ififo = m32[MB + 80] & 0xFFFFFFFF
        bcnt = m32[MB + 84] & 0xFFFFFFFF
        sb = m32[MB + 28] & 0xFFFFFFFF
        if fe == sb and mg == M_ACT:
            return fe, bd, mag, az, flg, vel, el, ds, axy, azt, gxy, gzr, mxy, mzt, bp, bt, ififo, bcnt
    return None


def main():
    start_cm55()
    gc.collect()
    last_f = None
    last_b = None
    last_t = time.ticks_add(time.ticks_ms(), -MIN_MS)
    while True:
        snap = read_mb()
        if snap is None:
            time.sleep_ms(5)
            continue
        fe, bd, mag, az, flg, vel, el, ds, axy, azt, gxy, gzr, mxy, mzt, bp, bt, ififo, bcnt = snap
        if fe == last_f:
            time.sleep_ms(2)
            continue
        now = time.ticks_ms()
        if time.ticks_diff(now, last_t) < MIN_MS:
            time.sleep_ms(2)
            continue
        last_f = fe
        last_t = now
        if last_b is None:
            last_b = bcnt
        elif bcnt != last_b:
            last_b = bcnt
            print("BTN,{},{}".format(bcnt, 1 if (flg & F_BTN) else 0))
        print("RADAR,{:.1f},{:.1f},{},{},{:.1f},{:.1f},0x{:x}".format(
            (bd & 0xFFFF) / 10.0, az / 10.0, mag, vel, el / 10.0, (ds & 0xFFFF) / 10.0, flg
        ))
        if flg & F_IMU:
            t = "{:.1f}".format(23.0 + s16(azt >> 16) / 512.0) if (flg & F_TEMP) else "nan"
            if flg & F_FIFO:
                dt_s = ((ififo >> 16) & 0xFFFF) / 100000.0
                fn = ififo & 0xFFFF
                print("IMU,{:.3f},{:.3f},{:.3f},{:.2f},{:.2f},{:.2f},{},{:.4f},{}".format(
                    s16(axy) / ACC_S, s16(axy >> 16) / ACC_S, s16(azt) / ACC_S,
                    s16(gxy) / GYR_S, s16(gxy >> 16) / GYR_S, s16(gzr) / GYR_S, t, dt_s, fn
                ))
            else:
                print("IMU,{:.3f},{:.3f},{:.3f},{:.2f},{:.2f},{:.2f},{}".format(
                    s16(axy) / ACC_S, s16(axy >> 16) / ACC_S, s16(azt) / ACC_S,
                    s16(gxy) / GYR_S, s16(gxy >> 16) / GYR_S, s16(gzr) / GYR_S, t
                ))
        if flg & F_MAG:
            print("MAG,{:.1f},{:.1f},{:.1f},{:.1f}".format(
                s16(mxy) / 10.0, s16(mxy >> 16) / 10.0, s16(mzt) / 10.0, s16(mzt >> 16) / 10.0
            ))
        if flg & F_BARO:
            print("BARO,{:.1f},{:.2f}".format(bp / 10.0, bt / 100.0))


main()
