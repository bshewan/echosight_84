import gc, math, time, machine
from machine import IPC, Pin, SPI, PWM, UART
from micropython import const

RADAR_ADDR = 0x262FC000
MAX_CM = 120.0
MIRROR_X = False

def cm55_alive(wait_ms=100):
    if (machine.mem32[RADAR_ADDR] & 0xFFFFFFFF) != 0x52414452:
        return False
    f0 = machine.mem32[RADAR_ADDR + 4] & 0xFFFFFFFF
    time.sleep_ms(wait_ms)
    return (machine.mem32[RADAR_ADDR + 4] & 0xFFFFFFFF) != f0

if not cm55_alive():
    try:
        ipc = IPC(); ipc.init(); ipc.enable_core(IPC.CM55)
    except ValueError:
        pass
while not cm55_alive(80):
    pass

CX = const(120)
CY = const(180)
RAD = const(128)
ROTATION = const(270)

CRT_BG      = const(0x0820)
CRT_BEZEL   = const(0x6960)
GRID_DIM    = const(0x7980)
GRID_BRIGHT = const(0xD320)
AMBER_HUD   = const(0xFD20)
AMBER_DIM   = const(0x9220)
BLIP_CORE   = const(0xFF98)
BLIP_GLOW   = const(0xFC20)
TRAIL_COL   = (0xFC80, 0xDB60, 0xAA80, 0x81A0, 0x5900, 0x38A0, 0x2040)

spi = SPI(
    baudrate=40_000_000, polarity=0, phase=0, bits=8, firstbit=SPI.MSB,
    sck=Pin('P17_2'), mosi=Pin('P17_3'), miso=Pin('P17_5'),
)
dc  = Pin('P16_7', Pin.OUT, value=0)
cs  = Pin('P16_5', Pin.OUT, value=1)
rst = Pin('P16_6', Pin.OUT, value=1)
bl  = Pin('P17_4', Pin.OUT, value=1)

_INIT = (
    b'\xEF\x00\xEB\x01\x14\xFE\x00\xEF\x00\xEB\x01\x14\x84\x01\x40\x85\x01\xFF'
    b'\x86\x01\xFF\x87\x01\xFF\x88\x01\x0A\x89\x01\x21\x8A\x01\x00\x8B\x01\x80'
    b'\x8C\x01\x01\x8D\x01\x01\x8E\x01\xFF\x8F\x01\xFF\xB6\x02\x00\x20\x36\x01\x08'
    b'\x3A\x01\x05\x90\x04\x08\x08\x08\x08\xBD\x01\x06\xBC\x01\x00\xFF\x03\x60\x01\x04'
    b'\xC3\x01\x13\xC4\x01\x13\xC9\x01\x22\xBE\x01\x11\xE1\x02\x10\x0E\xDF\x03\x21\x0C\x02'
    b'\xF0\x06\x45\x09\x08\x08\x26\x2A\xF1\x06\x43\x70\x72\x36\x37\x6F'
    b'\xF2\x06\x45\x09\x08\x08\x26\x2A\xF3\x06\x43\x70\x72\x36\x37\x6F'
    b'\xED\x02\x1B\x0B\xAE\x01\x77\xCD\x01\x63\x70\x09\x07\x07\x04\x0E\x0F\x09\x07\x08\x03'
    b'\xE8\x01\x34\x62\x0C\x18\x0D\x71\xED\x70\x70\x18\x0F\x71\xEF\x70\x70'
    b'\x63\x0C\x18\x11\x71\xF1\x70\x70\x18\x13\x71\xF3\x70\x70'
    b'\x64\x07\x28\x29\xF1\x01\xF1\x00\x07\x66\x0A\x3C\x00\xCD\x67\x45\x45\x10\x00\x00\x00'
    b'\x67\x0A\x00\x3C\x00\x00\x00\x01\x54\x10\x32\x98\x74\x07\x10\x85\x80\x00\x00\x4E\x00'
    b'\x98\x02\x3E\x07\x35\x00\x21\x00'
)

_FCHR = " +-0123456789ACGHIMNORTWZo.:L"
_FDAT = (
    b'\x00\x00\x00\x00\x00\x08\x08\x3E\x08\x08\x08\x08\x08\x08\x08'
    b'\x3E\x51\x49\x45\x3E\x00\x42\x7F\x40\x00\x42\x61\x51\x49\x46'
    b'\x21\x41\x45\x4B\x31\x18\x14\x12\x7F\x10\x27\x45\x45\x45\x39'
    b'\x3C\x4A\x49\x49\x30\x01\x71\x09\x05\x03\x36\x49\x49\x49\x36'
    b'\x06\x49\x49\x29\x1E\x7E\x11\x11\x11\x7E\x3E\x41\x41\x41\x22'
    b'\x3E\x41\x49\x49\x7A\x7F\x08\x08\x08\x7F\x00\x41\x7F\x41\x00'
    b'\x7F\x02\x0C\x02\x7F\x7F\x04\x08\x10\x7F\x3E\x41\x41\x41\x3E'
    b'\x7F\x09\x19\x29\x46\x01\x01\x7F\x01\x01\x3F\x40\x38\x40\x3F'
    b'\x61\x51\x49\x45\x43\x00\x06\x09\x06\x00'
    b'\x00\x60\x60\x00\x00\x00\x36\x36\x00\x00\x7F\x40\x40\x40\x40'
)

_cmd = bytearray(1)
_win = bytearray(4)
_px  = bytearray(2)
_blk = bytearray(480)
_mv  = memoryview(_blk)
_MADCTL = {0: b'\x08', 90: b'\x68', 180: b'\xC8', 270: b'\xA8'}

def wcmd(c, d=None):
    _cmd[0] = c
    cs.value(0); dc.value(0); spi.write(_cmd)
    if d:
        dc.value(1); spi.write(d)
    cs.value(1)

def set_win(x0, y0, x1, y1):
    _win[0] = x0 >> 8; _win[1] = x0 & 0xFF
    _win[2] = x1 >> 8; _win[3] = x1 & 0xFF
    wcmd(0x2A, _win)
    _win[0] = y0 >> 8; _win[1] = y0 & 0xFF
    _win[2] = y1 >> 8; _win[3] = y1 & 0xFF
    wcmd(0x2B, _win)
    wcmd(0x2C)

def fill_rect(x, y, w, h, col):
    if w <= 0 or h <= 0 or x >= 240 or y >= 240: return
    if x < 0: w += x; x = 0
    if y < 0: h += y; y = 0
    if x + w > 240: w = 240 - x
    if y + h > 240: h = 240 - y
    set_win(x, y, x + w - 1, y + h - 1)
    hi, lo = col >> 8, col & 0xFF
    tot = w * h
    n = min(tot, 240)
    for i in range(0, n * 2, 2):
        _blk[i] = hi; _blk[i + 1] = lo
    cs.value(0); dc.value(1)
    while tot > 0:
        c = min(tot, 240)
        spi.write(_mv[:c * 2])
        tot -= c
    cs.value(1)

def pixel(x, y, col):
    if 0 <= x < 240 and 0 <= y < 240:
        set_win(x, y, x, y)
        _px[0] = col >> 8; _px[1] = col & 0xFF
        cs.value(0); dc.value(1); spi.write(_px); cs.value(1)

def draw_dot(x, y, r, col):
    if r <= 2:
        fill_rect(x - r, y - r, r * 2 + 1, r * 2 + 1, col)
    else:
        k = r - 2
        fill_rect(x - r, y - k, r * 2 + 1, k * 2 + 1, col)
        fill_rect(x - k, y - r, k * 2 + 1, r * 2 + 1, col)

def blit_char(x, y, ch, col, bg, sc):
    idx = _FCHR.find(ch)
    off = (idx if idx >= 0 else 0) * 5
    f_hi, f_lo = col >> 8, col & 0xFF
    b_hi, b_lo = bg >> 8, bg & 0xFF
    p = 0
    for r in range(7):
        mask = 1 << r
        for _ in range(sc):
            for c in range(5):
                hi, lo = (f_hi, f_lo) if (_FDAT[off + c] & mask) else (b_hi, b_lo)
                for _ in range(sc):
                    _blk[p] = hi; _blk[p + 1] = lo; p += 2
            for _ in range(sc):
                _blk[p] = b_hi; _blk[p + 1] = b_lo; p += 2
    set_win(x, y, x + 6 * sc - 1, y + 7 * sc - 1)
    cs.value(0); dc.value(1); spi.write(_mv[:p]); cs.value(1)

def draw_text(x, y, txt, col, bg=CRT_BG, sc=1, prev=""):
    for i, ch in enumerate(txt):
        if i >= len(prev) or prev[i] != ch:
            blit_char(x + i * 6 * sc, y, ch, col, bg, sc)

def draw_reticle(x, y, col):
    fill_rect(x - 9, y, 3, 1, col)
    fill_rect(x + 7, y, 3, 1, col)
    fill_rect(x, y - 9, 1, 3, col)
    fill_rect(x, y + 7, 1, 3, col)

_GRID = bytearray()
for frac in (0.25, 0.5, 0.75, 1.0):
    rp = int(RAD * frac)
    sd = 6 if frac < 0.5 else 3
    for deg in range(-65, 66, sd):
        rd = math.radians(deg)
        x = int(CX + rp * math.sin(rd))
        y = int(CY - rp * math.cos(rd))
        if 0 <= x < 240 and 0 <= y < 240:
            _GRID.append(x); _GRID.append(y)

for deg in (-60, -30, 0, 30, 60):
    rd = math.radians(deg)
    sn, cs_ = math.sin(rd), math.cos(rd)
    for r in range(6, RAD + 1, 4):
        x = int(CX + r * sn)
        y = int(CY - r * cs_)
        if 0 <= x < 240 and 0 <= y < 240:
            _GRID.append(x); _GRID.append(y)

def repair_grid(x0, y0, x1, y1):
    g = _GRID
    for i in range(0, len(g), 2):
        gx = g[i]; gy = g[i + 1]
        if x0 <= gx <= x1 and y0 <= gy <= y1:
            pixel(gx, gy, GRID_BRIGHT if gx == CX else GRID_DIM)
    if x0 <= CX + 3 and x1 >= CX - 3 and y0 <= CY + 3 and y1 >= CY - 3:
        draw_dot(CX, CY, 3, AMBER_HUD)

def init_screen():
    rst.value(1); time.sleep_ms(50)
    rst.value(0); time.sleep_ms(50)
    rst.value(1); time.sleep_ms(150)
    mv = memoryview(_INIT)
    i = 0
    while i < len(mv):
        n = mv[i + 1]
        wcmd(mv[i], mv[i + 2:i + 2 + n] if n else None)
        i += 2 + n
    wcmd(0x36, _MADCTL[ROTATION])
    wcmd(0x11); time.sleep_ms(120)
    wcmd(0x29); time.sleep_ms(20)
    fill_rect(0, 0, 240, 240, CRT_BG)
    for deg in range(0, 360, 2):
        r = math.radians(deg)
        pixel(int(120 + 117 * math.cos(r)), int(120 + 117 * math.sin(r)), CRT_BEZEL)
    draw_text(87, 16, "60GHZ CRT", AMBER_DIM, CRT_BG, 1)
    draw_text(72, 30, "L:  --- ", AMBER_DIM, CRT_BG, 2)
    fill_rect(48, 191, 144, 1, GRID_BRIGHT)
    repair_grid(0, 0, 239, 239)
    draw_text(60, 199, " WAIT CM55", AMBER_DIM, CRT_BG, 2)

haptic = PWM(Pin('P16_2'), freq=200, duty_u16=0)
_hap_duty = 0

def update_haptic(active, dist_cm, now_ms):
    global _hap_duty
    if not active:
        duty = 0
    elif dist_cm <= 35.0:
        duty = 62000
    else:
        frac = min(1.0, (dist_cm - 35.0) / 85.0)
        period = int(120 + frac * 400)
        duty = int(58000 - frac * 22000) if (now_ms % period) < int(period * 0.45) else 0
    if duty != _hap_duty:
        haptic.duty_u16(duty)
        _hap_duty = duty

def s32(v):
    v &= 0xFFFFFFFF
    return v - 0x100000000 if v >= 0x80000000 else v

init_screen()

# Inline M88B continuous-mode UART poller (fast mode; use 0x04/0x25 for auto)
luart = UART(10, baudrate=19200, bits=8, parity=None, stop=1,
             tx=Pin('P16_1'), rx=Pin('P16_0'), timeout=50, rxbuf=64)
_lbuf = b""
if luart.any():
    luart.read(luart.any())
luart.write(b'\xAA\x00\x00\x20\x00\x01\x00\x06\x27')

def poll_laser():
    global _lbuf
    n = luart.any()
    if n:
        _lbuf += luart.read(n)
        if len(_lbuf) > 52:
            _lbuf = _lbuf[-26:]
    dist = None
    while len(_lbuf) >= 13:
        if _lbuf[0] != 0xAA:
            _lbuf = _lbuf[1:]
            continue
        if _lbuf[4] == 0 and _lbuf[5] == 3 and (sum(_lbuf[1:12]) & 0xFF) == _lbuf[12]:
            dist = (_lbuf[6] << 24) | (_lbuf[7] << 16) | (_lbuf[8] << 8) | _lbuf[9]
            _lbuf = _lbuf[13:]
        else:
            _lbuf = _lbuf[1:]
    return dist

gc.collect()
print("Free heap:", gc.mem_free())

s_cm = s_deg = 0.0
last_f = None
last_ms = 0
last_hud = " WAIT CM55"
last_hcol = AMBER_DIM
last_lhud = "L:  --- "
last_lcol = AMBER_DIM
laser_ms = 0
last_head = None
trail = []

try:
    while True:
        now = time.ticks_ms()

        # 1. Always update M88B laser distance on the top HUD
        l_mm = poll_laser()
        if l_mm is not None:
            laser_ms = now
            lhud = f"L:{l_mm // 10:3d}CM " if l_mm < 1000 else f"L:{l_mm / 1000.0:5.2f}M"
            lcol = AMBER_HUD
        elif laser_ms and time.ticks_diff(now, laser_ms) > 1500:
            laser_ms = 0
            lhud, lcol = "L:  --- ", AMBER_DIM
        else:
            lhud, lcol = last_lhud, last_lcol

        if lhud != last_lhud or lcol != last_lcol:
            draw_text(72, 30, lhud, lcol, CRT_BG, 2, "" if lcol != last_lcol else last_lhud)
            last_lhud, last_lcol = lhud, lcol

        # 2. Radar-only haptic motor cadence (runs smoothly even between radar frames)
        motion_active = (last_ms != 0) and (time.ticks_diff(now, last_ms) <= 550)
        update_haptic(motion_active, s_cm, now)

        f = machine.mem32[RADAR_ADDR + 4] & 0xFFFFFFFF
        if f == last_f:
            time.sleep_ms(2)
            continue
        last_f = f

        d_mm = machine.mem32[RADAR_ADDR + 8] & 0xFFFF
        ang  = s32(machine.mem32[RADAR_ADDR + 16]) / 10.0

        if last_head:
            hx, hy = last_head
            fill_rect(hx - 9, hy - 9, 19, 19, CRT_BG)
            repair_grid(hx - 9, hy - 9, hx + 9, hy + 9)
            last_head = None

        popped = None
        if d_mm > 0:
            d_cm = d_mm / 10.0
            if time.ticks_diff(now, last_ms) > 500:
                s_cm, s_deg = d_cm, ang
            else:
                s_cm  = 0.65 * s_cm  + 0.35 * d_cm
                s_deg = 0.65 * s_deg + 0.35 * ang
            last_ms = now
            a = -s_deg if MIRROR_X else s_deg
            rp = min(RAD - 6, (s_cm / MAX_CM) * RAD)
            rd = math.radians(a)
            px = max(12, min(227, int(CX + rp * math.sin(rd))))
            py = max(54, min(181, int(CY - rp * math.cos(rd))))
            trail.insert(0, (px, py))
            if len(trail) > 7:
                popped = trail.pop()
            hud, hcol = f"{int(s_cm):3d}CM {int(s_deg):+3d}o", AMBER_HUD
        else:
            if time.ticks_diff(now, last_ms) > 550:
                if trail:
                    popped = trail.pop()
                hud, hcol = " NO MOTION", AMBER_DIM
            else:
                hud, hcol = last_hud, AMBER_HUD

        if popped:
            ox, oy = popped
            fill_rect(ox - 3, oy - 3, 7, 7, CRT_BG)
            repair_grid(ox - 3, oy - 3, ox + 3, oy + 3)

        for i in range(len(trail) - 1, 0, -1):
            tx, ty = trail[i]
            draw_dot(tx, ty, 3, TRAIL_COL[i])

        if trail and time.ticks_diff(now, last_ms) <= 550:
            lx, ly = trail[0]
            draw_dot(lx, ly, 5, BLIP_GLOW)
            draw_dot(lx, ly, 2, BLIP_CORE)
            draw_reticle(lx, ly, AMBER_HUD)
            last_head = (lx, ly)

        if hud != last_hud or hcol != last_hcol:
            draw_text(60, 199, hud, hcol, CRT_BG, 2, "" if hcol != last_hcol else last_hud)
            last_hud, last_hcol = hud, hcol

except KeyboardInterrupt:
    print("Stopped.")
finally:
    haptic.duty_u16(0)
    luart.write(b'\x58')
    spi.deinit()
