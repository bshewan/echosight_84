import gc, time
from machine import Pin

_b = Pin('P7_0', Pin.IN, Pin.PULL_UP)
print("\n[SAFE STARTUP] Press SW1 within 4s...")
_t = time.ticks_ms()
_g = False
while time.ticks_diff(time.ticks_ms(), _t) < 4000:
    if _b.value() == 0:
        time.sleep_ms(50)
        if _b.value() == 0:
            _g = True
            break
    time.sleep_ms(20)
del _b, _t
gc.collect()
if _g:
    del _g
    gc.collect()
    import app
else:
    del _g
    print("[SAFE STARTUP] REPL ready.")