from machine import Pin, I2C, PWM
from i2c_lcd import I2cLcd
import time

# ── Hardware ──────────────────────────────────────────────
i2c       = I2C(0, scl=Pin(5), sda=Pin(4), freq=100000)
lcd       = I2cLcd(i2c, 0x27, 2, 16)
sig       = Pin(14)  # shared trigger/echo pin for HC-SR04 (direction flips each measurement)
btn_power = Pin(6, Pin.IN, Pin.PULL_UP)
btn_up    = Pin(7, Pin.IN, Pin.PULL_UP)
btn_down  = Pin(8, Pin.IN, Pin.PULL_UP)
fan_pwm   = PWM(Pin(15), freq=25000)  # 25 kHz keeps PWM above human hearing; lower freqs produce an audible whine
servo_pwm = PWM(Pin(16), freq=50)     # servos expect exactly 50 Hz (20 ms period); higher freqs can damage them

# ── Constants ─────────────────────────────────────────────
MLX_ADDR       = 0x5A
MLX_AMB        = 0x06
MLX_OBJ        = 0x07
BL             = 0x08  # bit 3 of the PCF8574 I2C expander on the LCD module is wired to the backlight transistor

LONG_PRESS_MS  = 1000  # hold power button this long to trigger back/power-off

MENU_ITEMS     = ['Speed', 'Oscillate', 'Smart Heat', 'Follow Me', 'Auto Sleep']
OSC_LABELS     = ['Off', 'Narrow 30', 'Wide  90', 'Full 180']
OSC_RANGE      = [0, 30, 90, 180]  # parallel to OSC_LABELS: half-sweep in degrees
AUTO_SLEEP_OPT = [0, 5, 10, 30]   # minutes; 0 means disabled

SCAN_STEPS     = 13      # covers 0–180 deg in 15-deg increments
SCAN_SETTLE_MS = 300     # MLX90614 has thermal inertia; wait this long after moving before reading temp
FOLLOW_SETTLE  = 200     # ultrasonic responds instantly — only need mechanical servo settle time
PRESENCE_CM    = 150     # beyond this distance the sensor likely isn't seeing a person
HISTORY_SIZE   = 5

SERVO_MIN_US   = 500
SERVO_MAX_US   = 2500
SERVO_PERIOD   = 20000   # microseconds per cycle at 50 Hz

OSC_STEP       = 3       # degrees advanced per oscillation tick
OSC_TICK_MS    = 80      # ~12 ticks/sec gives smooth motion without hammering the servo

# ── State ─────────────────────────────────────────────────
system_on      = True
app_mode       = 'DISPLAY'
display_mode   = 0        # 0 = Temperature, 1 = Distance, 2 = Motion
menu_cursor    = 0

fan_speed      = 3        # 1–5; applied to PWM on confirm
oscillate_idx  = 0        # index into OSC_LABELS / OSC_RANGE
auto_sleep_idx = 0        # index into AUTO_SLEEP_OPT

servo_angle    = 90       # current physical angle; centre = 90 deg
servo_dir      = 1        # +1 sweeping right, -1 sweeping left
last_osc_ms    = 0

# Smart Heat scan state — scan_settle_ms == 0 means servo hasn't moved yet for this step
scan_step      = 0
scan_data      = []
smart_angle    = 90
last_scan_ms   = 0
scan_settle_ms = 0

# Follow Me scan state — cleared every full sweep so stale readings don't accumulate
follow_step      = 0
follow_data      = []
follow_angle     = 90
follow_settle_ms = 0
follow_last_dist = None   # last measured distance to target; persists between sweeps for display

# Motion detection — exponential baseline so static furniture doesn't trigger movement
history       = []
baseline      = None
last_presence = time.ticks_ms()

# Button edge detection — prev_* stores last loop's reading; power_down_at times the hold
prev_power    = 1
prev_up       = 1
prev_down     = 1
power_down_at = 0         # ticks_ms when power button went LOW; compared on release

current_backlight = None  # guards against redundant I2C writes to the backlight
last_line1 = ""
last_line2 = ""

# ── Functions ─────────────────────────────────────────────

def set_backlight(state):
    # The lcd library doesn't expose backlight control, so we write directly
    # to the PCF8574 I2C expander chip that the LCD module uses.
    global current_backlight
    if state != current_backlight:
        lcd.i2c.writeto(lcd.addr, bytes([BL if state else 0x00]))
        current_backlight = state

def pad16(s):
    return (s + " " * 16)[:16]

def read_temp(reg):
    data = i2c.readfrom_mem(MLX_ADDR, reg, 2)
    raw  = (data[1] << 8) | data[0]
    return raw * 0.02 - 273.15  # MLX raw unit is 0.02 K; offset converts Kelvin → Celsius

def get_distance():
    # HC-SR04 single-pin wiring: switch pin to OUT to send the trigger pulse,
    # then switch to IN to listen for the echo.
    sig.init(Pin.OUT)
    sig.low()
    time.sleep_us(2)
    sig.high()
    time.sleep_us(10)
    sig.low()
    sig.init(Pin.IN)

    # ticks_diff used throughout instead of direct comparison because ticks_us()
    # is a 32-bit counter that wraps; plain > gives wrong results at rollover.
    start   = time.ticks_us()
    timeout = 30000  # 30 ms → ~5 m max range; beyond that nothing is detected
    while sig.value() == 0:
        if time.ticks_diff(time.ticks_us(), start) > timeout:
            return None
    t0 = time.ticks_us()
    while sig.value() == 1:
        if time.ticks_diff(time.ticks_us(), start) > timeout:
            return None
    return time.ticks_diff(time.ticks_us(), t0) * 0.0343 / 2  # speed of sound / 2 (round trip)

def update_display(l1, l2):
    # Only write lines that changed — rewriting unchanged content causes visible
    # flicker because each character write takes ~40 µs on the LCD controller.
    global last_line1, last_line2
    l1 = pad16(l1)
    l2 = pad16(l2)
    if l1 != last_line1:
        lcd.move_to(0, 0)
        lcd.putstr(l1)
        last_line1 = l1
    if l2 != last_line2:
        lcd.move_to(0, 1)  # (col, row) — swap to move_to(1, 0) if your library uses (row, col)
        lcd.putstr(l2)
        last_line2 = l2

def set_servo(angle):
    angle    = max(0, min(180, angle))
    # Integer arithmetic throughout to avoid soft-float precision drift on the M0+ core.
    pulse_us = SERVO_MIN_US + angle * (SERVO_MAX_US - SERVO_MIN_US) // 180
    servo_pwm.duty_u16(pulse_us * 65535 // SERVO_PERIOD)

def set_fan_speed(level):
    if level == 0:
        fan_pwm.duty_u16(0)
        return
    # lo=20000 is ~30% duty cycle, the practical stall floor for most brushless fans.
    # Going lower just causes the motor to stop rather than spin slower.
    lo, hi = 20000, 65535
    fan_pwm.duty_u16(lo + (level - 1) * (hi - lo) // 4)

def draw_speed_bar(level):
    # Produces e.g. "[======    ] 3" — 2 chars filled per level, 10 chars total bar
    filled = level * 2
    return "[{}] {}".format("=" * filled + " " * (10 - filled), level)

def run_oscillate_tick():
    # Called every main loop iteration; rate-limited by OSC_TICK_MS so the actual
    # sweep speed is independent of how fast the main loop runs.
    global servo_angle, servo_dir, last_osc_ms
    half = OSC_RANGE[oscillate_idx] // 2
    if half == 0:
        if servo_angle != 90:
            servo_angle = 90
            set_servo(90)
        return
    now = time.ticks_ms()
    if time.ticks_diff(now, last_osc_ms) < OSC_TICK_MS:
        return
    lo, hi = 90 - half, 90 + half
    servo_angle += servo_dir * OSC_STEP
    if servo_angle >= hi:
        servo_angle = hi
        servo_dir   = -1
    elif servo_angle <= lo:
        servo_angle = lo
        servo_dir   = 1
    set_servo(servo_angle)
    last_osc_ms = now

def run_smart_heat_step():
    # Non-blocking: takes at most one action per call so the main loop — and
    # therefore button polling — is never blocked during the ~4-second scan.
    # scan_settle_ms == 0 is a sentinel meaning "servo hasn't moved yet for this step".
    global scan_step, scan_data, smart_angle, last_scan_ms, scan_settle_ms
    now = time.ticks_ms()
    if scan_step < SCAN_STEPS:
        if scan_settle_ms == 0:
            set_servo(scan_step * 15)
            scan_settle_ms = now        # start settle timer
        elif time.ticks_diff(now, scan_settle_ms) >= SCAN_SETTLE_MS:
            scan_data.append((scan_step * 15, read_temp(MLX_OBJ)))
            scan_step     += 1
            scan_settle_ms = 0          # arm for next step
        return False
    else:
        if scan_data:
            smart_angle = max(scan_data, key=lambda x: x[1])[0]
        set_servo(smart_angle)
        scan_data, scan_step, scan_settle_ms = [], 0, 0
        last_scan_ms = now
        return True

def run_follow_me_step():
    # Sweeps the room and locks the fan on the closest detected object.
    # follow_data is cleared every cycle so stale readings from a previous sweep
    # don't skew the nearest-target calculation.
    global follow_step, follow_data, follow_angle, follow_settle_ms, follow_last_dist
    now = time.ticks_ms()
    if follow_step < SCAN_STEPS:
        if follow_settle_ms == 0:
            set_servo(follow_step * 15)
            follow_settle_ms = now
        elif time.ticks_diff(now, follow_settle_ms) >= FOLLOW_SETTLE:
            dist = get_distance()
            if dist is not None:
                follow_data.append((follow_step * 15, dist))
                follow_last_dist = dist
            follow_step     += 1
            follow_settle_ms = 0
    else:
        if follow_data:
            angle, dist      = min(follow_data, key=lambda x: x[1])
            follow_angle     = angle
            follow_last_dist = dist
            # Proximity-adaptive speed: close = gentle breeze, far = full power.
            # Feels natural — lean toward the fan to soften it, lean back to boost it.
            set_fan_speed(1 if dist < 40 else 3 if dist < 80 else 5)
        set_servo(follow_angle)
        follow_data, follow_step, follow_settle_ms = [], 0, 0

def check_auto_sleep(dist):
    global system_on, last_presence
    if auto_sleep_idx == 0:
        return
    if dist is not None and dist < PRESENCE_CM:
        last_presence = time.ticks_ms()
    if time.ticks_diff(time.ticks_ms(), last_presence) > AUTO_SLEEP_OPT[auto_sleep_idx] * 60000:
        system_on = False

# ── Startup ───────────────────────────────────────────────
time.sleep(2)  # I2C devices need time to come up before the first write
set_servo(90)
set_fan_speed(fan_speed)
set_backlight(True)

# ── Main loop ─────────────────────────────────────────────
while True:
    try:
        p = btn_power.value()
        u = btn_up.value()
        d = btn_down.value()

        # Power press is classified on RELEASE, not press, because long vs. short
        # can only be determined once the button comes back up.
        power_press = None
        if prev_power == 1 and p == 0:
            power_down_at = time.ticks_ms()    # start timing the hold
        if prev_power == 0 and p == 1:
            elapsed     = time.ticks_diff(time.ticks_ms(), power_down_at)
            power_press = 'long' if elapsed >= LONG_PRESS_MS else 'short'

        up_pressed, down_pressed = False, False
        if prev_up == 1 and u == 0:
            time.sleep_ms(20)           # re-read after 20 ms to reject contact bounce
            if btn_up.value() == 0:
                up_pressed = True
        if prev_down == 1 and d == 0:
            time.sleep_ms(20)
            if btn_down.value() == 0:
                down_pressed = True

        prev_power, prev_up, prev_down = p, u, d

        # ── System off ────────────────────────────────────
        if not system_on:
            set_fan_speed(0)
            set_backlight(False)
            update_display("System OFF", "Press to wake")
            if power_press == 'short':
                system_on     = True
                last_presence = time.ticks_ms()  # reset so auto-sleep doesn't fire immediately on wake
                set_backlight(True)
                set_fan_speed(fan_speed)
                app_mode = 'DISPLAY'
            time.sleep_ms(100)
            continue

        set_backlight(True)

        # ── DISPLAY ───────────────────────────────────────
        if app_mode == 'DISPLAY':
            ambient = read_temp(MLX_AMB)
            obj     = read_temp(MLX_OBJ)
            dist    = get_distance()

            if dist is not None:
                history.append(dist)
                if len(history) > HISTORY_SIZE:
                    history.pop(0)
                avg = sum(history) / len(history)
                if baseline is None:
                    baseline = avg
                # 4 cm threshold: large enough to ignore sensor noise (~1–2 cm),
                # small enough to catch any real movement.
                movement = abs(avg - baseline) > 4
                # Exponential moving average (α=0.1): baseline drifts slowly with
                # the static environment so furniture repositioning doesn't stay
                # flagged as motion forever.
                baseline = baseline * 0.9 + avg * 0.1
            else:
                avg = None
                movement = False

            check_auto_sleep(dist)
            run_oscillate_tick()

            if up_pressed:
                display_mode = (display_mode + 1) % 3
            if down_pressed:
                display_mode = (display_mode - 1) % 3
            if power_press == 'short':
                app_mode = 'MENU'
            elif power_press == 'long':
                system_on = False

            if display_mode == 0:
                update_display("Temperature", "{:.1f}C {:.1f}C".format(ambient, obj))
            elif display_mode == 1:
                update_display("Distance",
                               "No obj" if avg is None else "{:.0f} cm".format(avg))
            else:
                update_display("Motion",
                               "No obj" if avg is None else ("MOVING" if movement else "Stable"))

        # ── MENU ──────────────────────────────────────────
        elif app_mode == 'MENU':
            if up_pressed:
                menu_cursor = (menu_cursor - 1) % len(MENU_ITEMS)
            if down_pressed:
                menu_cursor = (menu_cursor + 1) % len(MENU_ITEMS)
            if power_press == 'long':
                app_mode = 'DISPLAY'
            elif power_press == 'short':
                item = MENU_ITEMS[menu_cursor]
                if item == 'Speed':
                    app_mode = 'SPEED'
                elif item == 'Oscillate':
                    app_mode = 'OSCILLATE'
                elif item == 'Smart Heat':
                    # Reset scan state so entering the mode always triggers a fresh scan
                    scan_step, scan_data, scan_settle_ms, last_scan_ms = 0, [], 0, 0
                    app_mode = 'SMART_HEAT'
                elif item == 'Follow Me':
                    follow_step, follow_data, follow_settle_ms, follow_last_dist = 0, [], 0, None
                    app_mode = 'FOLLOW_ME'
                elif item == 'Auto Sleep':
                    app_mode = 'AUTO_SLEEP'
            update_display("Menu", MENU_ITEMS[menu_cursor])

        # ── SPEED ─────────────────────────────────────────
        elif app_mode == 'SPEED':
            if up_pressed:
                fan_speed = min(5, fan_speed + 1)
            if down_pressed:
                fan_speed = max(1, fan_speed - 1)
            if power_press in ('short', 'long'):
                set_fan_speed(fan_speed)  # apply on any exit so either button confirms
                app_mode = 'MENU'
            update_display("Fan Speed", draw_speed_bar(fan_speed))

        # ── OSCILLATE ─────────────────────────────────────
        elif app_mode == 'OSCILLATE':
            if up_pressed:
                oscillate_idx = (oscillate_idx + 1) % len(OSC_LABELS)
            if down_pressed:
                oscillate_idx = (oscillate_idx - 1) % len(OSC_LABELS)
            if power_press in ('short', 'long'):
                servo_angle, servo_dir = 90, 1  # return to centre so next entry starts from middle
                set_servo(90)
                app_mode = 'MENU'
            update_display("Oscillate", OSC_LABELS[oscillate_idx])

        # ── SMART HEAT ────────────────────────────────────
        elif app_mode == 'SMART_HEAT':
            if power_press is not None:
                set_servo(90)
                app_mode = 'MENU'
            else:
                now       = time.ticks_ms()
                need_scan = last_scan_ms == 0 or time.ticks_diff(now, last_scan_ms) > 30000
                if scan_step > 0 or need_scan:
                    done = run_smart_heat_step()
                    if not done:
                        update_display("Smart Heat",
                                       "Scan {}/{}".format(scan_step, SCAN_STEPS))
                    else:
                        update_display("Smart Heat", "Aim: {}deg".format(smart_angle))
                else:
                    update_display("Smart Heat", "Aim: {}deg".format(smart_angle))

        # ── FOLLOW ME ─────────────────────────────────────
        elif app_mode == 'FOLLOW_ME':
            if power_press is not None:
                set_servo(90)
                set_fan_speed(fan_speed)  # restore user preset; Follow Me overrides speed
                app_mode = 'MENU'
            else:
                run_follow_me_step()
                check_auto_sleep(follow_last_dist)
                if follow_last_dist is not None:
                    spd = 1 if follow_last_dist < 40 else 3 if follow_last_dist < 80 else 5
                    update_display("Follow Me",
                                   "{:.0f}cm spd:{}".format(follow_last_dist, spd))

        # ── AUTO SLEEP ────────────────────────────────────
        elif app_mode == 'AUTO_SLEEP':
            if up_pressed:
                auto_sleep_idx = (auto_sleep_idx + 1) % len(AUTO_SLEEP_OPT)
            if down_pressed:
                auto_sleep_idx = (auto_sleep_idx - 1) % len(AUTO_SLEEP_OPT)
            if power_press in ('short', 'long'):
                last_presence = time.ticks_ms()  # reset timer so timeout counts from now
                app_mode = 'MENU'
            val = AUTO_SLEEP_OPT[auto_sleep_idx]
            update_display("Auto Sleep", "Off" if val == 0 else "{} min".format(val))

        time.sleep_ms(100)

    except Exception as e:
        lcd.clear()
        lcd.putstr("Error")
        print(e)
        time.sleep(2)
