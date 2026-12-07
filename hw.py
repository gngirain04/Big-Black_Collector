# hw.py - hardware layer: drive boards and overcurrent, sonar, tape sensors,
# IR beacons, color sensor, servos, button and LED.

from machine import Pin, PWM, time_pulse_us
import machine
import time
from config import *

try:
    import micropython
    micropython.alloc_emergency_exception_buf(100)
except ImportError:
    pass


def since(t):
    return time.ticks_diff(time.ticks_ms(), t)


def side_of(left, right):
    return "BOTH" if left and right else "LEFT" if left else "RIGHT" if right else "CLEAR"


# ---- MOTORS ----
for gp in LEFT_BOARD[:4] + RIGHT_BOARD[:4] + (DRUM_PIN,):
    Pin(gp, Pin.OUT, value=0)


def pwm_out(gp):
    try:
        pin = Pin(gp, Pin.OUT, value=0, drive=Pin.DRIVE_3)
    except (AttributeError, TypeError, ValueError):
        pin = Pin(gp, Pin.OUT, value=0)
    p = PWM(pin)
    p.freq(PWM_HZ)
    p.duty_u16(0)
    return p


OFF, DIR_A, DIR_B, BRAKE = 0, 1, 2, 3


class Board:
    def __init__(self, name, pins, flip):
        hi1, lo1, hi2, lo2, ocp = pins
        self.name = name
        self.hi1 = Pin(hi1, Pin.OUT, value=0)
        self.hi2 = Pin(hi2, Pin.OUT, value=0)
        self.lo1 = pwm_out(lo1)
        self.lo2 = pwm_out(lo2)
        self.ocp = Pin(ocp, Pin.IN, Pin.PULL_UP)
        self.fwd, self.rev = (DIR_B, DIR_A) if flip else (DIR_A, DIR_B)
        self.mode = OFF
        self.target = 0.0
        self.actual = 0.0
        self.brake_until = None

    def all_off(self):
        self.lo1.duty_u16(0)
        self.lo2.duty_u16(0)
        self.hi1.value(0)
        self.hi2.value(0)
        self.mode = OFF

    def write(self, mode, duty=0):
        if fault[0] and mode != OFF:
            kill_all()
            return
        if mode != self.mode:
            self.all_off()
            if mode == OFF:
                return
            time.sleep_us(50)
            if mode == BRAKE:
                self.lo1.duty_u16(65535)
                self.lo2.duty_u16(65535)
                self.mode = BRAKE
                return
            if not drive_allowed():
                return
            (self.hi1 if mode == DIR_A else self.hi2).value(1)
            time.sleep_us(10)
            self.mode = mode
        (self.lo2 if mode == DIR_A else self.lo1).duty_u16(duty)
        if fault[0]:
            kill_all()

    def update(self, now, dt):
        if fault[0]:
            self.actual, self.brake_until = 0.0, None
            return
        if self.brake_until is not None:
            if time.ticks_diff(now, self.brake_until) < 0:
                return
            self.brake_until = None
            self.write(OFF)
        t, a = self.target, self.actual
        reversing = a != 0 and (t == 0 or (t > 0) != (a > 0))
        if reversing or abs(t) < abs(a):
            goal = 0.0 if reversing else t
            step = MAX_DUTY * dt / RAMP_DOWN_MS
            a = max(goal, a - step) if a > 0 else min(goal, a + step)
            if a == 0.0:
                self.actual = 0.0
                self.write(BRAKE)
                self.brake_until = time.ticks_add(now, BRAKE_MS)
                return
        elif abs(t) > abs(a):
            step = MAX_DUTY * dt / RAMP_UP_MS
            a = min(t, a + step) if t > 0 else max(t, a - step)
        self.actual = a
        if a == 0.0:
            if self.mode != OFF:
                self.write(OFF)
        else:
            self.write(self.fwd if a > 0 else self.rev, int(min(abs(a), MAX_DUTY) * 65535))


left = Board("LEFT", LEFT_BOARD, LEFT_FLIP)
right = Board("RIGHT", RIGHT_BOARD, RIGHT_FLIP)
drum = pwm_out(DRUM_PIN)
drum_fault_pin = Pin(DRUM_FAULT_PIN, Pin.IN, Pin.PULL_UP)


# ---- Overcurrent ----
fault = [0]
drum_tripped = [0]
glitches = [0, 0, 0]
glitch_start = [0, 0, 0]
trip_reason = [0]


def kill_all():
    left.all_off()
    right.all_off()
    drum.duty_u16(0)


def real_trip(pin, i):
    start = time.ticks_us()
    while time.ticks_diff(time.ticks_us(), start) < OCP_FILTER_US:
        if pin.value() == 0:
            now = time.ticks_us()
            if time.ticks_diff(now, glitch_start[i]) > 10000:
                glitch_start[i] = now
                glitches[i] = 0
            glitches[i] += 1
            if glitches[i] >= OCP_GLITCH_LIMIT:
                trip_reason[0] = 2
                return True
            return False
    trip_reason[0] = 1
    return True


def left_trip(pin):
    if real_trip(pin, 0):
        kill_all()
        if not fault[0]:
            fault[0] = 1


def right_trip(pin):
    if real_trip(pin, 1):
        kill_all()
        if not fault[0]:
            fault[0] = 2


def drum_trip(pin):
    if real_trip(pin, 2):
        drum.duty_u16(0)
        drum_tripped[0] = 1


SHARED_OCP = LEFT_BOARD[4] == RIGHT_BOARD[4]
left.ocp.irq(trigger=Pin.IRQ_RISING, handler=left_trip, hard=True)
if not SHARED_OCP:
    right.ocp.irq(trigger=Pin.IRQ_RISING, handler=right_trip, hard=True)


def fault_name():
    return "DRIVE" if SHARED_OCP else ("LEFT", "RIGHT")[fault[0] - 1]
drum_fault_pin.irq(trigger=Pin.IRQ_RISING, handler=drum_trip, hard=True)


def line_high(pin):
    if pin.value() == 0:
        return False
    time.sleep_us(OCP_FILTER_US)
    return pin.value() == 1


def drive_allowed():
    if not fault[0]:
        if line_high(left.ocp):
            fault[0] = 1
        elif line_high(right.ocp):
            fault[0] = 2
    if fault[0]:
        kill_all()
        return False
    return True


def clear_fault(new_round=True):
    global drum_retries, drum_off, drum_retry_at, trips, retry_at
    glitches[0] = glitches[1] = 0
    if new_round:
        trips, retry_at = 0, None
        glitches[2] = 0
        drum_tripped[0] = 0
        drum_retries, drum_off, drum_retry_at = 0, False, None
    if line_high(left.ocp) or line_high(right.ocp):
        return False
    fault[0] = 0
    return True


trips = 0
retry_at = None


def fault_check():
    global trips, retry_at
    if not fault[0]:
        return None
    if retry_at is None:
        if trips >= MAX_TRIPS:
            return fault_name()
        trips += 1
        retry_at = time.ticks_add(time.ticks_ms(), RETRY_MS)
        return "retry"
    if since(retry_at) < 0:
        return "retry"
    retry_at = None
    if clear_fault(new_round=False):
        return "retry"
    return fault_name()


# ---- Roller ----
drum_on = False
drum_speed = 0.0
drum_retries = 0
drum_retry_at = None
drum_off = False


def update_drum(now, dt):
    global drum_speed, drum_retries, drum_retry_at, drum_off
    if drum_tripped[0]:
        drum_tripped[0] = 0
        drum_speed = 0.0
        drum_retries += 1
        if drum_retries > MAX_RETRIES:
            drum_off = True
        else:
            drum_retry_at = time.ticks_add(now, RETRY_MS)
    if drum_retry_at is not None and time.ticks_diff(now, drum_retry_at) >= 0:
        drum_retry_at = None
    want = drum_on and not drum_off and drum_retry_at is None and not fault[0]
    if want and drum_speed == 0.0 and line_high(drum_fault_pin):
        drum_tripped[0] = 1
        want = False
    drum_speed = min(DRUM_SPEED, drum_speed + MAX_DUTY * dt / RAMP_UP_MS) if want else 0.0
    drum.duty_u16(int(drum_speed * 65535))


# ---- Driving ----
def drive(l, r):
    left.target = max(-MAX_DUTY, min(MAX_DUTY, l))
    right.target = max(-MAX_DUTY, min(MAX_DUTY, r))


def stop():
    drive(0, 0)


def quick_stop():
    for b in (left, right):
        b.target = 0.0
        if b.actual != 0.0:
            b.all_off()
            b.actual = 0.0
            b.brake_until = time.ticks_add(time.ticks_ms(), BRAKE_MS)


def stopped():
    return (left.actual == 0 and right.actual == 0
            and left.brake_until is None and right.brake_until is None)


# ---- Maneuvers ----
steps = []
step_goal = 0
step_done = 0.0
step_board = None
pause_since = None


def start_maneuver(new_steps):
    global steps
    steps = list(new_steps)
    next_step()


def next_step():
    global step_goal, step_done, step_board, pause_since
    if not steps:
        step_board = None
        step_goal = 0
        return False
    l, r, ms = steps.pop(0)
    drive(l, r)
    step_goal, step_done, pause_since = ms, 0.0, None
    if l == 0 and r == 0:
        step_board = "pause"
    else:
        step_board = left if abs(l) >= abs(r) else right
        step_goal = max(abs(l), abs(r)) * ms
    return True


def maneuver_done():
    global pause_since
    if step_board == "pause":
        if not stopped():
            pause_since = None
            return False
        if pause_since is None:
            pause_since = time.ticks_ms()
        if since(pause_since) < step_goal:
            return False
    elif step_board is not None:
        a = abs(step_board.actual)
        if step_done + a * a * RAMP_DOWN_MS / (2 * MAX_DUTY) < step_goal:
            return False
    return not next_step()


def pause():
    return (0, 0, PAUSE_MS)


def turn(direction, degrees):
    return (SPEED_TURN * direction, -SPEED_TURN * direction, int(degrees * TURN_MS_PER_DEG))


def back_up():
    return (-SPEED_BACK, -SPEED_BACK, BACK_UP_MS)


motors_last = time.ticks_ms()


def update_motors(drum_wanted):
    global motors_last, drum_on, step_done
    now = time.ticks_ms()
    dt = time.ticks_diff(now, motors_last)
    motors_last = now
    left.update(now, dt)
    right.update(now, dt)
    drum_on = drum_wanted
    update_drum(now, dt)
    update_deposit()
    if step_board not in (None, "pause"):
        a = step_board.actual
        if a != 0 and (a > 0) == (step_board.target > 0):
            step_done += abs(a) * dt


# ---- ULTRASONICS ----
trigs = [Pin(LEFT_TRIG, Pin.OUT, value=0), Pin(RIGHT_TRIG, Pin.OUT, value=0)]
echos = [Pin(LEFT_ECHO, Pin.IN), Pin(RIGHT_ECHO, Pin.IN)]
distance = [None, None]
hits = [0, 0]
SONAR_MIN = globals().get("SONAR_MIN_CM", 0)
sonar_side = 0
sonar_next = time.ticks_ms()


def ping(i):
    trigs[i].value(1)
    time.sleep_us(10)
    trigs[i].value(0)
    us = time_pulse_us(echos[i], 1, SONAR_MAX_CM * 58)
    if us < 0:
        return None
    d = us / 58
    return None if d < SONAR_MIN else d


def update_sonar():
    global sonar_side, sonar_next
    if since(sonar_next) < 0:
        return
    sonar_next = time.ticks_add(time.ticks_ms(), SONAR_GAP_MS)
    i = sonar_side
    distance[i] = ping(i)
    close = distance[i] is not None and distance[i] < OBSTACLE_CM
    hits[i] = hits[i] + 1 if close else 0
    sonar_side = 1 - i


def obstacle_side():
    return side_of(hits[0] >= SONAR_CONFIRM, hits[1] >= SONAR_CONFIRM)


def nearest():
    d = [x for x in distance if x is not None]
    return min(d) if d else None


# ---- TAPE SENSORS ----
tape_pins = [Pin(TAPE_LEFT_PIN, Pin.IN), Pin(TAPE_RIGHT_PIN, Pin.IN)]
tape_start = [0, 0]
tape_end = [0, 0]
tape_drained = [1, 1]
tape_busy = [False, False]
tape_us = [TAPE_TIMEOUT_US, TAPE_TIMEOUT_US]
TAPE_GLITCH = globals().get("TAPE_GLITCH_US", 10)
TAPE_MIN = globals().get("TAPE_MIN_US", 0)
tape_glitches = [0, 0]
tape_rejected = [0, 0]


def tape_drain(i):
    if tape_drained[i]:
        return
    pin = tape_pins[i]
    t = time.ticks_us()
    while time.ticks_diff(time.ticks_us(), t) < TAPE_GLITCH:
        if pin.value():
            tape_glitches[i] += 1
            return
    tape_end[i] = t
    tape_drained[i] = 1


def tape_left_isr(pin):
    tape_drain(0)


def tape_right_isr(pin):
    tape_drain(1)


tape_pins[0].irq(trigger=Pin.IRQ_FALLING, handler=tape_left_isr, hard=True)
tape_pins[1].irq(trigger=Pin.IRQ_FALLING, handler=tape_right_isr, hard=True)


TAPE_CHARGE_US = 50


def start_tape(i):
    pin = tape_pins[i]
    tape_drained[i] = 1
    try:
        pin.init(Pin.OUT, value=1, drive=Pin.DRIVE_0)
    except (AttributeError, TypeError, ValueError):
        pin.init(Pin.OUT, value=1)
    time.sleep_us(TAPE_CHARGE_US)
    pin.init(Pin.IN)
    tape_start[i] = time.ticks_us()
    tape_drained[i] = 0
    if pin.value() == 0 and not tape_drained[i]:
        tape_end[i] = tape_start[i]
        tape_drained[i] = 1
    tape_busy[i] = True


tape_hits = [0, 0]
TAPE_NEEDED = globals().get("TAPE_CONFIRM", 1)
TAPE_CUT = globals().get("TAPE_THRESHOLDS") or (TAPE_THRESHOLD_US, TAPE_THRESHOLD_US)


def update_tape_sensor(i, timeout_us):
    if tape_busy[i]:
        if tape_drained[i]:
            us = time.ticks_diff(tape_end[i], tape_start[i])
            if us < TAPE_MIN:
                tape_rejected[i] += 1
                start_tape(i)
                return False
            tape_us[i] = us
        elif time.ticks_diff(time.ticks_us(), tape_start[i]) >= timeout_us:
            tape_us[i] = timeout_us
        else:
            return False
        start_tape(i)
        return True
    start_tape(i)
    return False


def tape_side(timeout_us=TAPE_TIMEOUT_US):
    for i in (0, 1):
        if update_tape_sensor(i, timeout_us):
            tape_hits[i] = tape_hits[i] + 1 if tape_us[i] < TAPE_CUT[i] else 0
    return side_of(tape_hits[0] >= TAPE_NEEDED, tape_hits[1] >= TAPE_NEEDED)


# ---- IR BEACONS ----
ir_prev = [0, 0, 0]
ir_bit = [-1, -1, -1]
ir_build = bytearray(12)
ir_frame = bytearray(12)
ir_ready = [0, 0, 0]
ir_edge_ms = [time.ticks_add(time.ticks_ms(), -1000)] * 3


def nec_edge(i):
    now = time.ticks_us()
    dt = time.ticks_diff(now, ir_prev[i])
    ir_prev[i] = now
    ir_edge_ms[i] = time.ticks_ms()
    b = i * 4
    if 11000 <= dt <= 16000:
        ir_bit[i] = 0
        ir_build[b] = ir_build[b + 1] = ir_build[b + 2] = ir_build[b + 3] = 0
        return
    n = ir_bit[i]
    if n < 0:
        return
    if 1700 <= dt <= 2900:
        ir_build[b + (n >> 3)] |= 1 << (n & 7)
    elif not 700 <= dt <= 1600:
        ir_bit[i] = -1
        return
    n += 1
    if n == 32:
        ir_frame[b] = ir_build[b]
        ir_frame[b + 1] = ir_build[b + 1]
        ir_frame[b + 2] = ir_build[b + 2]
        ir_frame[b + 3] = ir_build[b + 3]
        ir_ready[i] = 1
        n = -1
    ir_bit[i] = n


def ir_left_isr(pin):
    nec_edge(0)


def ir_right_isr(pin):
    nec_edge(1)


def ir_close_isr(pin):
    nec_edge(2)


Pin(IR_LEFT_PIN, Pin.IN, Pin.PULL_UP).irq(trigger=Pin.IRQ_FALLING, handler=ir_left_isr, hard=True)
Pin(IR_RIGHT_PIN, Pin.IN, Pin.PULL_UP).irq(trigger=Pin.IRQ_FALLING, handler=ir_right_isr, hard=True)
HAS_CLOSE_IR = IR_CLOSE_PIN is not None
if HAS_CLOSE_IR:
    Pin(IR_CLOSE_PIN, Pin.IN, Pin.PULL_UP).irq(trigger=Pin.IRQ_FALLING, handler=ir_close_isr, hard=True)

ir_color = [None, None, None]
ir_time = [0, 0, 0]


def update_ir():
    for i in range(3):
        if not ir_ready[i]:
            continue
        ir_ready[i] = 0
        addr, naddr, cmd, ncmd = ir_frame[i * 4:i * 4 + 4]
        if addr == BEACON_ADDRESS and addr ^ naddr == 0xFF and cmd ^ ncmd == 0xFF:
            color = BEACON_COMMANDS.get(cmd)
            if color:
                ir_color[i] = color
                ir_time[i] = time.ticks_ms()


def beacon(i):
    if ir_color[i] and since(ir_time[i]) <= IR_SEEN_MS:
        return ir_color[i]
    return None


# ---- SERVOS ----
sort_servo = PWM(Pin(SORT_SERVO_PIN))
sort_servo.freq(50)
sort_servo.duty_ns(CENTER * 1000)
servo_now = CENTER
servo_goal = CENTER
servo_last = time.ticks_ms()

deposit_servo = PWM(Pin(DEPOSIT_SERVO_PIN))
deposit_servo.freq(50)
deposit_servo.duty_ns(DEPOSIT_CLOSED * 1000)
DEPOSIT_SPEED = globals().get("DEPOSIT_US_PER_MS", 0)
deposit_now = DEPOSIT_CLOSED
deposit_goal = DEPOSIT_CLOSED
deposit_last = time.ticks_ms()


def move_servo(us):
    global servo_goal
    servo_goal = us


def update_servo():
    global servo_now, servo_last
    now = time.ticks_ms()
    step = time.ticks_diff(now, servo_last) * SERVO_US_PER_MS
    servo_last = now
    if servo_now == servo_goal or step <= 0:
        return
    if servo_goal > servo_now:
        servo_now = min(servo_now + step, servo_goal)
    else:
        servo_now = max(servo_now - step, servo_goal)
    sort_servo.duty_ns(servo_now * 1000)


def servo_there():
    return servo_now == servo_goal


def set_deposit(open_):
    global deposit_goal, deposit_now
    deposit_goal = DEPOSIT_OPEN if open_ else DEPOSIT_CLOSED
    if DEPOSIT_SPEED <= 0:
        deposit_now = deposit_goal
        deposit_servo.duty_ns(deposit_now * 1000)


def update_deposit():
    global deposit_now, deposit_last
    now = time.ticks_ms()
    step = time.ticks_diff(now, deposit_last) * DEPOSIT_SPEED
    deposit_last = now
    if deposit_now == deposit_goal or step <= 0:
        return
    if deposit_goal > deposit_now:
        deposit_now = min(deposit_now + step, deposit_goal)
    else:
        deposit_now = max(deposit_now - step, deposit_goal)
    deposit_servo.duty_ns(deposit_now * 1000)


# ---- COLOR SENSOR ----
s2 = Pin(COLOR_S2, Pin.OUT)
s3 = Pin(COLOR_S3, Pin.OUT)
color_out = Pin(COLOR_OUT, Pin.IN)
FILTERS = ((0, 0), (1, 1), (0, 1))
pulses = [0]
rgb = [0, 0, 0]
channel = 0
counting = False
color_until = 0


def count_pulse(pin):
    pulses[0] += 1


def normalize(c):
    total = sum(c)
    return tuple(v / total for v in c) if total else (0, 0, 0)


REFERENCE = {name: normalize(c) for name, c in CALIBRATION.items()}


def select_filter():
    global counting, color_until
    s2.value(FILTERS[channel][0])
    s3.value(FILTERS[channel][1])
    counting = False
    color_until = time.ticks_add(time.ticks_ms(), COLOR_SETTLE_MS)


def start_color_read():
    global channel
    channel = 0
    select_filter()


def update_color_read():
    global channel, counting, color_until
    if since(color_until) < 0:
        return None
    if not counting:
        state = machine.disable_irq()
        pulses[0] = 0
        machine.enable_irq(state)
        color_out.irq(trigger=Pin.IRQ_RISING, handler=count_pulse)
        counting = True
        color_until = time.ticks_add(time.ticks_ms(), COLOR_COUNT_MS)
        return None
    color_out.irq(handler=None)
    rgb[channel] = pulses[0]
    channel += 1
    if channel < 3:
        select_filter()
        return None
    return tuple(rgb)


def stop_color_read():
    color_out.irq(handler=None)


def classify(c):
    if sum(c) == 0:
        return "UNKNOWN"
    m = normalize(c)
    d = sorted((sum((m[k] - ref[k]) ** 2 for k in range(3)) ** 0.5, name)
               for name, ref in REFERENCE.items())
    if d[0][0] > MAX_DISTANCE or d[1][0] - d[0][0] < MIN_MARGIN:
        return "UNKNOWN"
    return d[0][1]


# ---- BUTTON ----
button = Pin(BUTTON_PIN, Pin.IN, Pin.PULL_UP)
btn_raw = False
btn_down = False
btn_changed = time.ticks_ms()
btn_pressed_at = 0
btn_long_sent = False


def read_button():
    global btn_raw, btn_down, btn_changed, btn_pressed_at, btn_long_sent
    raw = button.value() == 0
    if raw != btn_raw:
        btn_raw = raw
        btn_changed = time.ticks_ms()
    if raw != btn_down and since(btn_changed) >= DEBOUNCE_MS:
        btn_down = raw
        if raw:
            btn_pressed_at = time.ticks_ms()
            btn_long_sent = False
        elif not btn_long_sent:
            return "short"
    if btn_down and not btn_long_sent and since(btn_pressed_at) >= LONG_PRESS_MS:
        btn_long_sent = True
        return "long"
    return None


# ---- ONBOARD LED ----
led = Pin(LED_PIN, Pin.OUT, value=0)
led_count = 0
led_step = 0
led_at = time.ticks_ms()


def update_led(count):
    global led_count, led_step, led_at
    if count != led_count:
        led_count, led_step = count, 0
        led_at = time.ticks_ms()
        led.value(1)
        return
    if count == 0:
        wait = FAULT_BLINK_MS
    elif led_step >= 2 * count - 1:
        wait = BLINK_GAP_MS
    else:
        wait = BLINK_ON_MS if led_step % 2 == 0 else BLINK_OFF_MS
    if since(led_at) < wait:
        return
    led_at = time.ticks_ms()
    led_step = 0 if (count and led_step >= 2 * count - 1) else led_step + 1
    led.value(1 if led_step % 2 == 0 else 0)
