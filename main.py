# main.py - game logic for the Big Black Collector (ECE 3331 Project Lab I, team Project Vibes)
# Raspberry Pi Pico H, MicroPython. Needs config.py and hw.py on the Pico.

import time
import random
from config import *
import hw
from hw import since

STARTUP, SWEEPING, FINDING_BUCKET, APPROACH_BUCKET, DEPOSITING, OBSTACLE, BOUNDARY = range(7)
STATE_NAMES = ("STARTUP", "SWEEPING", "FINDING_BUCKET", "APPROACH_BUCKET",
               "DEPOSITING", "OBSTACLE", "BOUNDARY")
NORMAL = (SWEEPING, FINDING_BUCKET, APPROACH_BUCKET)

state = STARTUP
resume = SWEEPING
team = 0
kept = 0
rejected = 0
tape = "CLEAR"
reason = ""


def log(msg):
    pass


def target():
    return TEAM_COLORS[team]


def rand_between(limits):
    low, high = limits
    return low + random.getrandbits(8) * (high - low) // 255


def rand_dir():
    return 1 if random.getrandbits(1) else -1


def cm(d):
    return "---" if d is None else "%.1f" % d


def ir_text():
    return "IR L %s R %s C %s" % (hw.beacon(0), hw.beacon(1), hw.beacon(2))


def turn_name(d):
    return "RIGHT" if d > 0 else "LEFT"


# ---- SORTER ----
WAITING, TO_SENSOR, READING, DUMPING = range(4)
SORT_NAMES = ("waiting", "to-sensor", "reading", "dumping")
sort_step = WAITING
sort_since = time.ticks_ms()
unknown_reads = 0


def reset_sorter():
    global sort_step, sort_since, unknown_reads
    unknown_reads = 0
    hw.stop_color_read()
    sort_step = WAITING
    sort_since = time.ticks_ms()
    hw.move_servo(CENTER)


def update_sorter():
    global sort_step, sort_since, kept, rejected, unknown_reads
    hw.update_servo()
    if not hw.servo_there():
        return
    if sort_step == WAITING:
        if since(sort_since) >= FUNNEL_WAIT_MS:
            hw.move_servo(SENSOR)
            sort_step = TO_SENSOR
    elif sort_step == TO_SENSOR:
        hw.start_color_read()
        sort_step = READING
    elif sort_step == READING:
        rgb = hw.update_color_read()
        if rgb is None:
            return
        color = hw.classify(rgb)
        n = hw.normalize(rgb)
        if color == "EMPTY":
            unknown_reads = 0
            hw.move_servo(CENTER)
            sort_step, sort_since = WAITING, time.ticks_ms()
            return
        if color == "UNKNOWN":
            unknown_reads += 1
            if unknown_reads < UNKNOWN_TRIES:
                log("SORTER UNKNOWN (%.3f, %.3f, %.3f) - reading again (%d/%d)" % (
                    n[0], n[1], n[2], unknown_reads, UNKNOWN_TRIES))
                hw.start_color_read()
                return
        unknown_reads = 0
        keep = color == target() and state != APPROACH_BUCKET
        if keep:
            kept += 1
            hw.move_servo(KEEP)
            log("SORTER %s (%.3f, %.3f, %.3f) -> KEEP  (kept %d/%d)" % (
                color, n[0], n[1], n[2], kept, BIN_CAPACITY))
        else:
            rejected += 1
            hw.move_servo(REJECT)
            why = ("unreadable %dx" % UNKNOWN_TRIES if color == "UNKNOWN" else
                   "approaching, bin full" if color == target() else "team is %s" % target())
            log("SORTER %s (%.3f, %.3f, %.3f) -> REJECT  (%s)" % (color, n[0], n[1], n[2], why))
        sort_step, sort_since = DUMPING, time.ticks_ms()
    elif sort_step == DUMPING:
        if since(sort_since) >= DUMP_WAIT_MS:
            hw.move_servo(CENTER)
            sort_step, sort_since = WAITING, time.ticks_ms()


# ---- MOVEMENT PATTERNS ----
bounce_note = ""


def bounce(side):
    global bounce_note
    if side == "LEFT":
        d, deg = 1, rand_between(BOUNCE_DEG)
    elif side == "RIGHT":
        d, deg = -1, rand_between(BOUNCE_DEG)
    else:
        d, deg = rand_dir(), rand_between(HEAD_ON_DEG)
    bounce_note = "back up, turn %s %d deg" % (turn_name(d), deg)
    return [hw.pause(), hw.back_up(), hw.pause(), hw.turn(d, deg), hw.pause()]


wandering = False
wander_at = 0


def start_straight():
    global wandering, wander_at
    wandering = False
    wander_at = time.ticks_add(time.ticks_ms(), STRAIGHT_MS)


def sweep_pattern():
    global wandering
    if wandering:
        if hw.maneuver_done():
            start_straight()
    elif since(wander_at) >= 0:
        wandering = True
        d, deg = rand_dir(), rand_between(WANDER_DEG)
        log("wander: small turn %s %d deg" % (turn_name(d), deg))
        hw.start_maneuver([hw.pause(), hw.turn(d, deg)])
    else:
        d = hw.nearest()
        speed = SPEED_SLOW if d is not None and d < SLOW_CM else SPEED_CRUISE
        hw.drive(speed, speed)


# ---- STATES ----
sweep_deadline = 0
earliest_search = 0
search_started = 0
seen_since = None
lost_since = None
hold_since = None
deposit_since = 0
turning_away = False


def new_sweep(sweep_ms, search_after_ms=0):
    global sweep_deadline, earliest_search
    sweep_deadline = time.ticks_add(time.ticks_ms(), sweep_ms)
    earliest_search = time.ticks_add(time.ticks_ms(), search_after_ms)
    return SWEEPING


def start_search():
    global search_started, seen_since
    search_started = time.ticks_ms()
    seen_since = None
    return FINDING_BUCKET


def start_approach():
    global lost_since, hold_since
    lost_since = hold_since = None
    return APPROACH_BUCKET


def start_deposit():
    global deposit_since, turning_away
    deposit_since = time.ticks_ms()
    turning_away = False
    return DEPOSITING


def startup(event):
    global team, kept, rejected, retry_at, trips, reason
    if event == "short":
        team = (team + 1) % len(TEAM_COLORS)
        log("team color -> %s" % target())
    elif event == "long":
        if not hw.clear_fault():
            log("can't start: an OCP line is still HIGH with the motors off "
                "(drive GP%d = %d, drum GP%d = %d)" % (
                    LEFT_BOARD[4], hw.left.ocp.value(), DRUM_FAULT_PIN, hw.drum_fault_pin.value()))
            return STARTUP
        retry_at, trips = None, 0
        random.seed(time.ticks_us())
        kept = rejected = 0
        reason = "button held - round started, team %s" % target()
        return new_sweep(MAX_SWEEP_MS)
    return STARTUP


def sweeping():
    global reason
    sweep_pattern()
    update_sorter()
    full = kept >= BIN_CAPACITY and since(earliest_search) >= 0
    out_of_time = kept > 0 and since(sweep_deadline) >= 0
    if full or out_of_time:
        reason = "bin full (%d)" % kept if full else "sweep time up, holding %d" % kept
        return start_search()
    return SWEEPING


def give_up():
    global reason
    reason = "bucket not reached in %d s - sweep again" % (BUCKET_SEARCH_MS // 1000)
    return new_sweep(BUCKET_RETRY_MS, BUCKET_RETRY_MS)


def sees(i):
    if i == 2 and not hw.HAS_CLOSE_IR:
        return False
    return hw.beacon(i) == target()


def finding_bucket():
    global seen_since, reason
    update_sorter()
    if since(search_started) >= BUCKET_SEARCH_MS:
        return give_up()
    left, right = sees(0), sees(1)
    if (left and right) or sees(2):
        hw.stop()
        if seen_since is None:
            seen_since = time.ticks_ms()
            log("beacon %s seen (%s) - holding still to confirm" % (target(), ir_text()))
        elif since(seen_since) >= BEACON_CONFIRM_MS:
            reason = "beacon confirmed (%s)" % ir_text()
            return start_approach()
        return FINDING_BUCKET
    seen_since = None
    if left:
        hw.drive(-SPEED_TURN, SPEED_TURN)
    else:
        hw.drive(SPEED_TURN, -SPEED_TURN)
    return FINDING_BUCKET


steer = ""


def approach_bucket():
    global hold_since, lost_since, seen_since, reason, steer
    update_sorter()
    if since(search_started) >= BUCKET_SEARCH_MS:
        return give_up()
    left, right, close = sees(0), sees(1), sees(2)
    d = hw.nearest()
    blocked = (d is not None and d <= BUCKET_STOP_CM) or tape != "CLEAR"

    at_bucket = close if hw.HAS_CLOSE_IR else (left and right and blocked)
    if at_bucket:
        hw.stop()
        if hold_since is None:
            hold_since = time.ticks_ms()
            log("at the bucket (%s, nearest %s cm) - holding %d ms" % (ir_text(), cm(d), BUCKET_HOLD_MS))
        elif since(hold_since) >= BUCKET_HOLD_MS:
            reason = "held at the bucket %d ms" % BUCKET_HOLD_MS
            return start_deposit()
        return APPROACH_BUCKET
    hold_since = None

    if not (left or right):
        hw.stop()
        if lost_since is None:
            lost_since = time.ticks_ms()
            log("beacon lost - waiting %d ms" % BEACON_LOST_MS)
        elif since(lost_since) >= BEACON_LOST_MS:
            seen_since = None
            reason = "beacon lost for %d ms" % BEACON_LOST_MS
            return FINDING_BUCKET
        return APPROACH_BUCKET
    lost_since = None

    if left and right:
        now = "stop (blocked)" if blocked else "straight"
        hw.stop() if blocked else hw.drive(SPEED_APPROACH, SPEED_APPROACH)
    elif left:
        now = "spin left (blocked)" if blocked else "veer left"
        hw.drive(-SPEED_TURN, SPEED_TURN) if blocked else hw.drive(SPEED_APPROACH * VEER_INNER, SPEED_APPROACH)
    else:
        now = "spin right (blocked)" if blocked else "veer right"
        hw.drive(SPEED_TURN, -SPEED_TURN) if blocked else hw.drive(SPEED_APPROACH, SPEED_APPROACH * VEER_INNER)
    if now != steer:
        steer = now
        log("steer: %s  (%s, nearest %s cm)" % (now, ir_text(), cm(d)))
    return APPROACH_BUCKET


def depositing():
    global kept, turning_away, reason
    hw.update_servo()
    if not turning_away:
        hw.stop()
        hw.set_deposit(True)
        if since(deposit_since) < DEPOSIT_MS:
            return DEPOSITING
        hw.set_deposit(False)
        d, deg = rand_dir(), rand_between(AFTER_DEPOSIT_DEG)
        log("deposited %d washers - door closed, turning %s %d deg" % (kept, turn_name(d), deg))
        kept = 0
        turning_away = True
        hw.start_maneuver([hw.pause(), hw.turn(d, deg)])
        return DEPOSITING
    if hw.maneuver_done():
        reason = "deposit done"
        return new_sweep(MAX_SWEEP_MS)
    return DEPOSITING


def avoiding():
    global reason
    update_sorter()
    if hw.maneuver_done():
        reason = "bounce finished - back to %s" % STATE_NAMES[resume]
        return resume
    return state


# ---- OVERCURRENT ----
retry_at = None
trips = 0


def waiting_out_trip():
    global retry_at, trips
    if not hw.fault[0]:
        retry_at = None
        return False
    if retry_at is None:
        trips += 1
        retry_at = time.ticks_add(time.ticks_ms(), RETRY_MS)
        log("OVERCURRENT (%s, %s) during %s | motors L %+.2f R %+.2f - waiting %d ms (trip %d)" % (
            hw.fault_name(), ("?", "held HIGH", "spikes")[getattr(hw, "trip_reason", [0])[0]],
            STATE_NAMES[state], hw.left.actual, hw.right.actual, RETRY_MS, trips))
        return True
    if since(retry_at) < 0:
        return True
    if hw.clear_fault(new_round=False):
        retry_at = None
        log("trip cleared - carrying on with %s" % STATE_NAMES[state])
        return False
    retry_at = time.ticks_add(time.ticks_ms(), RETRY_MS)
    log("OCP line still HIGH with the motors off - waiting another %d ms" % RETRY_MS)
    return True


def check_safety():
    global resume, tape, hold_since, reason

    tape = hw.tape_side()
    if tape != "CLEAR" and state not in (BOUNDARY, DEPOSITING, APPROACH_BUCKET):
        if state in NORMAL:
            resume = state
        hold_since = None
        hw.quick_stop()
        hw.start_maneuver(bounce(tape))
        reason = "TAPE %s (tape L %d R %d us, cutoff %d) -> %s" % (
            tape, hw.tape_us[0], hw.tape_us[1], TAPE_THRESHOLD_US, bounce_note)
        return BOUNDARY

    side = hw.obstacle_side()
    if side != "CLEAR" and state in (SWEEPING, FINDING_BUCKET):
        resume = state
        hw.quick_stop()
        hw.start_maneuver(bounce(side))
        reason = "OBSTACLE %s (sonar L %s R %s cm, limit %d) -> %s" % (
            side, cm(hw.distance[0]), cm(hw.distance[1]), OBSTACLE_CM, bounce_note)
        return OBSTACLE
    return state


# ---- MAIN LOOP ----
STATE_FUNCTIONS = {SWEEPING: sweeping, FINDING_BUCKET: finding_bucket,
                   APPROACH_BUCKET: approach_bucket, DEPOSITING: depositing,
                   OBSTACLE: avoiding, BOUNDARY: avoiding}


def stop_round():
    hw.stop()
    reset_sorter()
    hw.set_deposit(False)
    return STARTUP


def run_once():
    global state, team, resume, seen_since, reason
    old = state
    event = hw.read_button()

    if state == STARTUP:
        state = startup(event)
    elif event == "long":
        reason = "button held - round stopped"
        state = stop_round()
    else:
        if event == "short":
            team = (team + 1) % len(TEAM_COLORS)
            log("team color -> %s" % target())
            if APPROACH_BUCKET in (state, resume):
                seen_since = None
                resume = FINDING_BUCKET
                if state == APPROACH_BUCKET:
                    reason = "team color changed - look for the new beacon"
                    state = FINDING_BUCKET
        hw.update_sonar()
        hw.update_ir()
        if waiting_out_trip():
            update_sorter()
        else:
            state = check_safety()
            state = STATE_FUNCTIONS[state]()

    if state != old:
        log("%s -> %s : %s" % (STATE_NAMES[old], STATE_NAMES[state], reason or "?"))
        reason = ""
    if state == SWEEPING and old != SWEEPING:
        start_straight()
    hw.update_motors(drum_wanted=state not in (STARTUP, DEPOSITING))
    hw.update_led(0 if retry_at is not None else team + 1)


def main():
    hw.stop()
    try:
        while True:
            run_once()
            time.sleep_ms(2)
    finally:
        hw.kill_all()


if __name__ == "__main__":
    main()
