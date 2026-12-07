# Big Black Collector

Autonomous recycling rover for ECE 3331 (Project Lab I) at Texas Tech, team **Project Vibes**.

The rover sweeps an arena collecting washers, sorts them by color on board, keeps the ones
that match its team color, then finds its team's IR beacon and deposits them in the bucket.

Runs on a **Raspberry Pi Pico H** with **MicroPython**. No extra libraries needed.

## Files

| File | What it does |
|---|---|
| `src/main.py` | Game logic: the state machine, sorter, movement patterns and overcurrent recovery |
| `src/hw.py` | Hardware layer: drive boards, sonar, tape sensors, IR beacon decoder, color sensor, servos, button, LED |
| `src/config.py` | Pin numbers and every tunable setting (speeds, timings, thresholds, calibration) |

## Hardware

- 2 H-bridge drive boards (left / right wheels) with a shared overcurrent line, plus a roller drum
- 2 HC-SR04 ultrasonic sensors
- 2 QRE1113 line sensors for the boundary tape
- 3 TSOP38238 IR receivers (left, right, close-range center) for the NEC-coded beacons
- TCS3200 color sensor
- 2 servos: sorter and deposit door
- Push button and the Pico's onboard LED

## How it plays

```
STARTUP --hold button--> SWEEPING --bin full / time up--> FINDING_BUCKET
        --beacon confirmed--> APPROACH_BUCKET --at bucket--> DEPOSITING --> SWEEPING
```

- **SWEEPING:** drives straight, makes small random turns, and bounces off obstacles (sonar) and the boundary tape.
- **Sorter:** every washer goes to the color sensor. Team color is kept, the rest rejected; an unreadable washer is rejected.
- **FINDING_BUCKET:** spins until the left and right receivers (or the center one) decode the team's beacon.
- **APPROACH_BUCKET:** steers toward the beacon and holds at the bucket before opening the door.
- **Overcurrent:** the motors are cut the instant the overcurrent line trips; the rover waits, clears it and carries on.

**Controls:** short press = change team color (the LED blinks 1 / 2 / 3 times for yellow / magenta / cyan).
Hold 1.5 s = start / stop a round.

## Running it

1. Install MicroPython on the Pico.
2. Copy `config.py`, `hw.py` and `main.py` from `src/` onto the Pico (Thonny works well).
3. Power up. `main.py` starts by itself; hold the button to start a round.
