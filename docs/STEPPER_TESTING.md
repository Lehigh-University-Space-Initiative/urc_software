# Stepper Motor Bench Test (Science Pi)

How to wire and test one stepper motor with `stepper_node` on the Science Raspberry Pi, step by
step, with a pass check for every step. Written before the first hardware test: if something on
the bench disagrees with this page, trust the bench, then fix this page.

Last updated: December 7, 2026. Code: `src/science_urc/science_urc/stepper_node.py` and
`src/science_urc/science_urc/hardware/stepper_motor.py` (branch `feat/web-ui`, PR #41).

| Part | Used here |
|------|-----------|
| Motor | Usongshine 17HS4401S (NEMA 17, 1.8° per step = 200 full steps per turn) |
| Driver | Pololu A4988 stepper motor driver carrier |
| Motor supply | PA-1450-26 laptop adapter (19 V, 2.37 A) into a barrel jack |
| Controller | Science Pi running the `urc_science` Docker image |

![Test stages](images/stepper/test-flow.svg)

---

## 0. Before you start

### What you need

- [ ] Science Pi set up through section 7 of the Confluence page "(NEWEST) Comprehensive Testing
      Guide" (SSH works, Docker installed, repo cloned in `~/Desktop/LUSI_SCIENCE_SOFTWARE`)
- [ ] A4988 carrier with header pins soldered, on a breadboard
- [ ] 17HS4401S motor
- [ ] PA-1450-26 adapter and a barrel jack whose plug fits snugly (no wobble)
- [ ] Electrolytic capacitor, **47 µF or more, rated 35 V** (25 V is the absolute minimum at 19 V)
- [ ] Multimeter (resistance and DC volts)
- [ ] Small screwdriver for the potentiometer (plastic or ceramic if you have one)
- [ ] 5 female-to-male jumper wires (Pi header to breadboard), plus short wires for the breadboard
- [ ] A strip of masking tape (a flag on the motor shaft, so you can see turns and position)
- [ ] Optional: a small stick-on heatsink for the A4988 chip

### Update the software on the Pi (Pi needs internet: Confluence guide, section 5)

```bash
ssh pi@192.168.137.2
cd ~/Desktop/LUSI_SCIENCE_SOFTWARE
git switch feat/web-ui && git pull         # after PR #41 merges: git switch main && git pull
./softwareUpdate/scienceBuild.sh           # must end without errors
```

Check that the image has the stepper node:

```bash
docker run --rm --entrypoint bash urc_science -c \
  'source /opt/ros/humble/setup.bash && source /ros2_ws/install/setup.bash && ros2 pkg executables science_urc'
```

**Pass:** the list includes `science_urc stepper_node`.

### Five rules for the whole test

1. **Wire only with everything unplugged.** Never connect or disconnect the motor while the
   adapter is plugged in: the coil current spike can destroy the driver.
2. **19 V never touches a Pi pin.** The Pi's GPIO pins take 3.3 V at most. Keep the adapter's red
   wire on the far side of the breadboard from the Pi jumpers.
3. **Current limit before motor power.** Stage D comes before Stage F, every time a driver is
   swapped.
4. **Follow the power order** (diagram below). The adapter goes in last and comes out first.
5. **Never use Pi pin 2 or 4 (5 V).** The driver logic runs on 3.3 V from pin 1.

![Power order](images/stepper/power-order.svg)

---

## Stage A. Find the coil pairs (nothing powered)

The motor has 4 wires: two coils, two wires each. Colors differ between batches, so measure.

![Finding the coil pairs](images/stepper/coil-check.svg)

1. Set the multimeter to resistance (Ω, 200 Ω range if it is not auto-ranging).
2. Touch the probes to wire 1 and each other wire in turn. One of them reads about
   **1.5 to 2.5 Ω**: that is wire 1's partner. The other two read **OL** (open).
3. The two leftover wires are the second pair; they should also read about 1.5 to 2.5 Ω.
4. Label the pairs with tape: **coil A** and **coil B**.

**Pass:** two pairs, each 1.5 to 2.5 Ω; OL between any wire of A and any wire of B.
**Fail:** a pair reads 0 Ω (shorted coil) or all pairs read OL (broken wire or bad connector).
Do not use that motor.

---

## Stage B. Check the adapter and the jack polarity (adapter only)

The jack's center pin is probably positive on this adapter, but check before trusting it.

1. Solder or screw the jack's two leads; leave their other ends **free and not touching**.
2. Plug the adapter into the wall and into the jack.
3. Multimeter on DC volts (20 V or higher range). Red probe on the lead you plan to use as VMOT,
   black probe on the other lead.
4. Wiggle the plug gently while watching the reading.
5. Unplug the adapter from the wall.

| Reading | Meaning | Action |
|---------|---------|--------|
| +18 to +20 V, steady | Correct | Mark the red-probe lead **VMOT** and the other **GND** |
| −18 to −20 V | Leads swapped | Swap the labels: the black-probe lead is VMOT |
| Jumps or drops out when wiggled | Loose plug (wrong inner pin size) | Use a jack that fits this plug; do not continue |
| 0 V | No contact or dead adapter | Check the jack wiring and the adapter's light |

**Pass:** +18 to +20 V, steady while wiggling, leads labeled.

---

## Stage C. Wire everything (nothing powered)

Pi off, adapter unplugged. Wire every row, then tick each row a second time while tracing the
actual wire.

![Wiring diagram](images/stepper/wiring.svg)

| ✓ | From | Signal | To A4988 pin | Diagram color |
|---|------|--------|--------------|---------------|
| [ ] | Pi pin 1 | 3.3 V logic power | VDD | green |
| [ ] | Pi pin 39 | Ground (any Pi GND pin works) | GND **next to VDD** | black |
| [ ] | Pi pin 36 | GPIO 16, enable | EN | purple |
| [ ] | Pi pin 38 | GPIO 20, step pulses | STEP | orange |
| [ ] | Pi pin 40 | GPIO 21, direction | DIR | blue |
| [ ] | (on the board) | Keeps the driver awake | RST jumpered to SLP | yellow |
| [ ] | nothing | Full step mode (200 steps per turn) | MS1, MS2, MS3 left unconnected | none |
| [ ] | Jack VMOT lead | +19 V motor power | VMOT | red |
| [ ] | Jack GND lead | Motor power ground | GND **next to VMOT** | black |
| [ ] | Capacitor + leg | | VMOT, as close to the board as possible | |
| [ ] | Capacitor − leg (striped side) | | GND next to VMOT | |
| [ ] | Coil A, both wires | | 1A and 1B | teal |
| [ ] | Coil B, both wires | | 2A and 2B | brown |

Notes on the table:

- **Finding Pi pins:** with the Pi's USB ports facing you, pin 1 is the header corner farthest
  from the USB ports, on the inner row (it has a square solder pad on the underside). Odd pins
  are the inner row, even pins the outer row; pins 39 and 40 are the two nearest the USB ports.
- **Grounds:** the A4988's two GND pins are connected on the board, so the Pi ground and the
  adapter ground become common through the board. No extra ground wire is needed.
- **Capacitor polarity:** an electrolytic capacitor connected backwards can burst. The striped
  side (marked −) goes to GND.
- **Which coil wire goes to 1A versus 1B** only sets which way "positive" turns; either is safe.
- **Pins 33 and 35** (GPIO 13 and 19) belong to `science_node`'s motors. Do not use them.

**Short check before any power:** multimeter on resistance, probes on VMOT and GND. The reading
starts low and climbs while the capacitor charges from the meter, which is normal. A reading
that **stays near 0 Ω** is a short: find it before continuing.

**Pass:** every row ticked twice, no short between VMOT and GND, adapter still unplugged.

---

## Stage D. Set the current limit (Pi on, adapter unplugged)

The A4988 limits the coil current to a value set by a small potentiometer. Too high cooks the
driver or the motor; too low makes the motor weak. You set it by measuring a voltage called VREF.

![Setting VREF](images/stepper/vref.svg)

1. Power the Pi (its USB-C supply, not the 19 V adapter). The driver logic now gets 3.3 V.
2. Check logic power: DC volts between **VDD** and **GND** reads about **3.3 V**.
3. Read the markings on the two small sense resistors near the chip (a magnifier helps) and
   pick your target:

   | Resistor marking | Sense resistor | VREF for a 1.0 A limit |
   |------------------|----------------|------------------------|
   | R068 (Pololu boards made since 2017) | 0.068 Ω | **0.54 V** |
   | R050 (older Pololu boards) | 0.050 Ω | **0.40 V** |
   | R100 (common on clone boards) | 0.100 Ω | **0.80 V** |

   Formula if your marking is different: VREF = 8 × current limit (A) × sense resistance (Ω).
4. Black probe on any GND. Red probe on the **metal top of the potentiometer** (Pololu also
   marks a VREF test via on the bottom of the board; either point works).
5. Turn the potentiometer an eighth of a turn at a time, re-reading after each turn, until the
   meter shows the target within 0.02 V. Clockwise usually raises it; trust the meter.
6. Write the final VREF in the results log.

Why 1.0 A: the A4988 handles about 1 A per coil without a heatsink, and in full step mode each
coil only gets about 70% of the limit (about 0.7 A per coil at a 1.0 A limit). That is well under
the 17HS4401S rating (1.5 to 1.7 A, depending on the listing), so it is a safe first setting. If
Stage G shows the motor is too weak, raise the limit to at most 1.4 A (VREF 0.76 V on an R068
board) **with a heatsink on the chip**.

**Pass:** VREF at the target, written down.
**If VREF reads 0 V:** confirm VDD reads 3.3 V and the black probe is on GND. Some clone boards
also need motor power for VREF: then plug in the adapter (motor already wired, coils draw no
current while EN is high, see Stage E), measure, unplug.

---

## Stage E. Software check (Pi on, adapter still unplugged)

This proves the node, the topics, and the three control pins work before the motor can move.

### E1. Start the node (SSH window 1)

```bash
cd ~/Desktop/LUSI_SCIENCE_SOFTWARE
./src/science_urc/launch/launchScript.sh stepper_node --ros-args -p steps_per_second:=100.0
```

Write `100.0`, not `100`: the parameter is a decimal number and ROS rejects a whole number.

**Pass:** the log ends with

```
[INFO] [...] [science_stepper_node]: Stepper 'stepper' ready on /science/stepper (100.0 steps/s)
```

Leave this window open. Every move prints `Moving N steps` here.

### E2. Open a ROS shell in the running container (SSH window 2)

```bash
ssh pi@192.168.137.2
docker exec -it urc_science bash
source /opt/ros/humble/setup.bash
```

All commands from here on run in this window unless they say window 1.

### E3. Topics exist

```bash
ros2 topic list | grep stepper
```

**Pass:** exactly these five lines:

```
/science/stepper/move_degrees
/science/stepper/move_steps
/science/stepper/moving
/science/stepper/position_steps
/science/stepper/stop
```

### E4. Idle state

```bash
ros2 topic echo --once /science/stepper/position_steps    # want: data: 0
ros2 topic echo --once /science/stepper/moving            # want: data: false
pigs r 16                                                  # EN:   want 1 (coils off)
pigs r 20                                                  # STEP: want 0
```

`pigs` reads a pin's level through pigpio. If `pigs` is not found, measure on the Pi header
instead with the multimeter: pin 36 to pin 39 reads 3.3 V (EN high), pin 38 to pin 39 reads 0 V.

### E5. Direction pin follows the sign of the move

```bash
ros2 topic pub --once /science/stepper/move_steps std_msgs/msg/Int32 "{data: 1}"
pigs r 21                                                  # DIR: want 1
ros2 topic echo --once /science/stepper/position_steps    # want: data: 1
ros2 topic pub --once /science/stepper/move_steps std_msgs/msg/Int32 "{data: -1}"
pigs r 21                                                  # DIR: want 0
ros2 topic echo --once /science/stepper/position_steps    # want: data: 0
pigs r 16                                                  # EN: want 1 again (coils off after each move)
```

Window 1 shows `Moving 1 steps` and `Moving -1 steps`.

### E6. Refusals and stop

```bash
ros2 topic pub --once /science/stepper/move_steps std_msgs/msg/Int32 "{data: 2000}"   # 20 s at 100 steps/s
ros2 topic echo --once /science/stepper/moving                                         # want: data: true
ros2 topic pub --once /science/stepper/move_steps std_msgs/msg/Int32 "{data: 50}"     # sent during the move
ros2 topic pub --once /science/stepper/stop std_msgs/msg/Empty "{}"
ros2 topic echo --once /science/stepper/moving                                         # want: data: false
ros2 topic pub --once /science/stepper/move_steps std_msgs/msg/Int32 "{data: 200000}"
```

**Pass:** window 1 shows, in order:

- `Moving 2000 steps`
- `Move refused: Motor is already moving (stop it first)`
- `Stopped at N steps` (N between 1 and 2000)
- `Move refused: Move of 200000 steps is over the 100000-step limit`

Then bring the position back to 0 so Stage F starts clean: restart the node (Ctrl+C in window 1,
run the E1 command again). The position resets to 0 on every start.

**Stage E passes** when E1 to E6 all pass.

---

## Stage F. First motion (adapter plugged in)

1. Put a tape flag on the motor shaft pointing straight up (12 o'clock). Hold or clamp the motor
   so it cannot roll.
2. Confirm window 1 shows the node running (`ready` line). EN is high, so the coils are off.
3. **Plug in the adapter.** Measure VMOT to GND on the board: about 19 V.
4. Turn the shaft gently by hand: it turns freely with a slight notchy feel (coils off).
5. Send each command, wait for the motion to finish, and check the result:

| # | Command (window 2) | Shaft should | `position_steps` after |
|---|--------------------|--------------|------------------------|
| 1 | `ros2 topic pub --once /science/stepper/move_steps std_msgs/msg/Int32 "{data: 50}"` | Turn a quarter turn (90°) in 0.5 s | 50 |
| 2 | `ros2 topic pub --once /science/stepper/move_steps std_msgs/msg/Int32 "{data: -50}"` | Turn back; flag at 12 o'clock | 0 |
| 3 | `ros2 topic pub --once /science/stepper/move_steps std_msgs/msg/Int32 "{data: 200}"` | One full turn in 2 s; flag at 12 again | 200 |
| 4 | `ros2 topic pub --once /science/stepper/move_degrees std_msgs/msg/Float32 "{data: 90.0}"` | Quarter turn, same direction as #1 | 250 |
| 5 | `ros2 topic pub --once /science/stepper/move_degrees std_msgs/msg/Float32 "{data: -450.0}"` | 1¼ turns back; flag at 12 | 0 |

Check the position after each row with
`ros2 topic echo --once /science/stepper/position_steps`.

6. Write down which way positive turns, looking at the shaft end (clockwise or counterclockwise).
   To flip it later, swap the two wires of **one** coil (power off first), or send negative
   numbers.

**Pass:** all 5 rows match, smooth motion (a steady hum is normal), flag back at 12 o'clock.
**Fail:** see Troubleshooting. Buzzing without turning almost always means a coil pair is wrong.

---

## Stage G. Accuracy and speed sweep

`steps_per_second` is read once at startup, so each speed is a node restart. Restarting is safe
with the adapter plugged in (the node turns the coils off on exit and again on start), but do not
touch the wiring.

For each speed in the table:

1. Window 1: Ctrl+C, then start with the new speed:
   ```bash
   ./src/science_urc/launch/launchScript.sh stepper_node --ros-args -p steps_per_second:=200.0
   ```
2. Flag at 12 o'clock. Window 2 (after `docker exec` and `source` again, since the container
   restarted):
   ```bash
   ros2 topic pub --once /science/stepper/move_steps std_msgs/msg/Int32 "{data: 2000}"
   ```
3. When it stops: the flag should be back at 12 o'clock (2000 steps = exactly 10 turns). Any
   offset means the motor skipped steps.

| Speed (steps/s) | Turns per second | Time for 2000 steps |
|-----------------|------------------|---------------------|
| 100.0 | 0.5 | 20 s |
| 200.0 | 1 | 10 s |
| 400.0 | 2 | 5 s |
| 600.0 | 3 | 3.3 s |
| 800.0 | 4 | 2.5 s |
| 1000.0 | 5 | 2 s |

1000 steps/s is the node's default cap (`max_steps_per_second`); do not raise it during this test.

What to expect:

- The code starts and stops at full speed (no gradual speed-up), so at some speed the motor will
  fail to start or will stall and buzz. Record the highest speed that ends exactly at 12 o'clock.
- A stall at one speed with clean runs above and below it is resonance, a normal stepper effect
  at certain speeds in full step mode. Record it.
- The steps are timed in Python, so above a few hundred steps per second the timing can get
  uneven. If the motor sounds rough at high speed, note it; it may be the timing, not the motor.

**Pass:** at least 100 to 400 steps/s end exactly at 12 o'clock; every row recorded.

---

## Stage H. Heat and holding

### H1. Heat (2 minutes of running)

Restart at 200 steps/s (`steps_per_second:=200.0`), then:

```bash
ros2 topic pub --once /science/stepper/move_steps std_msgs/msg/Int32 "{data: 24000}"   # 120 s
```

During the run, every 30 s, hold a finger near the A4988 chip (do not press on it) and touch the
motor case briefly.

| Observation | Meaning |
|-------------|---------|
| Motor case warm to hot | Normal: these motors are rated for up to 80 °C above room temperature |
| Driver chip too hot to touch for 2 s | Add a heatsink before any longer run, or lower VREF |
| Motor stops for a few seconds, then resumes on its own | The A4988 overheated and shut itself off: lower VREF or add a heatsink |

**Pass:** the full 120 s run with no stops, flag back at 12 o'clock (24000 steps = 120 turns).

### H2. Holding torque

By default the coils turn off after each move (`disable_when_idle` is true): cooler, but the
shaft can be turned by hand. Test the other setting:

```bash
# Window 1: Ctrl+C, then
./src/science_urc/launch/launchScript.sh stepper_node --ros-args -p steps_per_second:=100.0 -p disable_when_idle:=false
```

```bash
# Window 2 (docker exec and source again first)
ros2 topic pub --once /science/stepper/move_steps std_msgs/msg/Int32 "{data: 50}"
pigs r 16     # want 0 (coils stay on after the move)
```

Try to turn the shaft by hand, gently. Then Ctrl+C in window 1 and try again.

**Pass:** with the node running, the shaft strongly resists turning; after Ctrl+C it turns
freely again. With the coils held on, the driver and motor heat up even while not moving, so
do not leave it in this state.

---

## Power down

1. Ctrl+C in window 1 (the coils turn off).
2. Unplug the adapter.
3. Measure VMOT to GND on the board and wait until it reads **under 1 V** (the capacitor holds
   its charge for a while).
4. Only now touch the wiring, or shut down the Pi with `sudo shutdown now`.

---

## Troubleshooting

| Symptom | Likely cause | Fix |
|---------|--------------|-----|
| `Cannot connect to pigpio daemon` | pigpiod did not start in the container | Check that no other container is running (`docker ps`); restart the node |
| `Trying to set parameter ... expecting type 'DOUBLE'` | Speed written as `100` | Write `100.0` |
| A `pub --once` command prints nothing in window 1 | The message went out before the node was found | Send the command again |
| `ros2: command not found` in window 2 | Setup not sourced | `source /opt/ros/humble/setup.bash` |
| `Error: No such container: urc_science` | Node not running | Start it in window 1 (E1) |
| `Move refused: Motor is already moving` | A move is still running | Wait, or send `stop` first |
| Motor buzzes or shakes but does not turn | A coil pair is split across 1A/1B and 2A/2B | Power down; redo Stage A; one pair on 1A/1B, the other on 2A/2B |
| Nothing at all: no hum, no torque, `Moving` in the log | Driver not enabled or no motor power | Check RST–SLP jumper, EN wire on pin 36, VMOT about 19 V, VDD 3.3 V, VREF not 0 V |
| Motor turns the wrong way | Normal (it depends on coil wire order) | Record it; swap one coil's two wires with power off if it matters |
| Turns, but ends off the 12 o'clock mark | Skipped steps | Lower speed; if that does not fix it, raise VREF (max 0.76 V on R068, with heatsink) |
| Stops and restarts on its own | Driver thermal shutdown | Lower VREF or add a heatsink |
| Coils energized before the node starts | GPIO 16 floats LOW until the node runs | Start the node before plugging in the adapter (power order) |
| Pi reboots or its power light flickers when the adapter goes in | Wiring fault touching Pi pins | Unplug everything; recheck Stage C; nothing from the jack may reach the Pi header |
| Driver smells hot or a component is burned | Hot-plugged motor, reversed supply, or a short | Replace the driver; recheck polarity (Stage B) and the power order |

---

## Results log

Copy this table into the Confluence testing guide or a team note with the date.

| Item | Result |
|------|--------|
| Date, testers | |
| Coil A wire colors / coil B wire colors | |
| Coil resistance A / B (Ω) | |
| Adapter voltage at the jack (V) | |
| Sense resistor marking | |
| Final VREF (V) and current limit (A) | |
| Stage E passed (yes/no, notes) | |
| Positive direction, looking at the shaft end (CW/CCW) | |
| Highest clean speed (steps/s) | |
| Speeds that stalled (resonance) | |
| Heat test: any thermal stops? Heatsink used? | |
| Holding test passed (yes/no) | |
| Problems and fixes | |

## Open items for the Science team

- What the stepper will drive and its travel limits. The code has no homing switch and no end
  limits: the position counts from 0 at every node start.
- Whether the coils should stay on between moves on the rover (`disable_when_idle`). Off is
  cooler; on keeps a load from back-driving the shaft.
- Whether a smooth speed-up at the start of each move is needed once there is a real load.
