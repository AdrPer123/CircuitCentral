# Control Award: Automated Turret Aiming and Data-Driven Shot Tuning

**Season:** BIOBUZZ (2026–2027)  **Robot software:** Java, FTC SDK 12.0, Pedro Pathing 3.x

> Fill-in markers: anything in **[brackets]** is a measurement or photo only the team can supply.
> We have not invented any results. Fill those in from real robot testing before submitting.

---

## 1. The problem we set out to solve

In BIOBUZZ, the most valuable action is LAUNCHING POLLEN into the upward-facing CELL of a HIVE to
TIP it (20 points, and 4 or 7 TIPS earn ranking points). The CELL opening is about 20 × 14 in. and
sits about 44 in. up in the middle of the field. To shoot reliably from anywhere, the robot has to
answer two questions every loop (roughly every **[X] ms**):

1. **Where do we point?** The turret must face the CELL while the driver is moving and turning.
2. **How hard do we shoot?** The flywheel speed has to match the distance to the CELL, and it has
   to recover between balls in a burst.

We split this into four control subsystems that work together:

| Subsystem | Sensor(s) | Control method | Code |
|---|---|---|---|
| Robot localization | goBILDA Pinpoint + 2 swingarm odometry pods (I²C 0) | Sensor fusion on the Pinpoint (encoders + IMU), read through Pedro Pathing | `pedro/Constants.java` |
| Turret aiming | Pinpoint pose + turret motor encoder (Limelight 3A as a secondary source) | Geometry → PD + static-friction feedforward | `TurretMechanismAdvanced.java` |
| Flywheel speed | Flywheel motor encoder | Closed-loop velocity PIDF on the hub | `OuttakeSetup.java` |
| Ball feeding | Timer-based (ElapsedTime) | Non-blocking state machine | `ShotFeeder.java`, `Stopper.java` |

All four meet in one OpMode, the **Shot Distance Tuner**, which we use to tune every one of them
on the field and to collect the data that links distance to flywheel speed.

---

## 2. Localization: knowing where the robot is

Everything in the aiming system starts from the robot's **field position (x, y) and heading**.

- **Hardware:** a goBILDA Pinpoint Odometry Computer with two goBILDA swingarm dead-wheel pods. The
  Pinpoint combines the pod encoders with its built-in IMU and reports a pose.
- **Configuration** (`pedro/Constants.java`): pod type, pod offsets from the robot's center
  (x pod −0.04 in., y pod −5.59 in.), and encoder directions. The Pinpoint forgets its settings when
  power is removed, so this configuration runs in every OpMode's `init()`.
- **Start pose:** the robot starts pushed flush into the field corner. Our robot is 17.75 in. wide,
  so its center is at **(8.875, 8.875) in., heading 0°**, and we set that as the start pose. This
  gives a repeatable "zero" with no extra sensors.
- **Why odometry and not vision for position:** the AprilTags in BIOBUZZ are on the bottom of the
  CELLS, and **they move when a HIVE tips**. A vision-only position would jump every time the field
  changes. Odometry depends only on our own wheels, so it stays consistent all match.

We also use the Pinpoint heading for **field-centric driving**: pushing the stick forward always
drives away from the driver, however the robot is turned. This lets the driver focus on driving
while the turret handles aiming.

---

## 3. Turret aiming: from position to motor power

### 3.1 Choosing the target

The field has two HIVES with two CELLS each. The code chooses the aim point from the **field
quadrant** the robot is in, so the turret always aims at the nearest CELL:

```
hiveX = (robot x ≤ 72) ? 59 : 85      // inches
hiveY = (robot y ≤ 72) ? 56 : 90
```

### 3.2 The geometry

Each loop we compute how far the turret is from pointing at the target:

1. **Bearing to target** (field frame):  `θ_target = atan2(hiveY − y, hiveX − x)`
2. **Turret angle relative to the robot**, from the turret motor encoder:
   `θ_local = ticks × 360° / (4 × 536.7)`
   (the motor has 536.7 ticks per revolution and drives the turret through a 4:1 gear reduction)
3. **Turret angle on the field:**  `θ_global = robot heading + θ_local`
4. **Aim error:**  `error = wrap(θ_target − θ_global)`, wrapped to (−180°, 180°] so the turret
   always takes the short way around.

Step 3 is what lets us **shoot while driving and turning**: when the robot rotates, the heading
changes, the error changes by the same amount, and the turret turns the opposite way to stay on
target.

**[Diagram suggestion: top-down field sketch showing the robot, the CELL point, θ_target, robot
heading and θ_local.]**

### 3.3 The controller

`TurretMechanismAdvanced.update()` turns the error into motor power with a PD controller plus a
feedforward term:

```
P term  = kP × error                         kP = 0.03
D term  = kD × (error − lastError) / Δt      kD = 0.001
kV term = kV × sign(error)                   kV = 0.04
power   = clip(P + D + kV, −1, 1)
if |error| < 0.2°: power = 0   (state AT_TARGET)
```

- **P** drives the turret toward the target, harder when it is further off.
- **D** reacts to how fast the error is changing. It damps overshoot and helps the turret keep up
  when the robot is turning.
- **kV (static-friction feedforward)** adds a small constant push in the direction of the error.
  With P alone, the push gets too weak to overcome gearbox friction once the error is small, so a
  turret can stop a little short of the target **[confirm this is what you saw]**. kV fixes that steady-state error without the windup problems
  of an integral term.
- **Δt is measured** each loop with an `ElapsedTime`, so the D term stays correct if the loop
  speed changes.
- **Deadband:** inside 0.2° the motor is turned off, so the turret does not buzz back and forth
  around the target.
- **Wire protection:** if following the error would turn the turret past its safe range (the code
  checks `θ_local + error ≥ 140°` or `≤ −270°`), the error is shifted by 360° so the turret
  unwinds the other way instead of wrapping its wires.
- **States** (`IDLE`, `TRACKING`, `AT_TARGET`, `LIMIT`) are shown on telemetry so drivers and
  programmers can see what the turret is doing.

### 3.4 Tuning the turret

We tuned kP and kD live with the gamepad (`limelightAlignmentTurretAdvanced`, and earlier in
`PDTuningWithOdometry`): D-pad left/right changes P, D-pad up/down changes D, and B cycles the step
size (0.1 → 0.001 → 0.0001 → 0.00001). We followed the standard order: raise P until the turret
reaches the target quickly, add D until the overshoot is gone, then add kV until small errors
close. **[Record the before/after: settle time, overshoot, final error.]**

### 3.5 Vision as a second source (Limelight 3A)

We also built `TurretTrackingLLandPinpoint`, which combines the camera with odometry:

- When the Limelight sees the CELL's AprilTag cluster with a **valid, fresh result** (less than
  300 ms old), the turret uses the camera's horizontal offset `tx` directly as its error.
- When the camera loses the tag (blocked by robots, wrong angle, old data), the turret falls back
  to the odometry error from section 3.2, so it **never stops aiming**.
- The Limelight pipeline switches with the field quadrant (pipelines 0–3), so the camera only looks
  for the tags of the CELL we are aiming at.

Because the tags move when a HIVE tips, our main tuner now aims with odometry only, and we use
vision to check and correct it. **[State which version you compete with.]**

### 3.6 How the design changed

| Version | What changed | Why |
|---|---|---|
| `TurretMechanismTutorial` (first) | PD only, power capped at 0.5, 1° tolerance, Limelight `tx` only | Starting point from a tutorial |
| `TurretTrackingLL` (Oct 2026) | Odometry pose added; turret stops when the tag is lost | **[Why? e.g. vision lost the target when the tag was blocked]** |
| `TurretTrackingLLandPinpoint` | Falls back to odometry aiming when the tag is lost | Keep aiming when the camera cannot see the tag |
| `TurretMechanismAdvanced` (current) | Added kV feedforward, full power, 0.2° tolerance, wire-wrap protection, state telemetry | Faster and more precise; removed steady-state error |

---

## 4. Flywheel speed control

- The flywheel uses the hub's built-in **velocity PIDF** (`RUN_USING_ENCODER`). We give it a target
  in encoder ticks/second, and the hub's own controller corrects the motor power using the motor
  encoder.
- Current gains: **P = 325, I = 0, D = 0, F = 15.2.**
  - **F (feedforward)** supplies most of the power needed for the target speed.
  - **P** corrects the speed drop when a ball passes through and takes energy from the wheel.
- **"READY" gate:** the robot only counts the flywheel as ready when it is within **±30 ticks/s**
  of the target. This is shown on telemetry, and data can only be recorded when READY.

### 4.1 Tuning with real shots, not an empty wheel

Our first tuner (`FlywheelTuner`) spun the wheel with no balls. It found good values for a free
wheel, but those did not show how the wheel behaves when several balls go through in a row. So
we added a **PIDF mode** to the Shot Distance Tuner that measures **real bursts**. Each time the
shoot trigger is held, it records:

| Measurement | What it tells us |
|---|---|
| Speed drop (target − lowest speed) | How much each ball slows the wheel |
| Number of dips below READY | Roughly one per ball, which confirms every ball was counted |
| Slowest recovery time (ms) | How long until the wheel is ready for the next ball |
| "Did NOT recover" warning | The gains are too weak for that speed |
| Peak motor current (A) | Whether we are pushing the motor too hard |

It keeps measuring for 1.5 s after the trigger is released, so the last ball's recovery is
counted. We change P, I and F with the D-pad and buttons between bursts and compare the numbers.
**[Add a table: gains tried → drop / recovery time. Include the old F 14.26 / P 4.11 if you tested
them.]**

---

## 5. Feeding the balls: the "kick" state machine

**Problem we found in testing:** a POLLEN ball waiting against the closed stopper rolls back under
the last transfer roller, where there is little grip. When we opened the stopper, the rollers
slipped and the ball spun in place instead of reaching the flywheel.

**Solution, `ShotFeeder`:** when the driver holds the shoot trigger, the feeder:

1. Opens the stopper right away, so the path is clear.
2. **REVERSE:** runs the transfer backward for **130 ms at 0.6 power**, which pulls the ball back
   onto the rollers.
3. **FEED:** runs the transfer forward, giving the ball a running start into the flywheel.
4. When the trigger is released, closes the stopper again (this also cancels a kick partway through).

```
 IDLE ──trigger pressed──▶ REVERSE ──130 ms──▶ FEED ──trigger released──▶ IDLE (stopper closed)
                              ▲                  │
                              └──REPEAT mode, after forward time──┘
```

- **Non-blocking:** each state is timed with an `ElapsedTime` and checked every loop. There is no
  `sleep()`, so driving, turret aiming and the flywheel keep updating during a kick.
- **Three modes**, switchable on the field: `ONCE` (kick once per press, our default), `OFF` (old
  behavior, for comparison) and `REPEAT` (kick before every ball).
- **Feed power is tunable** (1.0 down to 0.5). We found that at full feed power, the later balls
  in a burst fell short because they reached the flywheel before it had recovered. A lower feed
  power spaces the balls out. This links the feeder to the flywheel data in section 4.1.
- **The stopper** is a servo turning a spur gear on a short rack. IN = 0.190 blocks balls,
  OUT = 0.820 lets them through. These values were tuned on the robot so the rack never presses
  against its end stops (a servo pushing against a hard stop buzzes and heats up).

**[Results: % of balls that reached the flywheel with kick OFF vs. ONCE.]**

---

## 6. The Shot Distance Tuner: turning testing into data

`ShotDistanceTuner` is a single TeleOp that runs the full shooting system and records data. It
has four modes; clicking the right stick cycles through them:

| Mode | Purpose |
|---|---|
| **SHOOT** | Drive, auto-aim, set flywheel speed, shoot, and **record data points** |
| **KICK** | Tune the feeder's reverse time, reverse power, feed power and mode |
| **PIDF** | Tune flywheel gains while shooting real bursts (section 4.1) |
| **SERVO TUNE** | Tune flower-arm and stopper positions live |

The robot can drive and shoot in every mode except SERVO TUNE, so we tune in realistic conditions
without restarting the OpMode.

### 6.1 Collecting data

1. Drive to a spot on the field. The turret aims itself, and telemetry shows the distance to the
   CELL.
2. Turn on the flywheel and adjust its speed with the D-pad (steps of 100, 25 or 5 ticks/s) until
   shots score.
3. Press **A** to save a data point.

**A only saves if the turret is aimed (within 3°) and the flywheel is READY.** This keeps bad
data out: a point recorded while the turret was still moving, or the wheel was still spinning up,
would make the fitted curve wrong.

Each row written to `/sdcard/ShotSpeedData.csv` on the Control Hub contains:

```
distance_in, speed, actual_speed, robot_x, robot_y, robot_heading_deg, cell_x, cell_y, angle_off_cell_front_deg
```

- **actual_speed** next to the target speed lets us check the flywheel controller at the moment
  the shot was taken.
- **angle_off_cell_front_deg** records whether we shot from straight in front of the CELL or from
  the side, so we can check whether the shooting angle matters as well as distance.
- The file is **appended**: data from earlier practice sessions is kept. **Back** deletes the last
  point from the current session if we made a mistake.

### 6.2 From data to a speed formula

We copy the CSV into Desmos and fit a curve: **flywheel speed = f(distance)**.
**[Insert the Desmos graph, the fitted equation, and R².]** In competition TeleOp, the robot will
compute the distance from odometry every loop and set the flywheel to `f(distance)`
automatically, so the driver only drives and pulls the trigger.

### 6.3 Changing our method

Our first version recorded a **minimum and a maximum** scoring speed at each distance, to find the
scoring window and use the middle. On the field this took too long per point (we had to find both
edges, and the robot could not move between them), so we switched to **one confirmed scoring speed
per distance**. That lets us collect many more points in a practice session, and more points give
a better fit. This is a trade-off we made on purpose: more points over precise windows.

---

## 7. Making it easy for drivers and safe for the robot

- **Button edge detection:** every toggle uses "was pressed" checks, so one press is one action.
  At the end of each loop the tuner clears any presses the current mode did not use. Without this,
  a button pressed in one mode would fire as soon as we switched to another mode.
- **Telemetry for every mechanism** shows target and actual values (flywheel speed, turret state,
  distance, aimed or not, stopper IN/OUT, arms UP/DOWN, kick settings).
- **No movement after INIT** (rule G304.H): servo subsystems do not call `setPosition()` in
  `init()`. They move only after START.
- **Everything stops at the end** (rule G404): `stop()` sets the flywheel and intake to 0 and turns
  off the stopper servo's PWM signal.
- **Legal in competition** (rule R704): all tuning uses Driver Station telemetry and the gamepad.
  We do not use FTC Dashboard or other streaming tools, so nothing changes at an event.
- **Code structure:** each mechanism is its own class (`Stopper`, `ShotFeeder`, `OuttakeSetup`,
  `FlowerOpener`, `TurretMechanismAdvanced`) with `init()` and action methods, and the OpModes stay
  thin. The same `Stopper` and `ShotFeeder` code runs in the tuner and in TeleOp, so values tuned
  in one apply to the other.

---

## 8. Results and next steps

**[Fill in from testing:]**
- Turret: time to aim after a 90° robot turn, and aiming error while driving.
- Flywheel: speed drop per ball and recovery time, before and after PIDF tuning.
- Feeder: % of balls fed successfully with kick OFF vs. ONCE.
- Scoring: % of shots scored at near / mid / far distances using the fitted speed curve.

**Next steps:**
- Put the fitted speed-vs-distance curve into competition TeleOp, so speed is set automatically.
- Use the same aiming and speed code in AUTO, where the robot's position is already known from
  Pedro Pathing.
- Use a color sensor to count held elements (G407: at most 4) and reject opposing NECTAR (G408).
