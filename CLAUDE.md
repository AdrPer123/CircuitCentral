# CLAUDE.md

This file provides guidance to Claude Code (claude.ai/code) when working with code in this repository.

Standard instructions for working in this repository (FTC team robot code, based on the
FIRST-Tech-Challenge `FtcRobotController` SDK v12.0).

## Absolute Requirements

These rules are non-negotiable. Do not deviate from them without explicit approval from the team.

1. **Follow FIRST Tech Challenge Java regulations.**
   - All robot code must be Java, built with the official FTC SDK (`FtcRobotController`) and
     comply with the current season's FTC Game Manual (robot software rules) and the SDK's
     OpMode model.
   - Every runnable program is an `OpMode` or `LinearOpMode` registered with `@TeleOp` or
     `@Autonomous`. Do not add other entry points.
   - Respect the OpMode lifecycle: no motion before start (`waitForStart()` / `start()`),
     and stop all actuators promptly when the OpMode stops. In `LinearOpMode` loops, always
     check `opModeIsActive()`.
   - Hardware is only accessed through `hardwareMap` using names configured on the Robot
     Controller. Do not use unsupported/unofficial hardware access or modify the SDK in
     ways that violate competition rules.
   - Do not edit the `FtcRobotController` module; team code goes in `TeamCode`
     (`TeamCode/src/main/java/org/firstinspires/ftc/teamcode`).

2. **Drivetrain motor mapping (GoBilda motors).** The four drive wheels use GoBilda motors and
   must be retrieved from the hardware map with exactly these names:

   | Wheel        | Hardware map name |
   |--------------|-------------------|
   | Front left   | `leftFront`       |
   | Front right  | `rightFront`      |
   | Back left    | `leftBack`        |
   | Back right   | `rightBack`       |

   ```java
   DcMotorEx leftFront  = hardwareMap.get(DcMotorEx.class, "leftFront");
   DcMotorEx rightFront = hardwareMap.get(DcMotorEx.class, "rightFront");
   DcMotorEx leftBack   = hardwareMap.get(DcMotorEx.class, "leftBack");
   DcMotorEx rightBack  = hardwareMap.get(DcMotorEx.class, "rightBack");
   ```

   Use these names consistently in all OpModes and helper classes, and keep the Robot
   Controller configuration in sync with them.

   **Hardware map naming rule: snake_case.** Every *new* device name passed to
   `hardwareMap.get(...)` must be lowercase snake_case, matching the Driver Station configuration
   exactly (e.g. `flywheel_motor`, `left_intake_motor`, `stopper_servo`, `pinpoint`). The drive motor
   names above are the one existing exception; do not rename them unless the team asks, because
   the code and the Driver Station configuration must be changed together. When adding a new
   device, tell the team the exact name to enter in the Driver Station configuration.

3. **Localization via GoBilda Pinpoint on I2C port 0.** Robot coordinates (x, y, heading) are
   tracked by the GoBilda Pinpoint Odometry Computer, wired to **I2C port 0** on the hub.
   (Dec 13 2026: it is on the **Expansion Hub**; the Control Hub's I2C bus 0 holds the built-in
   `imu`. The configuration must list `pinpoint` as a goBILDA Pinpoint on the Expansion Hub I2C bus
   it is physically plugged into.)
   - Access it through the SDK driver `com.qualcomm.hardware.gobilda.GoBildaPinpointDriver`
     (see `FtcRobotController/.../external/samples/SensorGoBildaPinpoint.java` for reference).
   - Call `update()` every loop before reading the pose, and read position with
     `getPosition()` (`Pose2D`), always specifying `DistanceUnit` / `AngleUnit` explicitly.
   - Do not derive field position from drive-motor encoders; the Pinpoint is the source of
     truth for coordinates.

## Build & Deploy

Gradle multi-project build: `:FtcRobotController` (SDK app shell, do not edit) + `:TeamCode`
(our code). SDK libraries come from Maven (`org.firstinspires.ftc:*:12.0.0`) via
`build.dependencies.gradle`; shared Android config lives in `build.common.gradle`. Requires JDK 17
and the Android SDK (`ANDROID_HOME`).

This team develops on **Windows** (VS Code). Use `gradlew.bat` from PowerShell/CMD; `./gradlew`
only works in Git Bash/WSL.

```powershell
.\gradlew.bat :TeamCode:assembleDebug    # compile check, no robot needed - run after every change
.\gradlew.bat :TeamCode:installDebug     # build + install to the Control Hub (USB or ADB over WiFi)
.\gradlew.bat clean
```

Connect over WiFi with `adb connect 192.168.43.1:5555` (on the robot's network), check with
`adb devices`. After changing code, always run `assembleDebug` and fix every compile error before
saying the work is done. Never deploy to the robot unless asked.

**Java version:** Build with **JDK 17** (set `JAVA_HOME` to a JDK 17, e.g. Android Studio's bundled
`jbr`). JDK 17 is the compiler/Gradle runtime only: `build.common.gradle` sets the *language level*
to **Java 8** (`sourceCompatibility 1.8`) because the Control Hub runs Android 7 (minSdk 24). Do not
change that setting. Do not use newer Java syntax: no `var`, records, switch expressions, text blocks, `List.of()`, or
pattern-matching `instanceof`.

There are no unit tests or lint configuration; "testing" means running an OpMode on the robot
(e.g. `TeleopTest` to check drive motor directions).

## Code Architecture (TeamCode)

All sources are in `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/`; keep each file's
`package` matching its folder. OpModes are discovered by the SDK at runtime via their
`@TeleOp`/`@Autonomous` annotations — there is no manual registry.

The pattern is **subsystem classes + thin OpModes**. Subsystem classes (plain Java, not OpModes)
expose `init(HardwareMap)` and action methods. Note: none of the current subsystems has a `stop()`
method yet; add one when you next touch a subsystem.

**`BIOBUZZ/Teleop/`** — this season's TeleOp code:
- `MecanumDrive` — four drive motors (`RUN_WITHOUT_ENCODER` because the drive motor encoder
  cables are not plugged in; only use `RUN_USING_ENCODER` if all four are connected), BRAKE, right
  side reversed);
  robot-centric `drive(forward, strafe, rotate)` with power normalization, `moveXY(left, right)`,
  `driveFieldRelative(forward, strafe, rotate)` and `squareWithSign()` for joystick shaping.
  **Heading for field-relative drive currently comes from the hub IMU (`imu`), not the Pinpoint**,
  which conflicts with Absolute Requirement 3.
- `OuttakeSetup` — single flywheel `flywheel_motor` (velocity control in ticks/sec, PIDF
  `325, 0, 0, 15.2` in the `FLYWHEEL_P/I/D/F` constants; tuned in `ShotDistanceTuner` PIDF mode). The `release_servo` and `hood_servo` code is commented out because the
  robot has neither; balls reach the flywheel when the `Stopper` opens.
- `IntakeSetup` — two intake motors (`left_intake_motor` / `right_intake_motor`) and the intake
  `lift_servo` (`intakeLift()` / `intakeLower()`).
- `TeleopTest` (`@TeleOp`) — current main test TeleOp. Only initializes `MecanumDrive` and runs
  robot-centric drive on gamepad1; the intake/outtake/hood controls are commented out.
- `FlowerOpener` — two arm servos (`left_flower_servo`, `right_flower_servo`) that swing from straight up to just
  above the floor to open a FLOWER (`raise()` / `lower()` / `toggle()`). UP/DOWN positions are
  placeholders until tuned on the robot; DOWN must never touch the floor.
- `Stopper` — ball stopper servo (`stopper_servo`) on a short rack and spur gear: counterclockwise = IN
  (blocks balls), clockwise = OUT (`close()` / `open()` / `toggle()`). IN/OUT are placeholders
  until tuned; don't drive the rack into its end stops.
- `ShotFeeder` — no hardware of its own; drives the `Stopper` and returns the intake power while
  shooting. Optional "kick": transfer briefly backward, then full forward, so a ball resting
  against the stopper gets a running start; REPEAT mode cycles back/forward for every ball (used by
  `ShotDistanceTuner`, tuned in its KICK mode).
- `FlywheelTuner`, `servoTest` (`@TeleOp`) — tuning/test OpModes.
- `RedAllianceTeleOp` / `BlueAllianceTeleOp` (`@TeleOp` "Red TeleOp" / "Blue TeleOp") — competition
  TeleOps, no tuning; all code in `AllianceTeleOpBase` (turret aims at our HIVE, flywheel speed from
  `OuttakeSetup.speedForDistance`). Drive is robot-centric with plain powers (`MecanumDrive`), no Pedro
  following/hold; the Pinpoint is read with Pedro's `PinpointLocalizer` only for turret aim. Start pose comes from `PoseStorage` (set by AUTO) or the alliance's
  start corner; blue = red mirrored across x = 72 (check on the robot).

**`BIOBUZZ/Auto/`** — competition AUTOs, all code in `AllianceAutoBase` (Pedro paths, same turret
aiming / flywheel formula / kick as TeleOp; each volley kicks ONCE, then REPEAT; saves the end pose to
`PoseStorage`). `RedAuto` / `BlueAuto`: shoot 4 → turn in place → GARDEN pickup → SHOOT_B → PARK.
`RedAutoShootPark` / `BlueAutoShootPark`: shoot 4 → PARK. `RedAutoPark` / `BlueAutoPark` ("Park Only"):
start flush in the far corner of the side wall (8.875, 135.125, 0°), drive straight to PARK, nothing else. Red setup: back flush on the left wall,
facing 0°, start (9.17, 32.85). Blue = red rotated 180° about the field center (`BLUE_USES_ROTATION`,
not verified on a real field). Turtle Tracer files for the paths are in `paths/` at the repo root.

**`BIOBUZZ/LimeLight/`** — Limelight 3A and turret aiming:
- `LimelightSetup` — Limelight wrapper (`limelight`).
- `TurretMechanismTutorial`, `TurretMechanismAdvanced` — turret motor (`turret_motor`) control classes.
- `TurretTrackingLL`, `TurretTrackingLLandPinpoint`, `limelightAlignmentTurretAdvanced`,
  `PDTuningWithOdometry` (`@TeleOp`) — turret tracking / tuning OpModes (some use Pedro).
- `AprilTagLimelightTest`, `AprilTagLimelightPoseTest` — AprilTag test OpModes.

**`BIOBUZZ/pedro/`** — Pedro Pathing `Constants` (drive motor names, Pinpoint localizer config)
and the Pedro tuning procedures. **`BIOBUZZ/TeleopOutline.java`** — empty planning class.

**`Teleop/Localization.java`** — wraps `GoBildaPinpointDriver` (`pinpoint`); not yet used by any
OpMode. (Untracked in git at the time of writing.)

**`DECODE_Archive/`** — last season's (DECODE) code, kept for reference. **Do not edit it**, and
don't copy hardware names from it without checking the current Driver Station configuration.

### Hardware names used in code

Every name passed to `hardwareMap.get(...)` / `hwMap.get(...)` in `BIOBUZZ/` and `Teleop/`:

| Device | Name | Used in | snake_case? |
|---|---|---|---|
| Front left drive | `left_front_motor` | `MecanumDrive`, `pedro/Constants` | yes ⚠ see below |
| Front right drive | `right_front_motor` | `MecanumDrive`, `pedro/Constants` | yes ⚠ |
| Back left drive | `left_back_motor` | `MecanumDrive`, `pedro/Constants` | yes ⚠ |
| Back right drive | `right_back_motor` | `MecanumDrive`, `pedro/Constants` | yes ⚠ |
| Pinpoint (Expansion Hub I2C) | `pinpoint` | `Teleop/Localization`, `pedro/Constants` | yes |
| Hub IMU | `imu` | `MecanumDrive`, AprilTag test OpModes | yes |
| Flywheel | `flywheel_motor` | `OuttakeSetup` (so `ShotDistanceTuner`), `FlywheelTuner`, `servoTest`, `PDTuningWithOdometry` | yes |
| Intake motors | `left_intake_motor`, `right_intake_motor` | `IntakeSetup` | yes |
| Intake lift servo | `lift_servo` | `IntakeSetup` | yes |
| Turret motor | `turret_motor` | `TurretMechanismTutorial`, `TurretMechanismAdvanced` | yes |
| Limelight 3A | `limelight` | `LimelightSetup` and the LimeLight OpModes | yes |
| Turret servo (D-pad up/down) | `turret_servo` | `PDTuningWithOdometry`, `servoTest`, `FlywheelTuner` (variable `turretServo`) | yes |
| Flower opener arms | `left_flower_servo`, `right_flower_servo` | `FlowerOpener` (used by `PDTuningWithOdometry` [X] and `ShotDistanceTuner` [LB]; tuned in ShotDistanceTuner SERVO TUNE mode, gamepad2 in PDTuning) | yes |
| NECTAR blocker servo | `nectar_blocker_servo` | `NectarBlocker` (UP/DOWN; tuned in ShotDistanceTuner SERVO TUNE mode with Back, Y/A, left stick click; optional, skipped if not in the config) | yes |
| Ball stopper servo | `stopper_servo` | `Stopper` (used by `PDTuningWithOdometry` [B] and `ShotDistanceTuner` [hold A]; tuned in ShotDistanceTuner SERVO TUNE mode, gamepad2 in PDTuning) | yes |

Flags:
- ⚠ **Drive motor names conflict with Absolute Requirement 2**, which says `leftFront` /
  `rightFront` / `leftBack` / `rightBack`. The code uses `left_front_motor` etc. The team must decide
  which is correct and update the Driver Station config and the other side to match.
- Dec 2026 rename (pattern: side, then part, then `_motor`/`_servo`): `turret`→`turret_motor`,
  `flywheel`→`flywheel_motor`, `intake_motor_left/right`→`left/right_intake_motor`,
  `stopper`→`stopper_servo`, `left/right_flower_arm`→`left/right_flower_servo`. The matching Driver
  Station config is `biobuzz_robot` on the Control Hub; older configs still use the old names.
- The Pedro `ThreeWheelTuner` / `ThreeWheelIMUTuner` procedures use placeholder names (`lf`, `lr`,
  `rf`, `rr`) that don't match any device above; they are unused unless the team switches to
  three-wheel odometry.
- `outtake_motor_right` is no longer used in `BIOBUZZ` code (single flywheel).

Pedro Pathing **is** a dependency (in `build.dependencies.gradle`): `com.pedropathing:revhub:3.0.2`
and `com.pedropathing:tuning:1.0.3`. Write Pedro code for **version 3.x** and check the official docs
(https://pedropathing.com) for the current API; Pedro's API changed between major versions. Do not
change these versions unless the team asks. For simple timers in TeleOp, prefer the SDK's `ElapsedTime`.

## Coding Rules

- **Never block the loop** in iterative OpModes: no `sleep()`, `Thread.sleep()` or `while` waits
  inside `loop()`. Use `ElapsedTime` and state flags instead.
- Gamepad toggles use the existing "was pressed" edge-detection pattern (e.g. `lbWasPressed`).
- New mechanisms get their own subsystem class in `BIOBUZZ/Teleop/` with `init(HardwareMap)` and `stop()`,
  and every subsystem must be stopped in the OpMode's `stop()`.
- Add telemetry for any new mechanism (target and actual values).
- Use clear variable names; never name a variable the same as a class (e.g. not `Timer`).
- Keep changes small and explain what changed and what to test on the robot.

## Safety

Code runs on a real robot. When changing drive, flywheel or servo logic, say what the robot will
do differently and remind the team to test on blocks or with the stop button ready.

## BIOBUZZ Season (2026-2027) — Game Summary for Programmers

Summarized from the BIOBUZZ Competition Manual (version TU04). The manual is the authority; check
for newer Team Updates before relying on exact numbers.

**Match structure:** 30 s AUTO → 8 s transition (no powered movement) → 2:00 TELEOP. Two alliances
of 2 robots. Red alliance area is on the audience's left. Red side of the field = tile columns A–C,
blue side = D–F.

**Field and elements:**
- 144 × 144 in. field (36 tiles of 24 in.). Robot must start inside an **18 in. cube**. It may
  hold that size by pre-positioning servos/motors during INIT (R103), but must not stall motors
  against hard stops while waiting.
- **HIVE** (field center): one red and one blue HIVE, each with 2 **CELLS** on a pivot (pivot axis
  ~43.95 in. up; CELL opening ~20 × 14 in.). LAUNCHING enough elements into the upward-facing CELL
  **TIPS** the HIVE.
- **FLOWERS** (4, on the perimeter wall): top opening ~4 in. diameter, ~21.5 in. above the tiles.
  Elements go in at the top; POLLEN can be pulled out of a retrieval opening at the bottom.
- **GARDEN**: alliance-colored taped zone in opposite field corners. **LOADING ZONE**: ~23 × 11 in.
  zone next to each alliance area (used for PARK).
- Scoring elements: **POLLEN** = 40 yellow ~2.8 in. balls; **NECTAR** = 8 red + 8 blue ~3.6 in.
  balls. Sizes vary, so design intakes and launchers with tolerance.

**Scoring (Table 10-2):**

| Achievement | AUTO | TELEOP |
|---|---|---|
| LEAVE (no longer touching the perimeter wall) | 3 | – |
| PARK (at least partly in the LOADING ZONE) | 5 | 5 |
| HIVE TIP | 20 | 20 |
| POLLEN/NECTAR left in an upward-facing CELL at match end | – | 2 each |
| Bottom NECTAR bonus (per FLOWER) | – | 5 |
| POLLEN/NECTAR in an owned FLOWER | – | 2 each |
| POLLEN/NECTAR in your GARDEN | – | 1 each |

- FLOWER owner = alliance with the top-most NECTAR of its color in that FLOWER.
- Ranking points: SWARM (LEAVE + PARK ≥ 16), POLLINATOR 1 (≥ 4 TIPS), POLLINATOR 2 (≥ 7 TIPS),
  plus 3 for a win and 1 for a tie. These are the standard-event thresholds; championships differ.
- Each TIP lets the human player enter 1 of the 5 staged NECTAR. All remaining NECTAR may enter at
  1:00 left.

**Setup:** Each robot starts touching **exactly 4 pre-loaded POLLEN**, touching the perimeter wall,
on its own side, not in the LOADING ZONE, and not touching a FLOWER. It must be motionless after INIT.

**Rules that affect code:**
- **G305:** an OpMode must be selected and INIT pressed every match, and an AUTO OpMode needs the
  30 s timer. If you have no real auto, keep a do-nothing `@Autonomous` with `preselectTeleOp` so
  the TeleOp loads automatically.
- **G304.H / G403:** no powered movement after INIT completes, or during the AUTO→TELEOP
  transition. If our TeleOp's `init()` moves servos, the drivers must wait for TELEOP to start
  before pressing INIT. Prefer initializing servos to the same positions AUTO ended in.
- **G404:** no powered motion after TELEOP ends. Stop all actuators in `stop()`.
- **G401:** drivers can't touch the controls during AUTO (except start/stop), so AUTO must be fully
  self-contained.
- **G402:** stay on our side (columns A–C or D–F) during AUTO. Crossing over is risky.
- **G407:** a robot may control **at most 4 scoring elements** at once. Count held elements in
  code if we add sensors.
- **G408:** never control opponent-colored NECTAR. Use color detection to reject or eject it.
- **G410:** NECTAR may not enter a FLOWER until **1:00 left** in the match (major foul per NECTAR).
  Consider a TeleOp timer (`ElapsedTime` started in `start()`) that locks out FLOWER NECTAR
  placement until 60 s remain.
- **G417:** the HIVE may only be tipped by LAUNCHING into the upward CELL. Don't ram the frame or
  shoot at the outside or bottom of a CELL.
- **G409:** don't catch elements falling from a TIPPED HIVE before they hit something else.
- **G405:** don't deliberately launch elements out of the field.

**Robot control rules (R7xx):**
- **R704.D:** during matches, only the Driver Station app may stream data. **Panels / FTC
  Dashboard and other streaming tools are prohibited in competition.** Use them only for practice
  and tuning, and make sure nothing breaks when they aren't connected. No continuous video stream.
- **R702:** Limelight 3A is the only legal programmable vision coprocessor (3G, OpenMV and OAK are
  illegal). Don't modify firmware on other coprocessors (the Pinpoint can only get official firmware
  updates).
- **R701:** one Control Hub plus at most one Expansion Hub. **R707/R708:** USB is for UVC webcams,
  Limelight, hubs and the Expansion Hub only.
- **R705/R711:** name devices `<team#>-RC` / `<team#>-DS`, use a non-default Control Hub Wi-Fi
  password, and turn Bluetooth off.
- **R501:** legal motors include goBILDA 5000/5200-series Yellow Jacket, REV HD Hex/Core Hex,
  NeveRest, Yuksel and Maverick.

**AprilTags:** 36h11 family, 3.25 in. tags arranged in **clusters of 4** on the bottom face of each
CELL. Blue audience-side CELL = IDs 38–41; get the other IDs from manual Fig. 9-17. **The tags move
when a HIVE tips, so don't use them for absolute field localization** (the Pinpoint is our
localization source). Use them for aiming at the CELL.
- FTC SDK **v12.0** is the official BIOBUZZ release. It adds AprilTag *cluster* detection,
  `getCurrentGameTagLibrary()` returns BIOBUZZ tags, and each cluster's origin is the center of the
  CELL opening, which makes a good aim point. It is a **breaking change**: detections must be cast
  to `AprilTagSingleDetection` or `AprilTagClusterDetection`. This repo is on SDK **12.0.0**, so
  use the BIOBUZZ tag library and these detection types. SDK 11.2+ needs Gradle 9.1, AGP 8.13.2 and
  Android Studio Narwhal 3 Feature Drop or later.

## Java for FTC — Practices (from *Learn Java for FTC*, Alan G. Smith)

Summarized from the free book (https://github.com/alan412/LearnJavaForFTC, May 2026 edition). Use
these patterns in our code:

- **Mechanism classes + thin OpModes:** each mechanism is a plain class with private hardware
  fields, `init(HardwareMap)`, and action methods. OpModes hold mechanisms as members. This is our
  existing subsystem pattern.
- **OpMode lifecycle:** `init()` runs once on INIT, `init_loop()` repeats until START, `start()`
  runs once, `loop()` repeats, `stop()` runs once. **Reset state variables and timers in `start()`**,
  not only in field initializers, because a re-run without restarting the app keeps old values.
- **Edge-triggered toggles:** `if (gamepad1.a && !aAlreadyPressed) { on = !on; } aAlreadyPressed =
  gamepad1.a;`, then actually apply the new state to the hardware. Forgetting to apply it is a
  common bug. The SDK also has built-ins like `gamepad1.dpadRightWasPressed()`, but keep our
  existing `...WasPressed` boolean pattern for consistency.
- **Autonomous as a state machine:** use an `enum State { ... }` with a `switch` in `loop()`,
  rather than int or String states, so the compiler catches typos. Always `break;` each case
  (comment any intentional fall-through). Show the current state in telemetry.
- **Timing:** record `lastTime` (or reset an `ElapsedTime`) when entering a state, and compare with
  `>=`, never `==`. Time is fractional, so an exact match almost never happens.
- **Mecanum math:** `lf = f + r + rot; rf = f - r - rot; lb = f - r + rot; rb = f + r - rot`, then
  divide all four by `max(1, |largest|)` so the turn ratios stay correct. `forward =
  -gamepad1.left_stick_y` (stick Y is inverted). If the robot drives backward, flip which motors are
  `REVERSE`.
- **Field-centric drive:** convert (forward, right) to polar, subtract the robot heading,
  `AngleUnit.normalizeRadians(...)`, convert back, then `drive(...)`. We take heading from the
  Pinpoint, not the hub IMU.
- **Pinpoint:** it does **not** keep its configuration across power cycles, so configure it
  (`setOffsets`, `setEncoderResolution`, `setEncoderDirections`) in every OpMode's `init()`.
  `resetPosAndIMU()` recalibrates the IMU (~0.25 s) and the robot must be still while it runs.
  `update()` every loop, or `getPosition()` returns stale data. Use `setPosition(...)` to set the
  start pose.
- **Limelight 3A:** `pipelineSwitch(n)` in `init()`, `limelight.start()` in `start()`, and check
  `result != null && result.isValid()` before using any result.
- **Control theory:** use open loop for intakes. Closed loop (bang-bang with a deadband, P, then
  PIDF) is for positions and velocities. Tune in order: raise kP until it reaches the target, then
  kI only if steady-state error remains (often keep 0), then kD to damp oscillation. Use kF for
  gravity or flywheel feedforward. Prevent integral windup by clamping the integral sum and
  resetting it when the target changes. "Good enough" beats endless tuning.
- **Built-in PIDF:** cast to `DcMotorEx` and call `setPIDFCoefficients(runMode, new
  PIDFCoefficients(p, i, d, f))`. Note the argument order is **p, i, d, f** (the book's listing
  swaps i and d by mistake). Call `setTargetPosition()` *before* switching to `RUN_TO_POSITION`, or
  the OpMode throws. A loop-side PID in our code reacts faster than the hub's built-in one.
- **Constants:** use `static final` with `ALL_CAPS` names for tunable values (powers, positions,
  thresholds) instead of magic numbers.
- **Telemetry formatting:** `telemetry.addData("Pos", "x:%+.2f y:% .2f", x, y)`, and
  `telemetry.addLine("Label | ").addData(...)` puts several values on one line.
- **Interfaces vs. inheritance:** prefer simple inheritance or an abstract base class when code is
  shared. Use an interface only when a class must satisfy several contracts.
- **Java gotchas:** names are case-sensitive, every `(`/`{` needs its match, statements end in
  `;` (but not after a `}` or a method/class header), and fields default to `0`/`false`/`null`.

## Reference

- FTC SDK docs: https://ftc-docs.firstinspires.org and the `FtcRobotController` samples folder
  (`FtcRobotController/src/main/java/org/firstinspires/ftc/robotcontroller/external/samples`).
- Game rules: BIOBUZZ Competition Manual — https://ftc-resources.firstinspires.org/ftc/game/manual
  (Team Updates: https://ftc-resources.firstinspires.org/ftc/game). Put a copy in `docs/` when
  convenient.
- AprilTag clusters (SDK 12): https://ftc-docs.firstinspires.org/apriltag-clusters
- *Learn Java for FTC* (free PDF): https://github.com/alan412/LearnJavaForFTC
- Control theory: https://www.ctrlaltftc.com/

## Skills

FTC skills (e.g. `pinpoint`, `pedro-pathing`) may be installed as Claude Code plugins from the
`ftc-claude` marketplace; use them when relevant. If a skill's advice conflicts with this file or
the current library docs, this file and the docs win. The `pedro-pathing` skill does not say which
Pedro version it was written for: if its advice doesn't match Pedro 3.x or fails to compile, follow
the official Pedro docs and tell the user the skill looks outdated.

## Team Git Workflow

- Repo: `AdrPer123/CircuitCentral` (a fork of FIRST's FtcRobotController; it is the team repo).
- Adriano (VS Code) and Daryn (Android Studio) share the `DarynCode` branch. Work and commit there
  unless told otherwise. Never commit to other teammates' branches.
- Before pushing: run `.\gradlew.bat :TeamCode:assembleDebug` and fix all errors, then `git pull`,
  then `git push`. Never push code that doesn't compile.
- Never use `git push --force`, `git reset --hard`, or rebase on shared branches.
- If a pull causes a merge conflict, stop and show the conflicts to the user instead of choosing
  sides automatically.
- Keep commits small, with clear messages describing what changed.
- Don't reformat whole files; only change the lines needed.
- `master` is protected and holds only robot-tested code. Changes reach it through a pull request.
  The PR's base repository must be `AdrPer123/CircuitCentral`, never `FIRST-Tech-Challenge/FtcRobotController`.
- Only commit, push, or open PRs when the user asks.
