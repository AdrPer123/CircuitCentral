# In-person test programs

Six test programs for the robot, on the branch `in-person-tests`. On the Driver Station they are TeleOps in the group
**In-person tests**. None of them changes the match code.

## Before every program

- The first run of each program is on blocks with the wheels off the floor, one hand on the stop button, and an adult there.
- **B on gamepad 1 is the emergency stop.** It cuts every motor. Press STOP and INIT to run again.
- Nothing moves during INIT. Programs 2 and 3 close the stopper servo at START.
- Buttons tapped before START are ignored. Press them again after START.
- If the screen says `NOT IN THE CONFIGURATION`, add the device with exactly the name it shows.
- If it says `LOOSE ENCODER PLUG`, the flywheel had full power for a moment before it was cut: 0.2 seconds if the encoder
  was already dead at the start, or half a second if the plug came loose later or the encoder counts backward. Check the
  cable before trying again.
- All flywheel speeds are the **motor's** RPM. On the old robot, the wheel may turn at another speed.
- The flywheel motor stays set to coast after these programs. Turn the robot off and on before going back to match code.

**Getting the results:** each run is saved as a new file in `/sdcard/InPersonTests`. Check that the screen says `SAVED`.
Then connect to the robot and run `adb pull /sdcard/InPersonTests`.

## 1. Encoder Readout

Finds out which gearbox the turret motor has. No motor gets power.

- **Setup:** cables clear, so the turret can turn 90° by hand.
- **Turret:** put the turret at a start mark and press **A** (zero). Turn it exactly 90° and press **Y**. Do this three
  times, going back to the start mark and pressing **A** each time.
- **Flywheel motor:** press **A**, turn the motor shaft 10 turns by hand, and press **X**.
- **Write down:** the three turret counts, the gearbox it shows, and the flywheel result.
- **Good result:** the same gearbox all three times (about 104 = 3.7, 384 = 13.7, 538 = 19.2) and `GOOD encoder`.
  If it says `no match`, check the 90° turn first.

## 2. Flywheel Burst Log

Shows how much the flywheel slows down during four quick shots. Do it three times.

- **Setup:** four pollen loaded, safety glasses on, nobody in front.
- **Buttons:** **X** flywheel, **D-pad up/down** speed (50 RPM steps), **RB** intake, hold **right trigger** to shoot.
- **Steps:** turn the flywheel on, wait for `READY`, and hold the trigger until all four are out. Then wait 2 seconds until
  `RECORDING` is gone. Reload and repeat.
- **Write down:** the LAST BURST lines after each burst.
- **Good result:** four dips, and each one recovers before the next shot. Fewer than four can mean that two shots were too
  close together to tell apart. The raw encoder counts in the file can show more.

## 3. Landing Test

Shows how much the landing spot varies over 10 shots at one speed.

- **Setup:** point the turret straight ahead by hand, mark where the robot stands, and put a tape measure on the floor.
- **Buttons:** **D-pad up/down** speed (only with the flywheel off, before the first shot), **X** flywheel,
  **RB** intake, **right trigger** one shot, **Back** if the last shot was a misfire.
- **Steps:** press **RB**, load **one** pollen, and press **RB** again to turn the intake off. The closed stopper holds the
  pollen. Wait for `READY` and pull the trigger once. Mark where it lands with the shot number. One pull feeds for
  1.5 seconds, even if you let go early. Only B or X stops it. Don't load the next pollen until the shot is saved, or it
  could be shot too.
- **Write down:** the distance and the sideways distance for each shot number. Type them into `distance_in` and `side_in`
  in the file. Skip the rows with `void` = 1. The next shot uses the same number again.
- **Good result:** 10 good shots, with the highest and lowest speed at the trigger close together. Then any spread on the
  floor doesn't come from the motor speed.

## 4. Odometry Drift Test

Shows how far off the Pinpoint's position gets in 2 minutes of driving. Do three runs.

- **Setup:** a tape mark on the floor and clear space. **Keep the robot still during INIT**, because the Pinpoint
  recalibrates then.
- **Buttons:** left stick drives, right stick turns, **LB** half/full power (starts at half).
- **Steps:** with the robot still on the mark, press **A**. Drive for 2 minutes, with turns and strafing. When the screen
  says so, drive back to exactly the same spot and direction, stop, and press **Y**.
- **Write down:** the four errors for each run: x, y, straight line and heading.
- **Good result:** small errors that are about the same each time. How well you line up with the mark is part of the error,
  so line up the same way each time. A `check the pods` warning means the position hardly changed in one direction.

## 5. Battery Test

Shows which batteries hold their voltage best. It takes up to about 3 minutes per battery.

- **Setup:** **fully charge every battery first**, or the results can't be compared. Wheels off the floor, **no pollen
  loaded**, batteries numbered with tape.
- **Steps:** pick the battery number with **D-pad up/down**, then press **Y**. The flywheel goes up to 3,000 RPM and
  coasts down 10 times by itself.
- **Write down:** the result, the resting and lowest voltage, and the shortest and longest time to reach speed.
- **Good result:** `PASSED 9 V CHECK`. `PRACTICE ONLY` means the voltage fell under 9 V. `TEST AGAIN` means at least one run
  never reached its speed.
- **Compare the lowest voltages of all the batteries.** One motor is only a light load, so a weak battery can still pass the
  9 V check. For matches, use the batteries whose voltage stayed highest.

## 6. Shooter Table Test

Runs the new shooter on the table. **Only with a mentor there.** Safety glasses on, covers on, main switch in reach, and
nobody in front of, behind or above the shooter.

- **Setup:** clamp the shooter down and plug the spare 6000 RPM motor (power **and** encoder) into the old robot's flywheel
  port. Before START, turn the wheel by hand. After START, check that the encoder count changes when you do it.
- **Buttons:** hold **right trigger** to spin and let go to cut the power. **D-pad up/down** picks 500, 1,000, 2,000 or
  3,000 RPM. **A** saves the speed for the next shot.
- **Steps:** start at 500 RPM and check the direction and the noise before going up a step.
- **Write down:** the landing distance next to each shot number. The shots are also listed at the top of the file.
- **Good result:** the measured RPM stays near the target. If the wheel turns the wrong way, stop and set
  `REVERSE_DIRECTION` to `true` in `ShooterTableTest.java`.
- When you lower the speed, the wheel coasts down to it first. That is on purpose, so the hub doesn't brake a heavy wheel.
