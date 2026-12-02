# IQ_auton_code

Autonomous base code for VEX IQ (2nd generation) robots, written in C++ for the VEX VS Code extension.
It gives a robot odometry (it knows where it is on the field) and motions such as "drive to this point"
and "turn to this heading", using a port of [LemLib](https://github.com/LemLib/LemLib) to VEX IQ.

Your team writes its own code on top of this base. **The only file you edit is `src/main.cpp`.**

## Start your team's project

1. On GitHub, press **Use this template** and create a repository for your team.
2. Clone it and open the folder in VS Code with the VEX extension installed.
3. In `.vscode/vex_project_settings.json`, change `"name"` to your team's project name and pick a `"slot"`.
4. Link your repository to the base, so you can take updates later. Do this now, before changing anything
   else (see **Get updates to the base**).
5. Work through **Robot setup** below, then **Tune the robot**.

## What is where

| Path | What it is | Edit it? |
|---|---|---|
| `src/main.cpp` | Your robot: mode, autonomous routine, driver control, robot setup | **Yes** |
| `sd/gains.txt` | Example tuning file for the SD card | Copy it to your card and edit that copy |
| `src/coach/`, `include/coach/` | Program start-up and the tuning tests | No |
| `src/lemlib/`, `include/lemlib/` | Odometry and motion library | No |

Leaving the base files alone is what lets you take updates later without losing your work.

## `src/main.cpp`

The file has four numbered sections.

1. **Mode** - `TUNING_MODE` chooses between the tuning tests (`true`) and your autonomous routine
   (`false`). `USE_DISTANCE_SENSORS` turns wall-distance position correction on or off.
2. **Autonomous** - your programming skills routine, in `autonomous()`. It runs when the brain's check
   button is pressed.
3. **Driver control** - how the controller drives the robot. Add your arm, claw or intake buttons here.
4. **Robot setup** - motor ports, robot sizes, sensors and starting gains.

Positions are in inches, headings in degrees (0 is straight ahead from where the robot starts, clockwise
is positive), timeouts in milliseconds and speeds from 0 to 127.

```cpp
void autonomous() {
    chassis.setPose(0, 0, 0);            // where the robot starts
    chassis.moveToPoint(0, 24, 4000);    // drive to x = 0, y = 24, allow 4 seconds
    chassis.turnToHeading(90, 2000);     // face 90 degrees
    chassis.moveToPose(12, 36, 0, 4000); // drive to a point and arrive facing 0 degrees
    chassis.waitUntilDone();
}
```

## Robot setup

In section 4 of `main.cpp`, every line marked `CHANGE` needs your robot's values:

- **Motor ports and direction.** Push the left stick forward: both sides should drive forward. If a side
  spins backward, flip its `true` / `false`.
- **Track width**, measured between the left and right wheels, in inches.
- **Wheel size** and **wheel rpm** (120 if the motor drives the wheel directly, 240 if geared 1:2 for speed).

Get these right before tuning. Wrong sizes make every distance and turn wrong, and no tuning fixes that.

## Tune the robot

Tuning uses a microSD card so you can change gains without re-downloading the program.

1. Format a microSD card as FAT32 and copy `sd/gains.txt` onto it.
2. Set `TUNING_MODE = true`, download the program, put the card in the brain and run the program.
   Keep the robot still for the first few seconds while the inertial sensor calibrates.
3. The screen shows `ALL ready`. Press the brain's **check** button: the robot runs a turn, a drive and a
   curved move, each out and back. Press any brain button to stop it early.
4. Move the card to a computer. `tunelog.csv` has one row per run (time, overshoot, how far off it
   stopped) and `trace.csv` has the robot's position every 20 ms during each run.
5. Edit `gains.txt` on the card, put it back in the brain and run again. No re-download is needed.

Tune turning first (`angular_` lines), then driving (`lateral_` lines):

- Set `kI` and `kD` to 0 and raise `kP` until the robot gets there quickly with a little overshoot.
- Raise `kD` until the overshoot goes away. If the robot stops well short and sits there, `kD` is too high.
- Leave `kI` at 0 unless nothing else works.

When you are happy, copy the numbers from `gains.txt` into section 4 of `main.cpp` so the robot works
without the card, and set `TUNING_MODE = false`.

### What to expect from a VEX IQ robot

These limits come from the hardware, so do not spend tuning time trying to beat them:

- The brain's inertial sensor reports a new heading only every 60 ms. Turns are repeatable to about
  2 degrees, not better.
- IQ motors can only be told a speed, not a voltage, and they are poor at holding very low speeds. A robot
  that stops just outside its target tends to sit still and then lunge. Widening `small_error` so the
  robot is allowed to finish where it naturally stops works better than raising `min_speed`.
- A 2 degree heading error puts the robot almost 1 inch off after driving 24 inches. Routines that line up
  against a wall now and then hold up better than long chains of turn-then-drive.

## Get updates to the base

A repository made from the template does not receive later fixes by itself, and at first Git does not
know the two are related. Link them once, **right after creating your repository**:

```bash
git remote add upstream https://github.com/TheDigimeister/IQ_auton_code.git
```

```bash
git pull upstream main --allow-unrelated-histories
```

Done straight away, this changes nothing: it only records that your project came from the base. If you
leave it until the base has changed, every changed file will show as a conflict the first time.

After that, whenever there is a new version of the base:

```bash
git pull upstream main
```

If Git reports a conflict in `src/main.cpp`, keep your own version of that file. The base version a robot
is running is shown on the brain screen as `base v1.0.0`.

## Credits

The motion library is a port of [LemLib](https://github.com/LemLib/LemLib) (stable branch), used under the
MIT license. See `include/lemlib/LICENSE`.
