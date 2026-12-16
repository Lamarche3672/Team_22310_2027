# Team 22310 robot code

Everything our robot runs in a match is in this folder. This page says how to drive it, how the code is laid out, what to check before a comp, and what changed.

It builds and passes the desktop tests and the simulator. **The camera aim, the one-button shot speed and the new flywheel control have not been proven on the real robot yet.** Do the checklist in "Before a comp".

There are two match teleops. **MAIN TELEOP** is for the robot with the fixed shooter. **MAIN TURRET TELEOP** is for the turret robot: see "Turret robot" below. **The turret teleop has never run on a robot**, so do its setup list before driving it.

## Controls

![controls](controls.svg)

| Gamepad 1 (mechanisms) | Does |
|---|---|
| RIGHT TRIGGER | Intake |
| LEFT TRIGGER | Spit everything out (beats everything else). The index runs slowly so pollen don't get thrown |
| RIGHT BUMPER (hold) | Spin up the shooter to the set speed |
| LEFT BUMPER (hold) | Shoot: the index runs for as long as it is held |
| BACK | Open / close the shooter tuning menu. Closed, the D-PAD and X do nothing |
| D-PAD left / right | Menu open: pick a shooter number on the screen: Speed, P, I, F, Feed on, Feed off |
| D-PAD up / down | Menu open: change that number (hold to keep going). Saved by itself |
| X (hold 1 second) | Menu open: shooter numbers back to default |

| Gamepad 2 (driving) | Does |
|---|---|
| LEFT STICK | Drive (field-centric) |
| RIGHT STICK | Turn |
| LEFT TRIGGER (hold) | Auto aim at our hive |
| RIGHT TRIGGER (hold) | Slow mode |
| START (tap) | Make the way the robot faces "forward" |

Before START, on either gamepad: **X = blue alliance, B = red alliance**. After an auto it already knows.

**To shoot:** hold RIGHT BUMPER, wait for gamepad 1 to buzz (wheels ready), then hold LEFT BUMPER. LEFT BUMPER runs the index the moment you press it, so pressing it before the buzz sends pollen into slow wheels. Gamepad 2 buzzes when the aim is locked.

## Turret robot (MAIN TURRET TELEOP)

The shooter sits on a turret turned by two geared Axon MINI MK2 servos. The turret aims left and right, the hood sets the launch angle, and the flywheel speed follows the distance to the hive once a few shots have been saved (see "Shot speed by distance"). The turret points itself at our hive, so nobody has to turn the robot to shoot. A gate servo in front of the flywheels holds the pollen until you shoot.

| Gamepad 1 (mechanisms) | Does |
|---|---|
| RIGHT TRIGGER | Intake and index together: pollen are carried up and wait at the gate |
| LEFT TRIGGER | Spit everything out (intake, index and shooter backwards, gate open) |
| RIGHT BUMPER (hold) | Spin up the shooter |
| LEFT BUMPER (hold) | Shoot: the gate opens and the intake and index push pollen into the wheels |
| Y | Turret AUTO / MANUAL. It starts in AUTO. Two buzzes = AUTO, one = MANUAL |
| RIGHT STICK left / right | AUTO: nudge the aim left / right (up to 10 degrees, kept for the rest of the match). MANUAL: turn the turret |
| RIGHT STICK click | AUTO: nudge back to 0. MANUAL: turret straight ahead |
| BACK, D-PAD, X | Shooter menu, same as MAIN TELEOP, plus a "Shot here" line (see below) |

Gamepad 2 is the same as MAIN TELEOP. LEFT TRIGGER turns the whole robot to face the hive; with the turret you only need it when the TURRET line says OUT OF REACH (gamepad 2 buzzes when that starts).

**To shoot:** hold RIGHT TRIGGER to load (the pollen stop at the gate), hold RIGHT BUMPER, wait for the buzz, check the TURRET line says LOCKED, then hold LEFT BUMPER.

### How the turret knows where the hive is

Best first:

1. **The Limelight.** It is fixed to the chassis and looks out of the front. Whenever it sees our hive, that picture says which way the hive is and roughly how far, and the hive is pinned to a spot on the Pinpoint's x/y map.
2. **Odometry.** When the camera can't see the hive (with a turret the robot usually faces somewhere else), the turret keeps aiming at that spot from wherever the Pinpoint says the robot is, while it drives and turns. Every new picture corrects the spot, so odometry drift never builds up while the hive is in view.
3. **Camera and gyro, no x/y.** With an odometry pod unplugged there is no x/y. The turret then uses the camera plus the gyro, like the auto aim: fine while turning, but it can't follow the robot driving sideways, and it lets go of the hive 1.5 s after the camera loses it.
4. **Camera only.** With no Pinpoint at all, the turret just follows the camera, so it only aims while the hive is in front of the robot.

At the start of teleop it needs to see the hive once. If the TURRET line says "waiting for the hive", point the robot at it (gamepad 2 LEFT TRIGGER). One look is enough; after that odometry carries it.

- **Only the down cell in view** (turning away, the up cell's sticker often leaves the picture first): that picture is ignored, and the turret stays on the up cell from odometry. When the hive tips, the new up cell takes over as soon as the camera sees both stickers.
- **Pinpoint restart** (its cable blipped): the turret sends the Pinpoint its pod settings again and finds the hive afresh with the camera. Driving still needs the START tap, as before. A few missed Pinpoint reads are not a restart: the turret carries on from the last good reading.

The TURRET line says LOCKED (within 2 degrees), "turning, N deg to go", or OUT OF REACH, and in brackets where the aim came from (camera / odometry and how long ago the camera saw the hive / camera + gyro, no x/y / camera only, no gyro) and how far the hive is. "(guess)" after the distance means it has not measured it yet: one tag in view gives no distance, so until it sees two tags or the robot has moved a bit it assumes 80 inches. The direction is still right.

### Turret setup (do once, in this order)

The robot runs the continuous-rotation turret now, so for the setup in use see **Continuous-rotation Axons** below. These steps are the older two-positional-servo wiring, which the code falls back to only when the turret servos are configured as normal Servos.

1. **Robot config.** Add `turretServo1` and `turretServo2` as positional Servo entries and check the feed gate is named `gate_servo`. If powering the Axons directly from a REV hub, use separate port pairs and lower their power limits in the programmer. An Axon MINI MK2's rated stall current exceeds the hub's 2 A per pair. [Axon wiring and power guidance](https://docs.axon-robotics.com/servos/quickstart) · [REV Control Hub specs](https://docs.revrobotics.com/duo-control/control-system-overview/control-hub-basics)
2. **Axon programmer.** Verify both MINI MK2s are in positional Servo Mode and have matching travel settings. The code sends pulses from 500 to 2500 microseconds. The resulting turret travel depends on both the servo settings and the gears. [MINI MK2 specs](https://docs.axon-robotics.com/servos/mini)
3. **Mesh at straight ahead.** With the gears unmeshed and the Limelight facing away from the hive, INIT and START to centre the servo at 0.5. Stop and power off before fitting the gear with the turret straight ahead.
4. **Direction, one servo at a time.** Power down before swapping which servo is connected. With the Limelight facing away from the hive, START, press Y for MANUAL and gently push the right stick RIGHT. If the turret turns left, flip that servo's sign in `Turret.leftSign`. Repeat for the other servo.
5. **Measure turret travel.** With one servo powered at a time, command a small move from straight ahead in MANUAL. Measure the actual turret move and compare it to the commanded "Turret angle" on the Driver Station. Multiply `TURRET_DEGREES_PER_SERVO_SWEEP` by the measured angle divided by the displayed angle, using their magnitudes. For example, 10 degrees measured against 20 displayed would turn 350 into 175. Check that both servos give the same movement before connecting them together.
6. **Set limits.** Set `LEFT_LIMIT_DEGREES` and `RIGHT_LIMIT_DEGREES` inside the measured clearance of the turret and its wires. The right limit is negative.
7. **Run both together.** Start at centre. If the servos hum or warm up while holding, stop and check the gear mesh, the signs and the straight-ahead positions in `Turret.straight`. The second centre can be trimmed in 0.005 steps.
8. **Measure** the turret and camera offsets from the Pinpoint's tracking point. Put the turret offsets in `TURRET_FORWARD_INCHES` and `TURRET_LEFT_INCHES`, and the camera offsets in the first two arguments to `new HiveSpot(...)`. A few inches matter close to the hive.
9. **Odometry.** The turret teleop sets up the Pinpoint's pods from the Pedro settings, so the Pedro localizer tuning has to be right. Check: see the hive, turn away, drive around; the TURRET line should say "odometry" and stay LOCKED.
10. **The gate.** Set `GATE_SHUT` and `GATE_OPEN` in `Shared/IntakeAndIndex.java` (0.5 and 0.2 now are guesses). A REV Smart Robot Servo does about 270 degrees over its range out of the box, so 0.3 apart is about 80 degrees.

The turret settings are in `FinalTeleOp/MainTurretTeleOp.java`. The gate settings are in `Shared/IntakeAndIndex.java`.

If it is wrong on the robot:

| Problem | Change |
|---|---|
| Turret turns the wrong way | Check both signs in `Turret.leftSign` |
| Servos hum or get hot while still | Check the second position in `Turret.straight` and both signs in `Turret.leftSign` |
| Always a bit left or right | `TURRET_AIM_OFFSET_DEGREES` (+ aims further right) |
| Falls behind the hive while the robot spins | raise `TURRET_LAG_SECONDS` (try 0.08) |
| Swings past the hive and back | lower `TURRET_LAG_SECONDS` (try 0.03) |
| A hub resets when the turret swings | Check servo power and port pairs. Lower `MAX_SERVO_SWEEPS_PER_SECOND` to slow large moves |
| Pollen jam at the gate while loading | lower `INDEX_LOAD_POWER` in `Shared/IntakeAndIndex.java` |
| The gate gets stuck half open on a pollen when you shoot | raise `GATE_SWING_SECONDS` in `Shared/IntakeAndIndex.java` (try 0.25) |

### Continuous-rotation Axons

MAIN TURRET TELEOP supports one CR servo with two absolute angle readers and measured travel limits. This setup is disabled until those measurements and the servo direction are entered in `FinalTeleOp/ContinuousTurret.java`.

1. In the Driver Station, configure the Axon as **Continuous Rotation Servo** under the name `turretServo1`. This setup uses that one servo, so no `turretServo2` entry is needed. The Expansion Hub port number still follows the signal lead into the goBILDA injector. The injector's XT30 connection supplies the servo power.
2. Add two **Analog Input** entries on the hub with the readers plugged into analog 0–1. Name the blue signal on channel 0 `turretAngle0` and the white signal on channel 1 `turretAngle1`. Each reading must uniquely identify the turret angle throughout that swing without wrapping.
3. With servo motion disabled and the angle readers powered, INIT and read **Turret analog 0 (V)** and **Turret analog 1 (V)** at straight ahead and at both measured safe travel limits. Measure those angles in degrees and leave clearance for the wires, gears and coasting. Enter both sets of voltages in the CR calibration.
4. Use the MK2 programmer with the servo disengaged to verify its firmware mode and neutral, then power it and see which way the turret turns. Enter its left power sign in `ContinuousTurret.SERVO_LEFT_SIGN` before running.

The CR controller starts at the measured angle. It stops the servo and shows a fault if either input loses valid feedback, if the readings disagree, or if it commands movement without seeing the expected motion. After fixing the fault, STOP and INIT again.

### The gate

| You are | Gate |
|---|---|
| Loading (RIGHT TRIGGER) | Shut: pollen queue up against it. The index runs at `INDEX_LOAD_POWER` (0.7), not full, because once pollen are queued the belt just slips over them |
| Shooting (LEFT BUMPER) | Open for as long as it is held, through the "Feed off" pauses too. If it was shut, the belt waits 0.15 s (`GATE_SWING_SECONDS`) so the gate is out of the way before pollen are pushed at it |
| Spitting out | Open |
| Nothing | Stays as it was, and shuts 1 s after the belt stops, so it never snaps shut on a pollen halfway through |

- It does not move during INIT. In teleop it shuts at START; in an auto it moves the first time the auto loads or feeds.
- The gate code is in `Shared/IntakeAndIndex.java`, so MAIN TELEOP and the autos open it too whenever they feed the shooter. On a robot with no `gate_servo` nothing changes.
- With a gate, the first pollen of each auto volley gets 0.15 s less belt (it waits for the gate). The others don't: the gate is still open from the one before.

### Shot speed by distance

MAIN TURRET TELEOP uses one launch angle set by the hood and adjusts flywheel speed for distance. MAIN TELEOP and the autos use the set speed.

Use the same hood angle after teaching the shot table. If the hood angle changes, update `LAUNCH_DEGREES` to the measured angle, clear the table, and teach it again at the new angle.

How it works out the speed: a pollen thrown at a fixed angle needs a speed that grows like `d / sqrt(d - c)` with the distance `d` (it has to climb to the cell, and gravity takes more off a longer flight). Twice as far needs about 1.4 times the speed, not twice. What physics can't know is how wheel speed turns into pollen speed (grip, squash, wear), so that comes from real shots the drive team saves. At a saved distance it uses exactly the saved speed. Between two saved shots it goes from one speed to the other along the curve, never above or below both. If two shots go against the curve, or the curve turns between them (its low point is around 50 inches), it uses a straight line between them instead. Past the saved shots it follows the curve.

**With nothing saved it uses the set speed (FULL POWER by default), the same as before.** So it has to be taught before it calculates anything:

1. Stand where you would really shoot from, with the hive in front of the camera. The TURRET line shows the distance without "(guess)".
2. BACK, then D-PAD left once: the `>> Shot here` line.
3. Hold RIGHT BUMPER until the wheels are up to speed (the buzz), and shoot. Went long: D-PAD down. Went short: D-PAD up. The wheels change speed straight away, so shoot again to check. From full power, the first press starts one step under what the wheels really reach, not under 2800 (which is why it wants the wheels up to speed first). Up stops at what the wheels can really do.
4. When it goes in, let go of the D-PAD. That speed is saved for that distance ("shot saved: 1650 at 72 in") and kept on the Control Hub.
5. Do it again from a far spot and from one in between. **Save at least two (near and far), three is better.** With one saved shot the far end can be 10% off; with two it stays within about 3%.

- The FLYWHEELS line always says which speed it is using and why: `held at 1720 for 96 in (3 saved shots)`, or `(set speed: no shots saved yet)`, or `further than any saved shot` when you are outside what was taught.
- Saving within 8 inches of an older shot replaces it. A new shot that says a farther spot needs less speed than a nearer one (more than one D-PAD step apart) knocks out the older shot: the wheels have changed and it is out of date. If that was only an overshoot (held the D-PAD too long), save the same spot again and the knocked-out shot comes back.
- Hold X for a second on the Shot here line to forget every saved shot. It doesn't touch the other numbers. Moving to another line while holding X starts the second over.
- Up to 12 shots. Past that, a new one forgets the one furthest from it, and the screen says which.
- A shot can only be saved against a measured distance. While the distance is still a guess, the D-PAD on that line does nothing and the screen says why.
- Once shots are saved, the Speed line no longer changes this teleop's shots. It is still what MAIN TELEOP and the autos use.
- Two numbers bend the curve between and past the saved shots: `RISE_INCHES` (how much higher the cell's opening is than where the pollen leaves the shooter, now 30) and `LAUNCH_DEGREES` (the shooter's angle up from level, now 50), at the top of `Shared/ShotTable.java`. **Both are guesses. Measure them.** A few inches or degrees out hardly matters between saved shots, but it does closer in than the closest one, where the curve bends most, so save a shot from the closest spot you shoot from.
- The distance comes from the camera, and the camera reads long when it sees the hive from the side, until the robot has moved and the map has crossed views. So tune from where you really shoot (in front of the up cell's opening), and a shot from far off to the side may go a little long.
- The shots are saved in `turret_shots_v1.txt` on the Control Hub, separate from the other shooter numbers.

### Things to know

- **After an auto the Driver Station still selects MAIN TELEOP.** On the turret robot pick MAIN TURRET TELEOP by hand.
- **The autos do not move the turret yet.** Its servos get no signal in auto, so nothing holds it straight and the auto shots go wherever it points.
- With no turret servos in the config it behaves like MAIN TELEOP.
- The turret moves in small steps. The code limits how fast servo position changes to reduce large current spikes during a swing. The intake, index and gate are only sent a new power when it changes (and a few times a second anyway, in case a hub restarted), which saves hub time every loop.

## How scoring works (and why the aim does what it does)

From the competition manual (sections 9.6, 9.9, 10.5):

- Each alliance's hive is a seesaw with a CELL at each end. **Only the cell that is tilted UP can be scored in.**
- Enough pollen in the up cell TIPS the hive (20 points). The other cell is then the up one.
- The up cell's opening faces outward, toward its end of the field. So **you shoot from the end the up cell faces**, and after a tip you shoot from the other end. Our Strong auto does exactly that: shoot, cross the field, shoot again.
- At the start of a match the up cells are red 34-37 and blue 42-45 (the tag numbers under them).
- Shooting at the other alliance's hive, or at the outside of a cell on purpose, is a foul (G417).

The camera works out which cell is up by itself: when it can see both of our stickers, the higher one is the up cell. It remembers that for 30 seconds; after that a single sticker in view is simply taken as the target.

## Shooter speed and PID

In MAIN TELEOP and the autos there is one flywheel speed. The camera does not change it. What the screen shows is what the wheels are asked for. (MAIN TURRET TELEOP changes the speed with the distance: see "Shot speed by distance".)

The screen always says whether the flywheels are at FULL POWER or held at a lower speed. To change anything, press BACK on gamepad 1 to open the tuning menu (press it again to close). Open, it shows six lines, with `>>` marking the one the D-PAD changes. Closed, the D-PAD and X do nothing, so nothing can be changed by accident in a match:

| Line | Default | One press | What it does |
|---|---|---|---|
| Speed | 3000 | 25 | How fast the wheels spin. 2800 or more means FULL POWER straight to both motors, with no speed control at all |
| P | 0.70 | 0.07 | How hard it pushes back when the speed is off. Wheels hunting up and down: lower it |
| I | 1.00 | 0.05 | Slowly removes a steady error. Speed sits a little under the target: raise it |
| F | 1.00 | 0.01 | The base power for a speed. Speed sits well under the target everywhere: raise it |
| Feed on (ms) | 250 | 25 | Only used when Feed off is above 0: how long the belt runs to hand over one pollen |
| Feed off (ms) | 0 | 50 | 0 = the belt runs for as long as LEFT BUMPER is held. Above 0 = one pollen at a time: the belt stops this long between pollen so the wheels get their speed back |

- D-PAD left / right picks the line, up / down changes it. Hold it down to keep stepping.
- The numbers are saved on the Control Hub when you let go, and are still there after a restart or a new install.
- Autonomous uses the same numbers. The auto INIT screen shows them.
- Hold X for a second to go back to the defaults.
- LEFT TRIGGER runs the wheels backwards at 1600.
- Below 2800 the two wheels are held within 50 of each other. The flywheel line shows how far apart they are and names the slow wheel if they are not. At full power they are not matched: the only way to match there is to slow the faster wheel, which throws speed away. A wheel that is slow at full power has a mechanical problem (drag, a slipping hub, a tired motor).
- **Hold LEFT BUMPER and the belt runs.** That is the default. If several pollen come out weakly together (they arrive nose to tail, and the second hits wheels that have not recovered from the first), try one at a time: raise Feed off to about 400. The belt then goes on, off, on, off while the bumper is held. For a single good shot you can also just tap the bumper.
- **Where the encoders are.** The flywheel encoder cables go in the Expansion Hub's encoder ports 2 and 3, right beside the flywheel motor wires. If the flywheel line reads 0 / 0 while the wheels spin, they are not being read: check both cables are pushed in.
- With encoders working, a Speed below 2800 is held properly (P, I, F and wheel matching all work). 3000 is still plain full power with no control; for the most even volleys try about 2500.
- At full power (anything near 2800 or above) the wheels have nothing in hand, so they slow a little while pollen go through. If the first pollen flies further than the rest, lower Speed until they match (around 2300 to 2400).

## Auto aim

Hold LEFT TRIGGER on gamepad 2. The robot turns to face our hive and stays locked on, and you can keep driving with the left stick.

How it works: the camera only says *where* the hive is. The turning is done on the Pinpoint gyro, which is read every loop with no delay. That is why it is quick and why it stays locked when the tag blinks out for a moment.

The turn itself has three parts:

- **Turn and brake.** Power = `KP` x how far off - `KD` x how fast it is turning, up to full power.
- **Friction push.** A mecanum drive needs a fair bit of power before it turns at all, so plain KP/KD gets most of the way and then crawls the last few degrees. Whenever the robot is closing in slower than it should for how far off it is, extra power builds until it is not. It finds the robot's friction by pushing, so there is nothing to measure.
- **Safety net.** If the robot swings through the target and back, KP and KD are turned down a step each swing until it settles, and the AIM line says "WOBBLING".

The AIM line shows how long the last lock took ("AIMED (locked in 0.45 s)"). Use that number when you change anything.

- Red aims at tags 30-37, blue at 38-45. Wrong alliance = it never finds the hive.
- It aims at the middle of the up cell's sticker, even when only some of its four tags are in view.
- If it can only see the down cell it still points at the hive and says "only the DOWN cell in view".
- The Driver Station line "AIM" says what it sees, including which tag numbers are in view and which pipeline the camera is on.
- It uses Limelight pipeline 0 and assumes the camera looks the way the shooter shoots.

### Limelight setup (do this once, in the Limelight web page)

The tags are 3 to 4 feet up and face the floor, so the camera has to be tilted up about 25 to 35 degrees to see them.

1. Robot config: the Limelight is an "Ethernet Device" named `limelight`.
2. Pipeline 0 is a Fiducial / AprilTag pipeline, family "AprilTag Classic 36h11".
3. ID filter empty (or 30-45). Minimum area 0.
4. Exposure as low as still reads the tags while the robot spins (high exposure blurs them), gain up to compensate.
5. "Ignore NetworkTables Index" is NOT ticked (or the code cannot pick the pipeline).
6. 640x480 is fast. Go to 1280x960 only if far tags drop out.

If it is wrong on the real robot, it is one number at the top of `Shared/HiveAim.java`:

| Problem | Change |
|---|---|
| Turns AWAY from the hive | `TX_SIGN` to -1 |
| Always a bit left or right | `AIM_OFFSET_DEGREES` (+ aims further right) |
| Wobbles, or the AIM line says WOBBLING | lower `KP` and `KD` together (try 2.8 and 0.35) |
| Sails past the hive, then comes back | raise `KD` only (try 0.50) |
| Picks the lower cell | `IMAGE_Y_GROWS_DOWN` to false |
| Whole turn is slow | raise `KP` and `KD` together (try 4.5 and 0.45) |
| Fast at first, slow over the last few degrees | raise `PUSH_PER_SECOND` (try 2.5) |
| Twitches when it is nearly there | lower `PUSH_PER_SECOND` (try 1.0), or raise `REST_DEGREES` to 1.0 |
| AprilTag pipeline is not slot 0 | `PIPELINE` |

## Autos

| Auto | What it does |
|---|---|
| Red Alliance Strong | Shoots 4 preloads, intakes the garden, drives back beside the start, shoots 4 more into the same cell, parks |
| Blue Alliance Strong | Same, mirrored |
| RedAllianceWeak | Starts in the corner beside our parking zone, drives one straight line into the zone and stops. No shooting, no turning |
| BlueAllianceWeak | Same, mirrored |

- **Every shot is aimed with the camera** if it can see the hive: the robot turns to the tags before feeding. If it can't see them it shoots on the heading from the route. A camera reading that asks for more than 25 degrees is ignored as a bad read.
- Shot speed in auto: the same set speed, P, I and F as teleop (the numbers changed with the D-PAD on gamepad 1). The INIT screen shows them as "Shooter".
- The strong auto shoots both volleys from the start side, at the cell that is up when the match starts, so it scores whether or not the hive tips. To go back to shooting the second volley from across the field, set `SECOND_SHOT_FROM_START_SIDE` to false in `RedAllianceStrong.java`.
- Each volley: the wheels spin for 2.5 s, then the index feeds one pollen at a time: belt on 0.5 s, then a wait until the wheels are back at speed (0.3 to 0.8 s), eight times, so the belt runs 4 s in all.
- Garden run: both legs bow out into the field (about 15 inches from the bottom wall) for the part where the robot turns, because turning right beside the wall puts a corner into it. The garden point itself has not moved. The three bend points are next to it in `RedAllianceStrong.java`.
- Garden speed: the drive into the garden is held at `GARDEN_SPEED_INCHES_PER_SECOND` (30 in/s) by measuring the real speed and adding power when the robot is slower. Pedro on its own only sends a fixed power for a speed, which on the real robot crawled at about half of it and sometimes gave up before the garden. If the intake now pushes pollen along instead of picking them up, lower that number (24 is the lowest it goes).
- Pinpoint in auto: a missed read is bridged by carrying the position on at the speed the robot was going, so the robot no longer stops dead for every blip. Only after a quarter of a second with no reading does it brake. After a whole second it stops driving for the rest of the auto but carries on: it still shoots what it can from where it is (a volley it is already in place for, or the preloads), the park is skipped, and the screen shows "PINPOINT LOST at N s". The screen shows "Pinpoint: N reads missed, stopped M times": anything there is the same cable problem as in teleop (see "When the Pinpoint drops out").
- Park: Kim's spot, x 11.7, y 93.6, heading 0. If the park drive is stopped more than 3 inches short (a bump, another robot), it starts again from where the robot is: up to three goes, until 28.5 s.
- Every auto stops scoring at 25 s no matter what and parks, using whatever time is left up to 29 s. It selects MAIN TELEOP afterwards.
- A missing intake, flywheel or camera does not stop the auto. It still drives and parks.
- A Pinpoint that is not READY at INIT shows NOT READY and is tried again until it works; keep the robot still while it does. START without it runs the auto without driving: it still shoots the preloads. START never waits for a try in progress, so the auto's clock stays in step with the match.
- Blue is red turned half a turn. Change red and blue changes too. Blue has never been on a field.
- Flower pickup is written but switched off.

## Battery protection

The battery used to drop from 11 V to 4 V and once reset a hub mid-match. Now:

- `Shared/Battery.java` watches the voltage for the whole robot.
- Low voltage caps the drive power and slows how fast any motor may ramp up.
- Drive, intake and index all ramp up over a fraction of a second instead of jumping to full.
- The flywheels limit their own current while spinning up (about 10 A for both, not 17).
- If a hub does restart, every motor sets itself up again and carries on. The Driver Station shows "A HUB LOST POWER".

Why it happens: if the four drive motors, two flywheels, intake and index all start together they can ask for 55 to 75 A, from a battery behind a 20 A fuse. A worn battery loses several volts at that.

Code can only soften it. The rest is hardware:

- **Batteries.** A full pack rests at 13 V or more. "11 V at the start" means nearly empty. If you can get a goBILDA Battery Health Analyzer: match packs should read 130 milliohms or less, and anything over 200 should be retired.
- **XT30 plugs.** The Expansion Hub gets its power through the Control Hub and the XT30 cable between them. Loose plugs usually mean squashed pins; open the pins up a little rather than gluing.
- **The Driver Station shows each hub's voltage.** If they differ by more than about half a volt it says "HUBS DIFFER": that is the cable between them, not the battery.
- **Check the flywheel gearbox.** The code is told the flywheels are HD Hex motors with 40:1 gearboxes. A 40:1 output only turns 150 rpm, which is very slow for a shooter unless something gears it back up. REV's own launchers use the HD Hex with no gearbox. The code does not care (the encoder is on the motor either way), but the gearbox adds friction and current.

## How the code is laid out

```
teamcode/
  Shared/               used by BOTH teleop and auto, so they can never disagree
    Battery             voltage watch + power limits
    FlywheelControl     runs the shooter wheels at a speed, says when they are ready
    IntakeAndIndex      intake roller + index belt + the gate, directions and speeds in one place
    HiveAim             Limelight -> which way to face, and how far the hive is
    ShooterSettings     the set speed and P, I, F, saved on the Control Hub
    ShotTable           saved turret shots and the speed curve between them
    FeedPulser          feed timing for the shooter
    HubReset            recovering when a hub loses power
    AutoHandoff         tells teleop which way the robot faced when auto ended
    StartupSound        the metal pipe clang at power-on (the sound is res/raw/pipe_clang.wav)

  FinalTeleOp/
    MainTeleOp          the match teleop: wires gamepads to mechanisms
    MainTurretTeleOp    the match teleop for the turret robot (the turret code is in this file)
    FinalMechanisms/
      MecanumDriveFinal   field-centric drive
      Shooter             gamepad 1 shooter buttons + the D-PAD menu for speed and PID
      IndexIntake         gamepad 1 intake / index buttons

  FinalAuto/
    AutoBase            what all four autos share (park deadline, clean-up, blue mirroring)
    RedAllianceStrong, RedAllianceWeak      the routes (blue ones are one line each)
    FinalMechanismsAuto/
      MecanumDriveAuto    Pedro drive as commands that can't hang, plus camera aim
      Volley              one volley: aim, spin up, feed, stop
      FlywheelAuto, IndexIntakeAuto    the shared mechanisms as auto commands
    pedro/
      PedroTuning/      calibrated drivetrain, Pinpoint and Foresight settings
      procedures/       web tuning procedures for the team's mecanum and Pinpoint setup
```

Use `Shared/` for mechanism settings used by both match modes, `FinalTeleOp/` for gamepad controls, and `FinalAuto/` for routes. See the [Pedro setup guide](FinalAuto/pedro/PedroTuning/README.md) to recalibrate the drivetrain or Pinpoint.

## Before a comp

1. **Flywheel direction.** Wheels off the ground, hold RIGHT BUMPER. If they spin the wrong way, flip `DIRECTION` in `Shared/FlywheelControl.java` (one line, fixes teleop and auto).
2. **Flywheels smooth?** Under a second to speed, then steady. If they hunt, lower `DEFAULT_P` in `FlywheelControl.java` (try 0.6).
3. **Auto aim.** LEFT TRIGGER with the hive in view. Table above if it is wrong.
4. **Shooter numbers.** Check Speed, P, I, F on the INIT screen are what you tuned.
5. **Outtake.** LEFT TRIGGER: intake and index both run backwards at the same power. The index speed is `INDEX_OUTTAKE_POWER` in `Shared/IntakeAndIndex.java`.
6. **Auto start pose.** After INIT the Driver Station shows where the robot should be. It has to match.
   - Red Strong: x 56, y 8, heading 270
   - Blue Strong: x 88, y 136, heading 90
   - Red Weak: x 8, y 136, heading 90 (in the corner beside our parking zone, touching both walls)
   - Blue Weak: x 136, y 8, heading 270
7. **Run each auto you will use.** Watch the "Last aim" line: it says whether the camera aimed the shot.
8. **Pinpoint cable test.** Run MAIN TELEOP with the controls untouched. Gently move the Pinpoint cable at both ends and watch the Pinpoint and Drive lines for dropouts. See [When the Pinpoint drops out](#when-the-pinpoint-drops-out).
9. **After auto.** Teleop now sets "forward" by itself from where auto ended (the Drive line says "forward set by auto"). Check it once: push the left stick away from you and the robot should drive away from you. If it is wrong, tap START the old way, and fix `RED_DRIVERS_FACE_DEGREES` in `Shared/AutoHandoff.java`. This only applies when teleop is initialised within 30 seconds of the auto ending (always true in a match). Otherwise forward is whichever way the robot faces at INIT, like before.
10. **Limelight.** Do the setup list above and check the AIM line shows our tag numbers.
11. Fresh battery every match (13 V or more resting).
12. **Turret robot.** The first time: the whole "Turret setup" list. Every comp: in MANUAL the turret turns the way the stick pushes, the gate shuts on RIGHT TRIGGER and opens on LEFT BUMPER, and after one look at the hive the TURRET line still says LOCKED with the robot turned 45 degrees away from it.

## What the Driver Station is telling you

| Message | Means |
|---|---|
| A HUB LOST POWER | Battery or power cable problem. The code recovered; check battery, switch, XT30 cables |
| EXPANSION HUB NOT FOUND | The Control Hub could not find the Expansion Hub when the robot started, so the intake, index and flywheels do not exist (driving still works: those motors are on the Control Hub). The names are not the problem. Check the Expansion Hub's power and the cable between the hubs, then restart the robot |
| INTAKE OFF / FLYWHEEL OFF / AUTO AIM OFF | That device is missing from the robot config. Everything else still works |
| A flywheel encoder counts backwards (handled in code) | That motor's encoder and power wires are opposite ways round. The code flips the reading, so nothing to do before a match |
| NO FLYWHEEL ENCODERS | Neither flywheel encoder reads anything. The wheels still spin, on power alone, but the speed is not held and shots drift with the battery. Check both encoder cables |
| AIM: ... WOBBLING | The aim swung past the hive and calmed itself down. Lower `KP` and `KD` in `Shared/HiveAim.java` |
| ROBOT-CENTRIC | No Pinpoint heading. Driving works, field-centric and auto aim do not. The rest of the line says why: |
| ... Pinpoint not answering | The hub gets no reply from it: its cable or a plug, at either end |
| ... Pinpoint restarting | It lost power for a moment: its cable, or the battery dipping (then "A HUB LOST POWER" shows too) |
| ... Pinpoint sending garbled readings | A loose plug or a damaged cable |
| ... Pinpoint gyro fault | Restart the OpMode with the robot still. If it comes back, the Pinpoint itself is faulty |
| Pinpoint restarted - face forward, tap START | Pinpoint cable blipped. Point the robot away from you and tap START |
| PINPOINT LOST at N s (auto) | No Pinpoint reading for a whole second. The auto stopped driving and skips the park, but still shoots from where it is. Check the cable (see "When the Pinpoint drops out") |
| NO PINPOINT at START (auto) | START was pressed while INIT said NOT READY (or while it was still trying the Pinpoint again). No driving; the preloads still fire |
| Pinpoint: N reads missed, stopped M times (auto) | The Pinpoint missed reads during the auto. It bridges short gaps and brakes for longer ones. Same cable problem as below |
| PINPOINT DROPPED OUT N times | How often the Pinpoint stopped answering this match, even for a blip too short to feel. It should be zero. See "When the Pinpoint drops out" |
| Index is waiting: flywheels still turning backwards | Only just after an outtake, while LEFT BUMPER is held. It goes as soon as the wheels have slowed |
| A FLYWHEEL READS 0 | Flywheel encoder cable or a jam |
| Drive power limit under 100% | Battery low; power eased off so the robot doesn't brown out |
| HUBS DIFFER | The two hubs see different voltages: check the XT30 cable between them |
| only the DOWN cell in view | The camera can't see the up cell's tags. You may be at the wrong end of the field for this cell |
| AIM: only sees tags ... | The camera sees tags, but not our hive's. Wrong alliance, or facing the wrong hive |
| camera not answering | Limelight unplugged or still starting (about 20 s after power on) |
| TURRET OFF | Turret teleop: neither turret servo is in the robot config. Everything else works |
| CAMERA OFF (turret: Y for MANUAL ...) | Turret teleop with no Limelight in the config: the turret can't find the hive by itself. Aim it with the right stick in MANUAL |
| TURRET: only turretServo1 found, running on one servo | One turret servo is missing from the config or unplugged. It still aims, with half the strength |
| TURRET: the servos only reach N left / N right | A straight-ahead position is too close to the end of a servo's range for the limits. Check `TURRET_DEGREES_PER_SERVO_SWEEP` and the positions in `Turret.straight` |
| TURRET: no x/y from the Pinpoint | An odometry pod is missing. The turret follows the camera and the gyro only (see "Turret robot") |
| TURRET: AUTO, waiting for the hive | It has not seen the hive since START. Point the robot at it once |
| TURRET: HIVE OUT OF REACH: driver, turn the robot LEFT | The hive is past the turret's limit. Turn the robot that way, or hold LEFT TRIGGER on gamepad 2 |
| (guess) after the hive distance | The distance has not been measured yet. The direction is still right |

## When the Pinpoint drops out

If MAIN TELEOP goes ROBOT-CENTRIC while driving, or shows "PINPOINT DROPPED OUT", it is the hardware, not the code. Nothing in the teleop turns the Pinpoint off or resets it after INIT, and the SDK only calls a reading bad when it is nonsense (a jump of metres between two reads), which driving hard cannot do.

**Check in MAIN TELEOP.** Keep the controls untouched and watch the Pinpoint, Drive and Field heading lines.

1. Let the robot sit still for 10 seconds and see whether the field heading drifts.
2. Gently move the cable at the Pinpoint end, at the hub end and along its length.
3. Watch for `PINPOINT DROPPED OUT` and note where you were touching the cable. The message shows the count, longest dropout and last cause.

For live odometry readings while you push or turn the robot by hand, use the Pose Test in the [Pedro setup guide](FinalAuto/pedro/PedroTuning/README.md#4-check-position).

**Fixes, most likely first:**
1. Unplug and reseat the 4-pin cable at both ends; each plug should click all the way in. Then swap the cable for a new one: they break inside where they bend, and look fine.
2. Zip-tie the cable a couple of inches from each plug, so driving can't shake the plug, and keep it clear of anything that moves.
3. Give the Pinpoint an I2C port of its own, and check the robot config names that port.
4. "restarting" together with "A HUB LOST POWER" is the battery or power wiring, not the Pinpoint (see "Battery protection").
5. If it only drops out on the field while driving and never on the bench, suspect static from the tiles. Check the game manual's rules on grounding the frame (REV sells a resistive grounding strap for this).
6. A gyro fault, or drift over 1 degree twice with the robot still, after a new cable: swap the Pinpoint.

## Where to change numbers

| What | Where |
|---|---|
| Auto routes, speeds, timings | top of `RedAllianceStrong.java` / `RedAllianceWeak.java` |
| Auto flywheel speed | top of `FlywheelAuto.java` |
| Teleop backup speeds (1500 / 900) | top of `Shooter.java` |
| Flywheel direction, smoothness, "ready" tolerance | top of `Shared/FlywheelControl.java` |
| Intake / index / outtake power, gate positions | top of `Shared/IntakeAndIndex.java` |
| Turret range, limits, aim offset and maximum nudge | top of `MainTurretTeleOp.java` |
| Turret servo centres and directions | `Turret.straight` and `Turret.leftSign` in `MainTurretTeleOp.java` |
| Turret shot speed curve (rise to the cell, launch angle) | top of `Shared/ShotTable.java` |
| Auto aim | top of `Shared/HiveAim.java` |
| Battery limits | top of `Shared/Battery.java` |
| Stick feel, slow mode speed | top of `MecanumDriveFinal.java` |
| Auto volley timing (spin-up, pulse, pause, total feed) | top of `Volley.java` |
| Pedro tuning | `FinalAuto/pedro/PedroTuning/Constants.java` |
| Startup sound: the sound, or clang on every INIT | `TeamCode/src/main/res/raw/pipe_clang.wav` / top of `Shared/StartupSound.java` |

Change the number instead of reverting a whole file.

## How it was tested

No robot was available, so everything was checked on a laptop:

- desktop tests with fake motors, gamepads, Pinpoint and battery (drive, flywheels, feed timing, shot setup, hub restarts, the whole teleop with devices missing, a Pinpoint that blips, sends garbled readings, restarts or never answers)
- a motor and battery model for the flywheels
- a turn simulation for the auto aim (about 550 turns: light and heavy robots, easy and sticky turning, slow loops, wrong camera timing)
- the four real auto routines run in a field simulator through ten scenarios (blocked by a wall, dead flywheel, stuck robot, ...). All end parked with everything off.
- the turret teleop run on a fake robot that drives around a field with the hive going in and out of the camera's view, with servo delay, odometry that drifts, the hive 150 inches away, only the down cell in view, one tag in view, one servo missing and no odometry pods. With two tags in view the turret stays within about 3 degrees of the hive and usually under 1 (the cell opening is about 5 degrees either side at 8 feet), including while the robot drives and spins with the hive out of view. The intake, index and gate were stepped through every button.

That finds logic bugs. It cannot find a backwards motor, a wrong camera angle or a number that needs tuning. That is what the checklist is for.

## What changed

**Dec 14**
- The Driver Station's match lists now contain MAIN TELEOP, MAIN TURRET TELEOP, and the four alliance autos. For calibration use the Pedro web tuners. For hardware checks use **Test Hardware** in the Driver Station's Utility menu. For Pinpoint dropouts use the match teleop telemetry.
- The metal pipe clang plays once after power-up and after each **Restart Robot**. It plays on the Driver Hub about 1.5 seconds after the connection is ready. If you press INIT first, that plays the same clang. The Driver Station's Sound setting and media volume control playback.

**Dec 11**
- Startup sound: it now clangs when the robot is turned on, about a second and a half after the Driver Hub connects, instead of waiting for the first INIT. Still once per power-up (or code upload). If the Driver Hub was somehow missed, the first INIT plays it. Nothing to hear? In the Driver Station app's settings, Sound has to be on, and the Driver Hub's media volume up. And new code only reaches the robot when it is installed from Android Studio, not when it is pushed to GitHub.

**Dec 10**
- The strong autos went slow and wandered off the path. Two causes in the code. (1) The drive into the garden asked Pedro for 30 in/s, but Pedro only turns that into a fixed motor power and never checks the speed; on the robot that was about half the speed, and with a tired battery or sticky wheels it crawled and gave up before the garden. It is now held at the real 30 in/s. (2) Every time the Pinpoint missed three reads in a row the auto braked to a dead stop, so a flaky Pinpoint cable made the robot stutter along its paths. Short gaps are now bridged and it only brakes after a quarter of a second. In the simulator the garden drive takes 2.6 s instead of 3.5, Pinpoint blips cause no stops instead of 12, and every other run (walls, frozen robot, dead flywheel, weak autos) ends the same as before.
- The auto screen shows how many Pinpoint reads were missed.
- Autos: losing the Pinpoint, or not having it at INIT, no longer ends the auto: it stops driving and still shoots. A blocked park tries again.
- Bug hunt through the teleop and shared code. Fixed:
  - MAIN TURRET TELEOP: a Pinpoint blip (or the camera losing its two-tag distance) threw the flywheels to the set speed, full power, mid-volley. It now keeps the speed for the last distance and says "holding it" on screen.
  - Shot speed by distance: with saved shots either side of about 50 inches, the speed between them could drop far below both (to the minimum, at worst). It now always stays between them.
  - Full-power flywheels tell the battery guard again while they spin up, so the drive and intake go easy for those moments. That got lost when full power stopped going through the current cap.
  - READY comes up for a Speed just under 2800 that the wheels can't get half way to (2400, say): the motors are already on full power, so steady is as fast as they go.
  - The camera's distance needs two tags in view. With only one tag in view it kept an old distance from further away, and the shot speed used it.
  - MAIN TURRET TELEOP: letting go of LEFT BUMPER while still holding RIGHT TRIGGER snapped the gate shut on the pollen in it. Now the belt waits for the gate's one second, the same as letting go of everything. The autos get the same at the start of the garden intake.
  - MAIN TURRET TELEOP: a second Pinpoint restart before START is handled too (pod settings sent again, hive found again). A missing gate servo shows "GATE OFF" and RIGHT TRIGGER then only runs the roller.
  - MAIN TELEOP: "Index is waiting" only shows while the flywheels really are turning backwards, not in every Feed off pause.
  - One P press is 0.07 (changed on Dec 3); the table above said 0.05.
- Less hub traffic per loop: stopped flywheels get their 0 again once a second instead of four times (each one is three hub messages), and the drive reads one wheel's current every quarter second instead of every tenth (it only goes on the screen).
- Startup sound: the first time any OpMode is INITed after the robot is turned on or new code is uploaded, the Driver Hub plays a metal pipe clang at full volume. The Control Hub has no speaker, so it always comes out of the Driver Hub, and the Driver Hub's own volume has the last word: turn it all the way up, the robot can't do that for you. To change it, replace `TeamCode/src/main/res/raw/pipe_clang.wav` with any short .wav of the same name. The clang is the "Metal pipe clang" from myinstants.com. To turn it off, delete `Shared/StartupSound.java`.

**Dec 4**
- The Pinpoint kept dropping out in MAIN TELEOP. That is its cable, power or the Pinpoint itself (see "When the Pinpoint drops out"), so the code now helps find which: the Drive line says why it has no heading (not answering, restarting, garbled readings, gyro fault) instead of "heading unavailable", and a "PINPOINT DROPPED OUT" line counts every dropout in the match, the longest and the last cause. Both teleops. Driving behaves exactly as before.
- MAIN TURRET TELEOP sets the flywheel speed from the distance to the hive, so close shots no longer sail over at full power. It is taught with a few real shots on the BACK menu's new "Shot here" line, and uses the set speed until then. See "Shot speed by distance". MAIN TELEOP and the autos are unchanged (the autos give exactly the same result in the simulator).

**Dec 3**
- New teleop for the turret robot: MAIN TURRET TELEOP. Two Axon servos turn the shooter through gears. It aims with the Limelight when it can see the hive and with the Pinpoint's x/y when it can't. See "Turret robot".
- The intake and index run together when loading, and a new gate servo (`gate_servo`) holds the pollen in front of the flywheels until LEFT BUMPER. MAIN TELEOP and the autos open the gate when they feed. Robots without a gate are unchanged.
- The intake and index are only sent a power when it changes. The autos behave exactly as before in the simulator (same eight shots, same park).

**Nov 28**
- Weak autos (both colours) are now park only. Start the robot in the corner beside our parking zone, touching both walls. It drives one straight line (about 30 inches) into the zone and stops at the edge nearest the side wall, a couple of inches clear of it. How far from the wall is the x of `parkatSpawn` in `RedAllianceWeak.java`. The old route up the middle is in the git history.
- Strong autos no longer rub the bottom wall. Both garden legs were straight lines a couple of inches from it with the robot turning on the way, which put a corner into the wall for about 3 s a run. They now bow out into the field while the robot turns. Same garden point, same shots, about 0.2 s longer.
- Flywheels are back at FULL POWER by default (Speed 3000), in teleop and in the autos. Held at 850 and then 900 the shots landed short. Flat out, the first pollen of a volley meets wheels 11 to 20% faster than the rest and flies a little further; to even a volley out, lower Speed on the BACK menu to about 900 and the wheels are held there (the feedforward knows how much voltage this robot's wheels need just to turn, and follows the battery voltage). Speeds saved before this change are ignored.
- Strong autos: back to the earlier garden route (original end point, no stop on arrival, one turning path back), still shooting the second volley from the start side. The drive speed cap is gone again.
- Auto volleys feed one pollen at a time: belt on 0.5 s, then wait until the wheels are back at speed (0.3 to 0.8 s), eight times.

**Nov 27 (late)**
- The two gamepads no longer get in each other's way. The battery guard used to slow and limit the drive below 11 V, and on this robot the shooter alone holds the flywheel hub at 10 to 11 V, so driving went soft whenever the other driver ran the shooter. The guard now only steps in below about 9 V.
- Full-power flywheels are back to true full power after a half-second soft start. For one build they went through a voltage-based current cap, which starved them whenever the voltage sagged (strong one moment, weak the next).

**Nov 27 (night)**
- Brownout fix. The battery fell to 5.3 V in a run and both hubs restarted. Full-power flywheels were starting with no soft start (each motor pulling its full stall current at once) while the drive was moving. The spin-up current cap is back for full power too, the drive is told to go easy while the wheels spin up, the index no longer starts in one step, and the index no longer sits stalled during the garden run. In the autos the drive is capped at 75% of top speed, which also caps the power it takes off the line (Pedro otherwise starts every path at 100%).
- Auto volleys run on fixed timing: 2.5 s spin-up, then four 1 s pulses of the index with 0.5 s pauses. The autos no longer wait on a "ready" signal.
- Garden run no longer spins among the pollen. The end point was touching both walls, so the robot kept pushing and pivoting; it is now 1.5 inches further out, the robot releases its wheels on arrival, and it backs out straight before turning.

**Nov 27 (evening)**
- What "TEST: Robot check" found on the robot: each flywheel is slow even on its own and draws 5 to 6 A doing it (right 1100, left 1500; healthy is 2500+ at under 1 A), the index draws 6.4 A empty, and the hub with the flywheels gets about 0.9 V less than the other one. The wheels are not fighting each other and reversing one changes nothing. So the weak shots are friction and power wiring, not a setting.
- Autos: only the index runs while feeding (the intake ran too), to leave more for the flywheels.
- A bench check recorded flywheel speeds of 840 and 1400 at full power (healthy is 2500+) and a 2 V battery drop. The shooter still needed mechanical and electrical troubleshooting.
- READY now comes up at full power once the wheels have levelled off (it never did, because they were being compared with a target of 3000).
- The shooter tuning menu has to be opened with BACK. It used to listen to the D-PAD all the time, and shots went short without anybody meaning to lower the speed. The saved numbers from before are not read, so Speed is back to 3000 (full power).
- The screen says FULL POWER, or "held at N - NOT full power", so a low speed setting is obvious.
- The search for flywheel encoders on ports 0 and 1 is gone again: they are on ports 2 and 3, where the code always looked.
- Feeding one pollen at a time is on the D-PAD menu (Feed off above 0). It is off by default: holding LEFT BUMPER runs the belt the whole time. Autonomous feeds the same way teleop is set.

**Nov 27 (later)**
- Strong autos: the garden pollen are now shot from beside the start position, into the same cell as the preloads, instead of from across the field. The far shot only scored if the hive had tipped.
- Parking may use all the time left in autonomous (it used to give up after 4 s, and the park spot is now further away).
- Autos: the flywheels always get at least 2.5 s to spin up before the first pollen, and the index feeds for 4.5 s (was 2.5 s). The first auto shot was going nowhere because the wheels were not up and the belt stopped before the pollen reached them.
- Speed 2800 or more is now plain full power to both flywheels: no correction, no current cap, no wheel matching, nothing that depends on an encoder. If a shot is weak like that, the software is not what is holding it back.
- The index feeds at full power (was 0.95) and gets up to speed four times quicker.
- One set flywheel speed. The camera no longer changes it, and saved shots, shot setup and the Y presets are gone.
- Speed, P, I and F are changed with the D-PAD on gamepad 1 and saved by themselves. Default speed 3000.
- Autonomous uses the same speed and PID as teleop.
- The two flywheels are held within 50 of each other, and the screen shows how far apart they are.

**Nov 27**
- Shots were still weak with no tag in view. For one day, A in shot setup overwrote the HIGH preset whenever the camera had no distance, so a speed tuned for a close shot could become the speed for everything (the autos too). A now only saves against a distance; B is the button that changes a preset. The saved presets from that day are no longer read, so HIGH is back to 2300.
- The teleop INIT screen shows the HIGH and LOW speeds and the saved shots.
- Autonomous shoots at the teleop HIGH preset (was its own 2100). Change HIGH from the gamepad and the autos follow.
- Shots were far too weak with the Limelight plugged in and fine with it unplugged. It was not power: with the camera seeing the hive, the speed came from saved shots, and the saved speeds were too low. The old saved-shot file is no longer read (new file name), so the list starts empty and the preset is used until shots are saved again.
- A saved shot no longer applies to shots further away than it: past the furthest saved shot the speed climbs to the HIGH preset.
- The "Shot speed" line says "from SAVED SHOTS" when a saved shot is setting the speed.

**Nov 26**
- Auto aim is faster. The old one crawled the last few degrees on a robot that is hard to turn. In the simulation a sticky robot now locks in about 0.6 s instead of 1.1 s, and an easy-turning one in about 0.4 s (that one was already quick).
- The aim can use full power (was 70%). While the flywheels spin up or the battery is tired, its top power comes down so it cannot brown out a hub.
- The aim backs itself off if it ever swings through the target, and says WOBBLING.
- Pictures taken in the middle of a fast turn count for less, so a small error in the camera's timing no longer drags the aim past the hive.
- The AIM line shows how long the lock took.
- "EXPANSION HUB NOT FOUND" replaces the confusing "unable to find right_flywheel" when the Expansion Hub is not connected.
- Flywheels no longer run slow when an encoder is wrong. An encoder that counted backwards used to hold the wheels at about half the asked speed whatever the setting, and two dead encoders capped them at 56% power. Backwards readings are now flipped, a dead one is covered by the other wheel, and with no encoders at all the wheels run on power alone. The Driver Station says which.
- Quicker flywheel spin-up on a fresh battery (12.5 V and up).
- Shooter presets: HIGH is now 2300 (was 1500), LOW is 1500 (was 900), and backwards is 1600 (was 900). Change them at the top of `Shooter.java`.
- Outtake: the index runs backwards at the same power as the intake (0.95). At 0.25 it did not turn.
- LEFT BUMPER always runs the index at once in teleop. It no longer waits for the flywheels (that wait left the index standing still on the real robot). Wait for the buzz / READY, then press it.
- In autonomous the index is held only at the start of a volley until the wheels are ready (0.6 s at most), then runs without pausing.
- Even speed through a volley now comes from the flywheels: power kept in hand at HIGH, plus the feed boost.
- The Y presets can be set from the gamepad in shot setup and are remembered.
- The flywheels no longer slow down when the index starts: HIGH keeps a tenth of the power in hand, and the wheels get a little extra power the moment feeding begins instead of after they have already slowed.
- The flywheel line shows the power being sent, next to the two speeds.

**Nov 25 (revamp)**
- New `Shared/` folder: one copy of the battery guard, flywheel control, intake/index, camera aim and shot table, used by teleop and auto.
- Autonomous aims every shot with the Limelight and uses the saved shot speeds.
- The aim knows the hive tips: it picks the up cell, finds the middle of its sticker from whatever tags are in view, and remembers which cell is up for 30 seconds after it last saw both.
- Hive distance now comes from how far apart the tags look. No Limelight 3D setting needed.
- Auto aim is about 30% quicker to lock and no longer overshoots when there is delay in the loop.
- Teleop takes "forward" from where auto ended, so no START tap after auto.
- The battery guard reads every hub (the lowest one counts), and the drive and intake go easier while the flywheels spin up.
- Flywheel gain and wheel matching re-tuned against how the hub really measures speed (steps of 20 ticks/s, about 25 ms late).
- Auto flywheel speed 2100 (was 2300).
- The Pinpoint tuner rejects a nonsense custom pod scale.
- Consistent shots: the index only feeds when the flywheels are at speed, in teleop and auto.
- The index runs slowly when outtaking (0.25 instead of 0.45).
- One battery guard for the whole robot; intake and index now ramp up too.
- Diagonal driving no longer bends for the first tenth of a second.
- Flywheel direction is defined once. `FlywheelTunerPIDF` is now `Shooter` (it stopped being a PIDF tuner).
- Every file has comments that say why, not just what.
- This readme replaces CHANGES.md.

**Nov 25 (earlier)**
- Auto aim in MAIN TELEOP, one-button shooter speed with shot setup, slow mode, alliance picked at INIT.
- Only MAIN TELEOP left in the "TeamCode" group on the Driver Station.

**Nov 24**
- "TargetPositionNotSetException" crash fixed (a hub losing power for a moment).
- Stuttery flywheels fixed: our own flywheel control instead of the hub's.
- FTCLib removed (unused duplicate of SolversLib).
- Auto stops if the Pinpoint drops out or restarts, and recovers from a glitch during INIT.
- Teleop still drives if a mechanism or the Pinpoint is missing.

**Nov 23**
- New autos: Red / Blue, Strong / Weak, on a shared `AutoBase`.
- Smoother teleop drive, low battery limiter, field-centric with the Pinpoint.
- Battery drain and the 11 V to 4 V drop fixed (drive motors were in the wrong run mode).
- Colour sensor red / blue swap fixed. Pedro "Pinpoint not ready" fixed.
