# ScreamSim

FRC robot simulator that loads a robot from an Onshape URDF export and is driven by the team's own WPILib robot code.
![The 4766 robot driving on the field](docs/app-field.png)

## Status

| Piece | State |
| --- | --- |
| Importer: parse, classify joints, reduce to bodies, reassign, estimate mass, bake meshes, audit | Built, tested on the 4766 export |
| Import form in the app: reads the CAD export and the robot code, asks only for what neither settles | Built; re-importing the 4766 robot asks one question and changes nothing |
| Models: DC motor, joint, mechanism, swerve, battery | Built, unit tested |
| NetworkTables 4 client and wire frames | Built; proven against WPILib 2026.2.1 |
| `bridge/` Java library (Phoenix 6) | Built; proven against the 4766 code |
| `app/` Godot window: field, walls, robot with collisions, HUD, gamepad forwarding | First version runs; teleop driving verified |
| Limelight emulation (pose estimates and targeting values) | Built; corrects odometry in the 4766 code |
| 2026 REBUILT field: hubs, bumps, trenches, towers, depots, outposts | Built from published dimensions |
| Fuel: staged on the field, pushed, collected, shot and scored in the hubs | Built; shooter calibrated from the 4766 shot map |
| Robot outline generated from the CAD: bumpers with their cutouts, climber, hooks, intake arms; climbing a tower rung | Built; the 4766 code's climb lifts the robot off the floor |
| Outposts and human players, hub active periods, match score and ranking | Not started |

## What you need

- .NET SDK 8 or later
- WPILib 2026 (for its JDK and to run robot code)
- Godot 4.7 .NET build

## Drive your robot code in the simulator

One-time setup, from this folder:

```
cd bridge
gradlew publishToMavenLocal
```

In the robot project:

1. Copy `bridge/ScreamSim.json` into the project's `vendordeps/` folder. The project's `build.gradle` must list `mavenLocal()` under `repositories` (the 4766 project already does).
2. In `Robot.java`, after the robot container is constructed:
   ```java
   com.teamscreamrobotics.screamsim.SimBridge.start(m_robotContainer.drivetrain::resetPose);
   ```
   Passing `resetPose` lets the simulator set odometry to the robot's real position when it connects and when you press **R**. Without it odometry boots at the field corner while the robot sits on the field, and the two disagree until an auto resets the pose. `SimBridge.start()` with no argument leaves odometry alone.
3. In `CommandSwerveDrivetrain.startSimThread()`, find the existing `updateSimState(...)` line inside the `Notifier` and wrap it in an `if`, so CTRE's built-in swerve simulation stands down while ScreamSim is connected:
   ```java
   // before
   updateSimState(deltaTime, RobotController.getBatteryVoltage());

   // after
   if (!SimBridge.isConnected()) {
     updateSimState(deltaTime, RobotController.getBatteryVoltage());
   }
   ```
   The `if` must wrap the call. Calling `SimBridge.isConnected()` on its own line does nothing, and leaves two simulations writing wheel positions and gyro yaw to the same devices: odometry then wanders while the robot sits still and jumps when it drives.

Then, each time:

1. Start the robot code with **WPILib: Simulate Robot Code**.
2. Build and start the simulator:
   ```
   dotnet build app/ScreamSimApp.csproj
   <path to Godot>\Godot_v4.7.2-stable_mono_win64.exe --path app
   ```

The simulator opens on a list of the robots in `robots/`. Pick one, pick an alliance and press **Open simulator**; **Import a new robot** opens the import form on a new folder. `--robot=FOLDER` on the command line skips the list.

**To run it on another computer**, `powershell -ExecutionPolicy Bypass -File package.ps1` builds `dist\ScreamSim` (and `dist\ScreamSim.zip`): `ScreamSim.exe` with the .NET runtime beside it, so nothing needs installing, plus `robots\` and `fields\` as ordinary files and `robot-code\` with the vendordep and the bridge library. Copy a robot's folder into `robots\` there to add it. Packaging needs Godot's export templates on this computer (`%APPDATA%\Godot\export_templates\4.7.2.stable.mono`).

**On GitHub**, every pull request runs the core tests, builds the app and builds the bridge (`.github/workflows/ci.yml`). Every merge to `main` runs them again, then packages the simulator with the 4766 robot, tags the commit and publishes a release with the zip (`.github/workflows/release.yml`). The version is `version.txt` (major.minor) plus a patch number that counts up by itself: `v0.1.0`, `v0.1.1`, and so on. Change `version.txt` in a pull request to start `0.2` or `1.0`.

On the field, panels lie over the view:

- **Top.** On the left, the robot's name and whether the robot code is connected (with what to do about it underneath when it is not). In the middle, the scoreboard: game pieces scored in each alliance's goal, and the match clock.
- **Driver station**, bottom middle: Teleop, Auto or Practice match, Blue or Red, and **Enable**. **Auto** runs for 20 seconds and disables itself. **Practice match** runs 20 seconds of autonomous, a 3 second pause, then 2:20 of teleop, and sets the score to zero as it starts. **Teleop** runs until you disable it. In Auto and Practice match the battery runs down as the robot draws current: each run starts on a fresh one, and as it empties its resting voltage falls and it sags further under load, so the end of a match feels weaker than the start. The Status panel shows the charge left. In plain Teleop the battery stays full. The robot code is told the time left in the period, as on a real field. Opened from the list, this window is the driver station. The button at the right hands that to the FRC Driver Station or the WPILib sim GUI, or takes it back.
- **Status**, on the right: where the robot is, how far the robot code's own estimate is from that, battery, game pieces, every mechanism, roller and sensor, and the tags each camera sees.
- **Bottom left:** change the view, reset the robot, reset the field, move the robot to where the code thinks it is.
- **Bottom right:** **Controls** lists every key and gamepad button. **Robot settings** edits the robot's physical numbers (below). **Update from CAD** opens the import form on this robot. **Change robot** goes back to the list.

**Hits off the bumpers.** The bumpers are for hitting things; an extended intake or a hopper wall is not. When a mechanism, or anything fixed to the frame above the bumpers, runs into the field, a line appears under the top bar: amber for a hard hit, red when it would likely have bent or broken something, with what was hit, how fast, and how that compares with what the part can take. The Status panel counts them, and a timed run or **Reset robot** starts the count again. Rubbing along a wall and leaning on it do not count, only running into it.

The numbers are estimates. On import each part is given a material without asking anyone: from its name (`polycarb`, `aluminum`, `3d_print`, a motor or a bolt), else from its density when the designer set a material in CAD (the CAD's mass over the mesh's volume), else from its colour (see-through is polycarbonate, silver and grey aluminium, strong colours printed plastic), else aluminium. A hit's energy is the robot's mass and speed at the spot that touched; what the part can take is the springy energy of the material near that spot (yield² / 2 × modulus, times its volume), of which one hit is taken to use 8 %. That share is a judgement, not a measurement, and nothing here knows about wall thickness, fasteners or where the load really goes: treat a warning as "avoid that", not as a structural analysis. `screamsim materials <export.zip> <robot.json>` lists what every part was taken to be and why; add `--write` to put the materials into a `model.json` from before this existed without importing again.

Every button has a key, and the buttons never take the keyboard, so the keys always drive the robot. **H** hides the panels and **F3** shows the detailed text readout that was the whole interface before.

**Robot settings** changes weight, resistance to spinning, start position, wheel grip, each mechanism's ratio and friction, each roller's ratio and inertia, the shooter's angle, speed and spin, the hopper, and where each camera sits. Each has a line saying what it means and what is typical. A value that cannot be used is marked and blocks saving. **Save and reload robot** writes only the changed values into the settings file, leaving the rest of the file exactly as it was, keeps a copy of the file as it was before the first save (`robot.json.bak`), and reloads the robot at its start. The robot code keeps running.

The robot code's own pose estimate is read from NetworkTables. The simulator looks for it at `/Pose/robotPose`, `/Robot/RobotState/EstimatedPose` (DogLog), `/Robot/Odometry/Pose` and `/DriveState/Pose`, as three numbers (x, y, degrees) or a `Pose2d` struct. If your code publishes it somewhere else, name the topic as `"odometryTopic"` at the top level of `robot.json`.

Use one driver station or the other, not both. The WPILib sim GUI sends driver-station data every frame, so if it is open while this window is the driver station the two fight over the enable state and the sticks. Turn the sim GUI's own driver station off (its **DS** menu), or hand the driver station back with the button at the bottom. A warning appears when this is detected. Run only one simulator window against the robot code at a time.
| Key | Action |
| --- | --- |
| G | Take or hand back the driver station |
| Enter / Space | Enable / disable (when ScreamSim has the driver station) |
| B | Switch alliance, blue or red (when ScreamSim has the driver station). Disables the robot and puts it at that alliance's start: red is `startPose` turned through the field centre. `--alliance=red` starts as red |
| 1 / 2 / 3 | Teleop / autonomous (20 seconds) / practice match |
| R | Reset the robot to its start pose |
| P | Place the robot where odometry says it is (use before an auto) |
| C | Cycle camera: chase, driver (follows the robot from your own alliance wall, blue or red as the driver station says, without turning, so field-centric stick directions match the screen), field, top-down. `--camera=4` starts in the driver view |
| V | Turn emulated Limelight pose estimates on or off |
| F2 | Open the import form for this robot |
| F | Restage the fuel, zero the score and give the robot its preload back |
| F1 | Show the controls |
| H | Hide or show the panels |
| F3 | Show or hide the detailed text readout |
| Esc | Close the settings or the controls |

The first gamepad is the driver (port 0) and a second one is the operator (port 1). With no gamepad the keyboard stands in for the driver: **J** is A, **K** is the right bumper, **L** is the right trigger and the arrow keys are the D-pad. For the 4766 code that is intake down, run intake, shoot, aim at the hub (Up) and climb (Left or Right).

The green outline on the floor is the robot code's odometry pose; the robot itself is the simulator's truth.

## Several robots on one field

Each computer runs ScreamSim with its own robot and its own robot code, exactly as above. **Shared match** (bottom right) then puts them on one field:

1. On one computer press **Host a match on this computer**. Its panel lists the addresses the others can use.
2. On each other computer press **Look for matches on this network** and pick the match, or type the host's address and press **Join**.
3. The host chooses the mode and presses Enable or Start match. Every robot is enabled, timed and stopped together, as the field does at an event. A joined computer can stop its own robot at any time (Space); it stays stopped until the host stops everyone.

What is shared, and how:

- Each computer simulates its own robot in full, so driving feels the same as on its own. It tells the others where the robot is thirty times a second.
- The other robots are drawn with their real shape when this computer has the same robot folder under `robots/`, and as a coloured block otherwise. Either way they are solid blocks the size of their bumpers and as tall as the robot.
- Contact between robots is approximate. On each computer the other robot is a block with that robot's mass, pulled toward where its own computer says it is with about the force a robot's wheels can make. So a robot that drives into yours pushes you as hard as a robot can and no harder, and a robot you drive into gives way a little and is pushed for real on its own computer a moment later. The block stops at the field's walls and structures as the robot does, so a robot pushed against a wall stays at the wall. Pushing matches work roughly; they are not exact, and the block stays flat on the floor even when the robot it stands for is tilted.
- Each robot starts at one of three places on its side: **Start at** in the panel, Blue 1 to 3 and Red 1 to 3, numbered from each alliance's drivers' left. A robot that joins takes the first free place on its alliance. The place is across the field; the distance from the wall and the heading are the start in `robot.json`. If another robot, a field structure or a bump is in the way, the robot is put down at the nearest free place instead. **Reset robot** returns to the same place.
- If two robots do end up in the same place (robot code that sets its own start pose can do this), they pass through each other until every part of both is clear, so they do not throw each other.
- Game pieces are shared: everyone sees the same pieces in the same places, and a piece one robot picks up is gone for the others. Each piece is simulated by one computer at a time: the computer of the robot nearest to it while a robot is within about a metre, and the host otherwise. So your own intake, hopper and shots act with no delay, and another robot's shot is seen leaving it and landing where its own computer says. Two robots fighting over the same piece is settled by whichever is nearer; it is approximate, like robot contact.
- The score is shared: a piece that goes into a hub is counted once, and every scoreboard shows the host's total.
- Only the host resets the field (**Reset field** or F); every computer's field goes back with it, and each robot gets its preload again. Starting or joining a match also puts the field back, and so does leaving one.
- A robot that leaves the match takes the pieces inside it along.
- If the host stops answering for a second, the joined robots are disabled until it is back.

Up to six robots. The match uses UDP port 5820 on the host; only the host has to be reachable. If 5820 is taken or blocked, change **Match port** in the panel to the same number on every computer; it is remembered. The first time a computer hosts, Windows Firewall asks whether to allow ScreamSim: say yes for private networks.

To try it on one computer, open ScreamSim twice, host in one window and join `127.0.0.1` in the other. Nothing can block that connection, so if it works there and not between two computers, the network or the firewall is the cause. The panel says which: the top bar shows *Match: no answer* when nothing has ever come back (address, network or firewall), *Match: host lost* when it worked and then stopped, and the panel reports a different ScreamSim version by name. Two copies of robot code on one computer both want NetworkTables port 5810, so the second window needs its own: set **Robot code port** in the panel (or start it with `--port=5811`) and start that robot code on the same port. Without robot code the second window still shows the link working.

Command line, after `--`: `--host[=PORT]`, `--join=ADDRESS[:PORT]`, `--name=NAME`, `--station=1..3`, and `--match-debug` to print the link's state once a second.

## Odometry against the simulator's true pose

Wheel odometry and the true pose agree to a couple of centimetres in ordinary driving. They part company when the treads really slide: snapping the stick from full forward to sideways at speed skids the robot roughly 10 to 20 cm, as it would on carpet, and wheels cannot see a sideways skid. A tread that has broken loose sideways slides on kinetic friction, 80% of static. How readily that happens is set in the `drivetrain` section of `robot.json`:

| Setting | Meaning | Default |
| --- | --- | --- |
| `wheelFriction` | Tread-on-carpet friction coefficient. Higher grips harder. | 1.6 for 4766 |
| `driveEfficiency` | Share of motor torque that reaches the tread. | 0.92 |
| `frictionCoupling` | How much driving force eats into sideways grip: 0 none, 1 a strict friction circle. | 0.5 |
| `tireSlipAngleDeg` | Slip angle at which sideways force reaches the friction limit. Smaller is a stiffer tread. | 8 |
| `kineticFraction` | Grip of a tread that is sliding or spinning, as a fraction of its grip while rolling. Nearer 1 recovers from a slide sooner. | 0.8 |

## The field

`fields/2026-rebuilt/field.json` describes the 2026 REBUILT field: both hubs, the four bumps, the four trenches, both towers, the depots and outposts, the alliance walls and guardrails, and the zone lines. It is generated by `screamsim field-2026` from Section 5 (ARENA) of the 2026 Game Manual and the official AprilTag layout, and can be edited by hand afterwards.

- **Hubs, trench supports, tower uprights and rungs, alliance walls and guardrails** are solid. The uprights' field-side face is 43.51 in from the alliance wall, with the rungs on the uprights' centre line.
- **Hub and trench shapes** follow the manual's figures: a framed hub body with a hexagonal funnel and a net behind it, and a wedge-shaped trench support with a slim arm to the guardrail. Their collision volumes are plain hidden boxes of the published footprint; sizes the manual shows only in pictures (funnel throat, net height, wedge slope) are estimates.
- **Trench openings** have their overhead structure at its real height, 22.25 in. The robot drives underneath with everything stowed, and not with its climber up.
- **Bumps** are real ramps to the robot's wheels: it climbs them, pitches and rolls over them, and its wheels leave the ground at the ridge. See the next section.

## The robot as a 3D body

The robot is a free rigid body. Gravity pulls it down and a stiff, damped contact under each wheel holds it up; the frame and bumper corners touch the floor only if it tips or lands hard. What follows from that:

- **Weight transfer.** The floor's push under each wheel sets that wheel's grip. Launching unloads the front wheels, braking unloads the rear, and a wheel in the air has no grip and spins free. A hard stop from speed leaves the rear wheels on about a seventh of the weight, so they break traction and wheel odometry comes up 10 to 15 cm short until vision corrects it.
- **Bumps.** The robot pitches to about 15 degrees each way, slows on the climb, speeds up on the descent, and hops at the ridge. Wheel odometry measures the ramp's length rather than the floor distance and counts airborne wheels, so it gains a few centimetres per crossing.
- **Gyro.** The Pigeon reports the body's real pitch, roll and rates. The HUD shows pitch, roll and lift, and the `truePose` topic carries height and tilt.
- **Tipping.** It can happen. Press **R** to stand the robot back up.

Where the mass sits matters now. It comes from the CAD mass estimate unless `robot.json` says otherwise, and the app prints what it used at startup (`Mass properties: ...`). Settings in the `chassis` section:

| Setting | Meaning | Default |
| --- | --- | --- |
| `comM` | Centre of mass: x forward, y left, z up from the floor, metres. Set it if you have measured it. | from CAD, with the mass the CAD does not show (the robot's real mass minus the CAD's estimate: bumpers, wiring, fasteners) put 10 cm up over the middle of the drivetrain. Parts with no mass in CAD are weighed as what their name or colour says they are |
| `tiltInertiaKgM2` | Moments of inertia about the centre of mass: roll, pitch. | from CAD |
| `heightM` | Tallest point of the robot, used when it tips over. | 0.5 |
| `contactSagM` | How far the robot settles into tread and carpet; sets contact stiffness. | 0.002 |

### What is solid

What the robot meets the field with is worked out from the CAD when it is imported, and saved in `model.json`:

- **Frame and bumpers.** From just off the floor up to `deckHeightM` the robot is one slab with the outline of everything in that band seen from above, filled in. Bumper cutouts come out of the CAD as they are drawn: a tower upright fits into the 4766 robot's rear gap and stops against the frame tube.
- **Everything else** is cut into slices, and in each slice the outline of the geometry is filled in and covered with boxes whose faces sit on the real surfaces. A flat part is sliced across its thickness, so a hook cut from plate keeps its throat. Parts smaller than 15 mm are ignored. The 4766 robot comes to about 370 boxes for its outline (the slab, the climber masts, the carriage, both hooks and the arms of the intake) and about 800 more for the inside of its hopper; the simulator runs at the same frame rate with them.
- **Inside the hopper** it is different: what matters there is what a game piece meets. Given `collision.pieceDiameterM`, the importer rolls a piece of that size over the whole robot from outside, and whatever the piece never covers is solid. A hopper open at the top stays open; rollers under its floor, gaps between slats and the corners behind gussets close up into plain floor and walls, on the frame and on the extension that folds. Three places where the simulator carries pieces itself are treated as full: an intake's zone (with a thin floor over it, so pieces inside do not drop back out through the opening they came in by) and the mouth of each shooter. The intake zones themselves stay empty, so a piece on the carpet can reach them.
- **By hand**, in the `colliders` list of `robot.json`, goes only what the CAD does not have. On the 4766 robot that is one box, the divider between its two shooter lanes. A collider that names a `body` moves with it.
- **Mechanisms** joined to the chassis (the intake and hopper extension on its pivot, the climber on its slide) are bodies of their own, driven toward the motor's position with limited force. They meet the field as well as fuel: a hopper extension driven into a wall stops the robot or is pushed back up, and a raised climber catches the trench.
- **Passive parts** have no motor. Each entry in `passives` names a body from `import.passiveJoints` and says which end of its range it `restsToward` when nothing is in its way, and what other passive part it `movesWith`. The importer does the rest: at every position of each mechanism it sweeps the part through its range against the CAD and takes the furthest it can get toward its resting end. On the 4766 robot the two hooks share a shaft, and the pieces on that shaft ride on the hook rest plate: the hooks stay folded for the first 4 cm of carriage travel and are fully out by 5.5 cm. An entry can give `follows` and `points` (pairs of [mechanism position, its own position]) to set the motion by hand instead.
- **Climbing** needs nothing more than that. Hooks over a rung and a climber pulling down lift the robot, the climber motor feels the share of the weight the wheels no longer carry, and a hook that is carrying the robot does not fold. `--demo=climb` (or `--demo=climb:left`) presses the D-pad once and lets the robot code's climb run: the 4766 code backs onto the upright, hooks the low rung either side of it and lifts itself 8.4 cm clear of the carpet. That is with the hopper empty (`"preload": 0`). With the eight preloaded pieces still inside, folding the intake wedges them, the lurch takes the weight off the rear wheels, the wheels slip and the robot stops short of the tower. The real robot does the same: fuel in the wrong place keeps its hopper from closing.

```json
"collision": { "pieceDiameterM": 0.150 },
"colliders": [ { "name": "shooter divider", "centerM": [0.0, 0, 0.30], "sizeM": [0.10, 0.01, 0.25] } ],
"passives":  [ { "name": "hookLeft", "restsToward": "upper", "movesWith": "hookRight" } ]
```

Other `collision` settings and their defaults: `fromCad` true, `floorM` 0.05, `keepPieceSpacesOpen` true, `sliceM` 0.02, `pieceSqueeze` 0.1 (how much of its radius a piece gives, which lets it into gaps a little narrower than itself). The `hopper` box is where the centre of a held piece can be; what holds the pieces is generated out to half a piece beyond it. To see the result, `render ... solid` draws the boxes in place of the CAD: grey, green and so on by body for those from the CAD, orange for those written by hand. After changing `collision`, the hopper box or an intake zone, `solid` redoes the boxes without re-baking the meshes.

```
dotnet run --project core/ScreamSim.Cli -- render robots/4766-2026 preview solid climber=-0.2159 hookLeft=1.5708 hookRight=1.5708
dotnet run --project core/ScreamSim.Cli -- solid "testdata/Master Assembly 2 Copy 1.zip" robots/4766-2026/robot.json
```

With `fromCad` off, or for a robot with no CAD, the frame and bumpers are the rectangle `bumperSizeM` at `bumperCenterM`. `bumperThicknessM` and `bumperCutouts` (`side`, `atM`, `widthM`) then open gaps in it by hand.

Limits of this: surfaces that are not square to the robot come out as steps a few millimetres deep; the frame outline has to be closed for the deck to fill in; pieces are rigid where real ones squash a little, so how far a mechanism folds onto a full hopper is approximate (the 4766 intake stops about 20 degrees short of stowed with eight inside, and on the real robot fuel in the wrong place does stop it closing); passive parts go where the CAD's stops put them and are not pushed aside by anything else; the picture of a mechanism follows its motor even when the solid part is being held back; and the climber's load is worked out from the wheels, not measured at the hooks.

Limits of the body: the wheel contact is a point under each module, so the belly cannot ground out on a bump's ridge; the box that collides with walls and field structures does not collide with the floor; moving mechanisms do not shift the centre of mass; and the emulated Limelights still see from a level robot.
- **Depots, outposts and lines** are markings only.

## Fuel

Every fuel on the field is a ball in the physics engine: 5.91 in across, 0.215 kg, with air drag in flight. It rolls, bounces, piles up and gets shoved by the robot. Dropped from 1 m it rebounds to about 0.4 m, and sent across the carpet at 3 m/s it rolls about 4 m. Below half a metre per second the carpet starts to hold it, so a disturbed pile comes to rest in a few seconds. `--demo=roll` measures all three without the robot code running. Staging follows the manual: 24 in each depot and 400 corralled across the centre line (the 408 that fit, less one robot's preload of 8). The 24 in each outpost chute are not placed, because there are no human players yet.

- **Inside the robot** fuel is still a ball. It rests on the hopper floor, leans on the walls, weighs on the robot and is thrown about when the robot accelerates or tips. The walls and floor are the `colliders` in `robot.json`; one that names a `body` moves with that mechanism, so a hopper extension that folds or jostles shoves the fuel in it. The HUD's hopper count is the number of balls whose centres are inside the `hopper` box.
- **Conveyors.** Floor rollers, belts and centring wheels are `conveyors`: a ball in the zone is dragged toward the surface's speed along its direction, no harder than `grip` times its weight. A dumper is a conveyor pointed at an opening; where each ball lands then comes from how the pile happens to leave.
- **Hoods.** A shooter can name a mechanism as its `hood`. The launch angle is then `launchAngleDeg` (the angle with the hood's joint at zero) plus `hoodDegPerUnit` times the joint's position, so the robot code's hood setpoints change the shot as they do on the robot. With `hoodPivotM` (x and z of the hood's axis), the point the piece leaves from swings about that axis too. A conveyor can carry pieces toward a point (`towardM`) in place of one fixed direction.
- **Turrets.** A shooter can name a mechanism as its `turret`: a joint that turns the whole shooter about an upright axis. `yawDeg` is then the direction of the shot with the turret where the CAD draws it, and the shot turns from there by `turretDegPerUnit` times the joint's position (57.2958 when the joint's axis points up, -57.2958 when it points down). The exit point swings about `turretPivotM` (x and y of the axis). A hood on the turret still works: the hood sets the angle, the turret the direction. The feeder's mouth stays where it is, on the chassis.

  ```json
  "shooters": [ { "turret": "turret", "turretDegPerUnit": 57.2958, "turretPivotM": [-0.05, 0], "yawDeg": 0, ... } ]
  ```

  A turret with stops in the CAD imports like any other mechanism. One with no stops is offered in the import form when its axis is upright and it carries at least eight parts, suggested as fixed until you pick its motors; a wheel, a roller or a swerve module's steering is not offered. Its motor reads zero where the CAD draws it, so draw it where the robot code calls zero. To use a joint the form does not offer, name it under `mechanisms` in `robot.json` by hand: any joint with no stops is accepted there.
- **Intake.** A ball on the floor whose centre is in the intake's zone, while the roller turns and the intake is deployed, is carried up into the hopper and let go at `deliverM` with `deliverVelocityM`. It is refused if another ball is in the way there, or at `capacity`.
- **Shooters.** Each entry in `shooters` is one lane with its own mouth and exit; two lanes can share a flywheel and a feeder. A ball whose centre reaches a lane's mouth (`feedCenterM`, `feedSizeM`) while the feeder turns is taken, at most `feedPerSecond`, and leaves the exit `transitSeconds` later at the flywheel's surface speed times `efficiency`, with `spreadDeg` and `speedSpread` of scatter, on top of the robot's own motion. Each shot takes energy out of the flywheel, so a burst sags and recovers. A ball that never reaches a mouth is never shot.
- **Spin.** A shot leaves with backspin: its surface moves at `spinRatio` times the speed it flies at (one wheel against a fixed hood gives about 1; 0 for none). In the air the spin lifts the ball, and when it lands the spin grabs the carpet and stops it or sends it back toward the robot. For 4766, 1.3 was chosen because the real robot's long shots roll back; at 1.0 they stop dead where they land. `--demo=roll` throws the same shot with and without spin and reports where each lands and stops. `fit-shooter` takes the spin into account.
- **Squeeze.** A ball's solid core is 6% smaller than the ball, standing in for foam that gives, and a mechanism's hopper walls push with limited torque, so fuel can jam a mechanism and squeezing it does not shove the robot.
- **Under the frame.** A ball on the floor cannot get under the frame or bumpers. The frame's solid parts stop a few centimetres short of the floor, and left to the physics engine a ball pressed hard against that lower edge was squeezed under and then held the robot up. The sides of every chassis part that reaches below a ball's height are treated as going down to the floor: a ball there is kept beside the frame and pushed along.
- **Coming to rest.** A ball on the carpet that stays within 5 mm for half a second is put to rest, and whatever touches it next wakes it. The physics engine only rests a ball when everything it touches can rest, and a robot never does, so one robot leaning on the pile used to keep the whole pile active.
- **Hubs.** The funnel and net are solid to fuel. A ball that drops to the bottom of the throat scores for that hub's alliance and rolls back out of one of the four exits. Every scored ball counts; hub active and inactive periods are not modelled.

The two trips through the intake and through the shooter are the only places a ball is carried rather than simulated. `--demo=hopper` checks the whole path without robot code: it shoots the preload, feeds loose fuel to the intake until the hopper is full, and shoots that. `--demo=plough` (with robot code) puts the intake down and drives hard through the centre pile, sideways while spinning, and back. `--fuel-debug` prints once a second how many balls are active, how many times a ball was kept from under the frame, and any ball sunk into a solid part or inside the robot's outline but not in the hopper.

Settings in `robot.json` (see `robots/4766-2026/robot.json` for the full set):

```json
"chassis":   { "deckHeightM": 0.175 },
"intakes":   [ { "centerM": [0.52, 0, 0.085], "sizeM": [0.26, 0.62, 0.17], "roller": "intakeRoller", "minRollerRps": 5,
                 "requires": { "mechanism": "intakePivot", "above": -0.2 },
                 "deliverM": [0.50, 0.30], "deliverVelocityM": [-1.5, 0, 0], "transitSeconds": 0.15 } ],
"hopper":    { "capacity": 40, "preload": 8, "centerM": [0.28, 0, 0.44], "sizeM": [0.80, 0.74, 0.56],
               "loadCenterM": [0.085, 0, 0.335], "loadSizeM": [0.26, 0.64, 0.32] },
"colliders": [ { "name": "hopper rear wall", "centerM": [-0.085, 0, 0.335], "sizeM": [0.07, 0.70, 0.32] },
               { "name": "extension floor", "body": "intakePivot", "centerM": [0.465, 0, 0.165], "sizeM": [0.33, 0.66, 0.02] } ],
"conveyors": [ { "name": "floor rollers", "centerM": [0.20, 0, 0.25], "sizeM": [0.50, 0.62, 0.12],
                 "roller": "indexer", "directionM": [-1, 0, 0], "metersPerRev": 0.02, "grip": 0.6 } ],
"shooters":  [ { "flywheel": "flywheel", "feeder": "indexer", "wheelRadiusM": 0.0508,
                 "exitM": [0.0, 0.08, 0.56], "launchAngleDeg": 68.5, "yawDeg": 0, "efficiency": 0.455, "spinRatio": 1.3,
                 "feedCenterM": [0.03, 0.08, 0.26], "feedSizeM": [0.16, 0.16, 0.14],
                 "feedPerSecond": 4, "minFeederRps": 5, "transitSeconds": 0.12 } ]
```

To try a change to the robot without touching `robot.json`, put a second settings file in the robot folder and start the app with `--config=FILE`. `robots/4766-2026/robot-no-divider.json` is the 4766 robot with the plate between its two shooter lanes removed: one open shooter two balls wide (`atOnce: 2`), where each ball leaves as far off centre as it entered (`exitWidthM`).

`deckHeightM` is the top of the solid block that stands for frame and bumpers; set it to the hopper floor. Colliders are boxes placed where the part is with every joint at zero. For 4766 the walls, floor, roller speeds and feeder mouths were read off the CAD renders and are estimates.
Positions are in the robot frame (x forward, y left, z up). The launch angle and efficiency for 4766 were fitted to the distance-to-flywheel-speed map in the robot code, so that those shots come down in the hub:

```
dotnet run --project core/ScreamSim.Cli -- fit-shooter robots/4766-2026/robot.json 1.829 1.139:38 2.066:45 3.021:52.8 3.825:60
```

The arguments are the target height in metres, then `distance:rps` pairs measured on the real robot.

## Limelight emulation

Each camera listed under `cameras` in `robot.json` publishes what a Limelight would, under its own NetworkTables name: `botpose_wpiblue`, `botpose_orb_wpiblue`, `tv`, `tx`, `ty`, `ta` and `tid`. Robot code using `LimelightHelpers` needs no changes. Tags come from `fields/2026-rebuilt/apriltags.json` and are drawn on the field as white plates.

A camera sees a tag when it is in the field of view (82 by 56 degrees, a Limelight 3G), within 6.5 m, and not too edge-on. Pose estimates carry noise that grows with distance and shrinks with the number of tags, and describe the robot 30 ms in the past, as a real pipeline does.

```json
"vision":  { "poseEstimate": true, "targeting": true },
"cameras": [
  { "type": "limelight", "name": "limelight-shooter", "poseM": [0.091, 0.002, 0.500], "rpyDeg": [0, 28, 0] }
]
```

`poseM` is the lens position in the robot frame (x forward, y left, z up). `rpyDeg` is roll, upward pitch, and yaw counter-clockwise from robot-forward. `poseEstimate` and `targeting` can also be set per camera.

A Limelight on a turret or an arm names that mechanism as its `mount`. `poseM` and `rpyDeg` are then where the camera is with the mechanism as the CAD draws it, and it is carried from there as the mechanism moves, so which tags it sees and its `tx` and `ty` follow the turret. The pose estimates stay the robot's pose, as they do on a real Limelight whose camera pose the robot code keeps up to date. A PhotonVision camera is simulated in the robot program, which moves it itself; `mount` does nothing for one.

```json
{ "type": "limelight", "name": "limelight-turret", "mount": "turret", "poseM": [0.10, 0, 0.55], "rpyDeg": [0, 25, 0] }
```

## Other hardware

All of this is set by hand in `robot.json`; the import screen does not offer it yet. The robot project needs the current bridge (`gradlew publishToMavenLocal` in `bridge/`, then rebuild the robot code). The bridge loads each vendor's code only when the simulator asks for one of its devices, so a robot project needs only the vendor libraries it already uses.

**PhotonVision cameras.** Give a camera `"type": "photon"` and the name the robot code passes to `PhotonCamera`. The bridge runs PhotonVision's own camera simulation on the simulator's true pose, so robot code reads its cameras unchanged. If the robot code has its own `VisionSystemSim`, leave that one off while the simulator is connected.

```json
"cameras": [
  { "type": "photon", "name": "front", "poseM": [0.30, 0, 0.25], "rpyDeg": [0, 20, 0],
    "resolutionPx": [1280, 800], "diagonalFovDeg": 80, "fps": 30, "latencyMs": 30 }
]
```

**REV SPARK MAX and SPARK Flex.** List their CAN IDs under `controllers`; every motor not listed is a Talon FX. REVLib allows one object per CAN ID, so robot code hands its SPARKs to the bridge once: `SimBridge.register(leftLeader, leftFollower, roller);` before or after `SimBridge.start()`. Closed loops, followers and inverts run inside REVLib's simulated controller. Motor names for REV robots are `neo`, `neoVortex` and `neo550`.

```json
"controllers": { "sparkmax": [1, 2, 3, 4], "sparkflex": [6] }
```

**Tank drive.** Each side's motors turn all of that side's wheels. `wheelXM` is where one side's wheels sit front to back; `omniWheels` says which of them are omni wheels, counting from 0 at the front. Set a side's `invert` only when the robot code negates the output itself instead of setting the controller's invert.

```json
"drivetrain": {
  "type": "tank", "wheelRadiusM": 0.0762, "driveRatio": 8.45, "driveMotor": "neo",
  "trackWidthM": 0.56, "wheelXM": [0.25, 0, -0.25], "omniWheels": [0, 2],
  "gyro": { "type": "navx", "can": 0 },
  "left": { "motors": [1, 2] }, "right": { "motors": [3, 4] }
}
```

`--demo=tank` drives a tank robot straight, on the spot and round an arc without any robot code.

**Gyros.** `"type"` is `pigeon2` (with its CAN ID), `navx`, or `adxrs450` (with the SPI port number in `can`).

**Beam breaks and CANranges.** A sensor is blocked while any game piece overlaps the box it looks at, given in the robot frame. A `dio` sensor reads true until blocked unless `clearReads` is false; a `canrange` reports `blockedDistanceM` or `clearDistanceM` and works out "detected" from the threshold the robot code configured. The HUD shows each sensor's state.

```json
"sensors": [
  { "name": "feederBeam", "type": "dio",      "id": 0, "centerM": [0.0, 0, 0.22], "sizeM": [0.05, 0.4, 0.05] },
  { "name": "hopperBeam", "type": "canrange", "id": 1, "centerM": [0.2, 0, 0.26], "sizeM": [0.10, 0.4, 0.05] }
]
```

## Import a robot from CAD

Press **F2** in the simulator, or start it with `--import` (it also opens by itself when the robot folder has no `robot.json`). Give it three things:

- **Robot folder**: where `robot.json`, `model.json` and `meshes/` go. If a `robot.json` is already there, its answers are kept.
- **CAD export**: the zip Onshape's URDF exporter writes.
- **Robot code**: the WPILib Java project's folder, or a zip of it. Optional, but without it every CAN ID and ratio has to be typed in.

**Read CAD and code** fills the form. Each value says where it came from, and has one of three marks:

| Mark | Meaning |
| --- | --- |
| Green | Read from the CAD, the code or the earlier `robot.json`, or entered by you. |
| Amber | A suggestion, with its reason. It does not count until you press **Confirm** or change it. |
| Red | Nothing to go on. You have to say. |

**Import** stays off while anything is amber or red. Sections with nothing left to answer fold away; **Go to next** jumps to the next open question. The preview on the right shows the CAD with its axes; each joint's section can run that joint through its range, so you can see which one `revolute_1_7` is.

What it reads, and from where:

| From | What |
| --- | --- |
| Tuner X swerve constants (`SwerveModuleConstantsFactory`) | CAN bus, Pigeon ID, drive, steer and coupling ratios, wheel radius, each module's three CAN IDs, and wheelbase and track width. Modules are read from the `createModuleConstants(...)` calls, with IDs as names or numbers, and positions followed through `withLocationX/Y`, `Translation2d` and named lengths |
| Every `new TalonFX(...)`, and every SCREAMLib `TalonFXSubsystemConfiguration` | CAN ID, which motors follow which and whether opposed, the sensor-to-mechanism ratio, stator limit, soft limits. IDs are followed through named constants. One it cannot follow is listed, not guessed |
| `pathplanner/settings.json` | Robot mass and moment of inertia, tread grip, drive motor type |
| Limelight names in string literals | Which cameras there are |
| The CAD | Joints that could be mechanisms and their ranges, halves of a mechanism the export left on the chassis, stray parts, what is solid. As suggestions when nothing better has them: the deck height (top of the parts named for the bumpers), wheelbase and track width (four wheels standing on the floor, good to about a centimetre), and the steer motor (the second motor on each module) |

The drivetrain's layout is asked for as wheelbase (front to back) and track width (left to right), as the swerve generator and PathPlanner do; only a layout that is not a rectangle about the centre gets a position for each module.

What it always asks on a first import, because nothing says: the robot's name, which CAD axis is the front (when the code's wheelbase and track differ, it says which of the two CAD axes they fit), what drives each joint (a motor group from the code, nothing, or no motor at all), each mechanism's motor model, where it sits when the motor reads zero and which way positive turns it, a gear ratio when the code sets no `SensorToMechanismRatio`, each roller's motor and ratio, and where each Limelight is and points. Where the code hints at an answer (a pulley diameter multiplied by pi in the climber's class) that becomes a suggestion to confirm.

A joint with no motor gets two questions, both usually answered by a suggestion: which end it rests toward (the side the CAD's stops are on, since a stop does nothing to a part that is not pushed against it) and whether it is tied to another such part (two that turn on the same line through the same range). Its motion then comes from the CAD.

**Game pieces.** The piece's size comes from the field package. Answer that the robot carries pieces and the form studies the CAD for about ten seconds, then fills in:

| What | From |
| --- | --- |
| The hopper's box | Where a piece's centre can be and not roll off sideways. Known, not a suggestion |
| Its capacity | Estimated from the size of that space. A suggestion; on the 4766 robot it says 42 where the team counts 40 |
| The intake's zone, the mechanism it needs deployed and at which end | The part of a mechanism that comes down to piece height outside the frame. Suggestions |
| The feeder's mouth | The place in the hopper nearest the shooter's exit. A suggestion |
| Launch angle and efficiency | Fitted to a shot map in the code (a table filled with `put(distance, speed)`) and the field's target height. Suggestions that say what they assumed; on the 4766 robot 67.5 degrees and 0.45, against 68.5 and 0.455 tuned by hand |

It asks for the rest: how many pieces the robot starts with, which motors are the intake, the flywheel and the feeder, which way the intake runs, the flywheel's radius, where a piece leaves the shooter, whether it is thrown by one wheel against a hood or by wheels on both sides, and how far the feeder carries a piece per turn. The preview draws the hopper, the intake zone, the feeder's mouth and the exit as you go. From these it writes one intake, one shooter lane and one conveyor that carries pieces along the hopper floor toward the feeder (`towardM`).

A shooter also gets: which way it throws; the width of its opening (wider than one piece, and the feeder's mouth and the exit span it, several pieces at a time); and optionally a hood, a driven joint that changes the launch angle. For a hood the form takes the axis and the sense of the change from the CAD, and suggests the launch angle from the exit point: a piece carried round the hood's axis leaves square to the line from the axis to the exit. The shot map is not fitted then, since it was made with the hood moving.

**One thing the form refuses.** If the code uses one TalonFX CAN ID for two motors on different buses, it says so and will not import. Phoenix's simulation does not tell buses apart (measured: handles for one ID on `canivore`, on `rio` and on the default bus all read and write the same simulated motor), so such a robot cannot be simulated as written, here or in WPILib's own simulation. The code has to give each motor its own ID when it runs in simulation.

Not covered by the form: a second intake, shooter lane or conveyor, and `colliders` for parts the CAD does not have. Those are written in `robot.json` by hand. When `robot.json` already describes piece handling, the form leaves all of it alone. A re-import that changes no setting does not rewrite `robot.json`; one that does keeps the old file as `robot.json.bak`.

The same steps from the command line, for a robot that already has a `robot.json`:

```
dotnet run --project core/ScreamSim.Cli -- scan testdata/4766_2026Competition-main.zip
dotnet run --project core/ScreamSim.Cli -- candidates "testdata/Master Assembly 2 Copy 1.zip"
dotnet run --project core/ScreamSim.Cli -- import "testdata/Master Assembly 2 Copy 1.zip" robots/4766-2026/robot.json
dotnet run --project core/ScreamSim.Cli -- render robots/4766-2026 preview
```

`scan` prints what the code scan finds. `candidates` lists the joints that could be mechanisms. `import` prints the audit, works out what is solid, writes `model.json` beside `robot.json`, and bakes one `.glb` per body into `meshes/`. It takes about a minute. `render` writes PNG views of the result; add `solid` to see the collision boxes.

## Test

```
dotnet test
```

For an end-to-end check with no window, start the robot simulation and run the scripted drive, which reports how closely odometry tracks the simulator's true pose:

```
dotnet run --project core/ScreamSim.Cli -- run robots/4766-2026 --script drive
```

## Layout

```
core/ScreamSim.Core/         simulator logic, no Godot dependency
core/ScreamSim.Core.Tests/   xUnit tests
core/ScreamSim.Cli/          command-line importer, renderer and headless simulator
app/                         Godot project
bridge/                      Java library and vendordep for the robot project
robots/4766-2026/            robot.json (edited), model.json and meshes (generated)
testdata/                    Onshape export and robot code used as fixtures
```
