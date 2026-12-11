# Auto editor

A website the robot serves for building and tuning autos, no redeploy needed.

## Using it

- **On the robot:** join the robot's wifi and open <http://192.168.43.1:8123>.
- **In the sim:** `.\gradlew -p sim run`, then open <http://localhost:8123>.

Changes save as you make them (turn off **Live** to save by hand), and the next
INIT uses them. While an OpMode runs, the green box on the field is where the
robot thinks it is, and the step it's on lights up. The **Robot** button next to
a point moves that point to the robot.

| Thing | What it is |
|---|---|
| Routine | The steps the robot runs, top to bottom. Steps can be grouped to run together. |
| On the way | Something to do partway along a path, like dropping the flower arm 8 inches in. |
| Shared point | A spot used by several paths or autos. Move it once. |
| Shot presets | Turret, flywheel and hood numbers, picked by name. |

Autos are drawn for red. Blue is mirrored for you.

Each step that isn't driving (shoot, intake, waits, path events) is a label on
the field where it happens. Click one to open its settings in the Routine tab,
or click a row to open it there.

## Anything the robot can do

**Add step** lists the registered actions, and *Call a subsystem or run a
command…* lists everything else, found by the robot code on its own with
nothing to register:

- **Subsystem calls:** every public method of the robot's subsystems that takes
  numbers, on/off, text or an enum (`intake.setIntaking(true)`,
  `hood.setPositions(0.6, 0.3)`). It happens at once, so it also works on a
  path event.
- **Command classes:** every public `Command` in the robot code that can be
  built from the robot's subsystems plus numbers, on/off, text or an enum. The
  subsystems are filled in for you, the rest you type. "Give up after" stops it
  if it takes too long. It works in groups like any step.

The robot's Android doesn't keep parameter names, so values are labeled "Number
1", "Number 2" in the order the method takes them. A call or command that has
gone missing from the code is shown in red and the auto won't run until it's
removed. Only parameters that can be typed are offered, so methods taking a
`Pose` or `Path` don't show up.

A **new** auto shows up on the Driver Station after *Restart Robot*. Edits to an
existing one don't need that.

## Keeping your edits

Edits made on the robot are saved on the robot, and win over what's in the code.
To get them into git, on the robot's wifi:

```powershell
python tools/pull_autos.py
```

In the sim there's only one copy: saving writes straight into
`TeamCode/src/main/assets/auto`.

## Next season

Nothing here knows about this year's game. Keep `autoeditor/` and
`teamcode/autokit/`, and change:

1. `teamcode/auto/RobotCommands.java`: what the new robot can do. Each command
   you register there appears in the editor with its settings.
2. `assets/auto/shared.json`: how the field mirrors (`rotate`, `mirrorX`,
   `mirrorY` or `none`). Clear out the old points and presets.
3. `assets/auto/autos/`: delete last year's.

Adding a command looks like this:

```java
c.command("claw", "Claw")
        .bool("open", "Open", true)
        .instant((s, args) -> s.robot.claw.setOpen(args.bool("open")));
```

## Changing the website

Only needed to change the editor itself. Needs Node.

```powershell
cd autoeditor
npx pnpm@12.15.0 install
npx pnpm@12.15.0 dev      # with the sim running
npx pnpm@12.15.0 build    # writes TeamCode/src/main/assets/autoeditor; commit that
```

## Credit

This is the [Pedro Pathing Visualizer](https://github.com/Pedro-Pathing/Visualizer)
(commit `4115cae`), Apache-2.0, see `LICENSE` and `NOTICE`. Changed here: added
`src/robot/`; swapped browser file storage for saving to the robot; added
routines, path events, drive speed, shared points and the live robot position;
removed the offline service worker, tests and deploy config.
