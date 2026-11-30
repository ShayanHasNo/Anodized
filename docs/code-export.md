# Code export

Anodized turns a design into Java robot code. This page explains how the
exporter is organised and what the generated project looks like. The exported
zip carries its own `README.md` and `STRUCTURE.md` for the people who receive
the code; this page is for people working on Anodized.

## Two targets

The Export code menu offers two targets. They are separate generators because
the two frameworks disagree about what a mechanism is.

| Target | File | Emits |
| --- | --- | --- |
| Classic (2026) | `src/export/java.ts` | `SubsystemBase` classes with a goal enum and a `periodic()` switch, to drop into an existing project |
| 2027 · commands v3 | `src/export/java2027.ts` | a whole robot source tree for WPILib 2027 on Systemcore |

The rest of this page is about the 2027 target. It follows the conventions of
the reference project, [ShayanHasNo/2027-wpilib](https://github.com/ShayanHasNo/2027-wpilib):
same packages, same IO contract, same command style.

## Pipeline

```
canvas graph ──compile()──▶ System ──plan──▶ plans ──templates──▶ ZipEntry[] ──makeZip()──▶ .zip
                 sim/compile.ts          java2027.ts                         export/zip.ts
```

1. **Compile.** `onExportCode` in `src/App.tsx` compiles the canvas fresh, so
   the export always matches what is on screen. A design that does not compile
   cannot be exported.
2. **Plan.** Templates never read the graph. They read plans, which resolve
   every name and number once:
   - `planSubsystems` (shared with Classic) gives one plan per powered
     mechanism: class name from its mechanism box, control mode, units, goals.
   - `plan27` adds what the 2027 target needs: motor controller vendor, CAN id
     constants, limit switches, unit conversions, and gains.
   - `planGroups` gives one plan per state block: class name, member
     mechanisms, a method name per state, and its transition rules.
   - `planAutos` names a method per program and per action.
3. **Render.** One function per output file returns its text.
4. **Zip.** `generateCmd3` collects the entries and any warnings.
   `src/export/zip.ts` writes a store-only zip.

`src/export/conditions.ts` holds helpers shared by both targets for walking a
condition tree and naming its nodes.

## What a design becomes

| In Anodized | In the exported project |
| --- | --- |
| a mechanism box with a motor chain | a package under `mechanisms/` with five files |
| a state on a state block | a `Goal` enum value on each member mechanism |
| a state block | a composite `Mechanism` class with one command per state |
| a condition wired to a state | `new Trigger(...).onTrue(state())` in that class |
| a While block | `.whileTrue(state())` |
| an encoder condition | a comparison on a mechanism getter |
| a limit switch | a `DigitalInput` in the hardware IO, a threshold in the sim IO |
| a Wait until block | a latching boolean updated each loop |
| a manual trigger | a `BooleanSupplier`, bound to a button in `DefaultTeleop` |
| an action | a private helper in `Autos` |
| a program | a public command in `Autos`, registered as an autonomous opmode |

## Generated layout

```
<DesignName>/
  README.md                         what to fix before it runs
  STRUCTURE.md                      how the files fit together
  src/main/java/first/
    Main.java
    robot/
      Robot.java                    builds mechanisms, runs the loop
      Constants.java                REAL / SIM / REPLAY
      Schematic.java                CAN ids and DIO channels
      mechanisms/<name>/
        <Name>.java                 goals, commands, control loop
        <Name>Constants.java        gains, conversions, goals, sim plant
        <Name>IO.java               inputs and outputs
        <Name>IOTalonFX.java        or IOSparkMax / IOSparkFlex
        <Name>IOSim.java            physics model
      mechanisms/<group>/<Group>.java
      commands/auto/Autos.java      only when the design has programs
      opmodes/auto/CommandOpMode.java, DoNothingAuto.java
      opmodes/teleop/DefaultTeleop.java
```

Build files and vendor libraries are not exported. The source tree is copied
into a 2027 project that already builds.

## Design decisions

**Commands write outputs; the IO layer applies them.** Every mechanism has an
outputs object (`mode` and `targetVolts`). Commands only change it, and
`Robot.robotPeriodic` calls `applyOutputs()` once per loop after the scheduler
runs. This is the reference project's contract and it is what makes log replay
work.

**The control loop runs in the mechanism, in volts.** `applyOutputs()` runs a
`PIDController` plus feedforward and sends a voltage. The hardware and sim
layers contain no control code, so the loop tuned in sim is the loop on the
robot. Closing the loop on the motor controller would be faster but would need
per-vendor gain conversions the simulator cannot verify.

**Feedforward comes from the plant, not from the tuned `kF`.** The compiler
already knows the gravity torque, friction and motor constants, so `gains27`
computes `KG`, `KS` and `KV` directly. `KG` includes the weight of anything
jointed onto the mechanism. `KP`, `KI` and `KD` are the simulated gains scaled
from duty to volts.

**The sim is Anodized's own model.** `<Name>IOSim` integrates the same
equations as `src/sim/solver.ts` (motor current with a stator limit, gearbox
efficiency, gravity, Coulomb friction with a stiction band) from constants the
compiler resolved. It does not model the shared battery, so traces match the
app closely for one mechanism and diverge slightly when several load the bus.

**Commands park.** `goTo` never finishes, so a mechanism holds position until
something else takes it. Sequences fork a command and wait on `atGoal`.

**State groups are composite mechanisms.** Each state command requires the
group, so starting one state cancels the previous one and the commands it
forked. A `whileTrue` rule falls back to `idle()`, which is the first state,
matching how a While block releases in the simulator.

**Programs keep the simulator's timing.** A state step starts a move and
continues at once; only a wait step lets time pass. This mirrors
`compileProgram` in `src/ActionsView.tsx`.

**Unknowns are marked, not guessed.** CAN ids and DIO channels are numbered in
export order so nothing collides, and every value the simulator cannot know
carries a `TODO: replace this` comment.

## Known limits

- A mechanism jointed to a rotating parent uses its own angle for gravity
  feedforward, not its angle in the world. The export warns when this applies.
- A mechanism that carries others exports the load of the whole chain level
  and extended. The app recomputes that load from the live pose; the exported
  feedforward and sim do not.
- A multi-stage elevator exports as one mechanism whose position is the
  carriage height. Continuous rigging exports the load at the bottom of
  travel, and the export warns.
- Hard stops export as soft limits when both sides are set.
- Bang-bang controllers export as a proportional loop that saturates at the
  same error.
- Brushed motors have no hardware template. `Robot.java` leaves their real IO
  empty and the export warns.
- The generated Java has been checked for syntax and its sim checked against
  the solver, but it has not been compiled against the WPILib 2027 libraries
  from inside Anodized.

## Changing the exporter

- To change a generated file, edit its render function in `java2027.ts`.
- To add something every template needs, add it to `Plan27` or `GroupPlan` and
  fill it in the planner, so templates stay free of graph lookups.
- Keep the `STRUCTURE.md` template (`structureFile`) and this page in step with
  the templates.
