# Trajectory Solver - CS 18000H Honors Project (Krish Sinha)

Finds the launch angle, speed and heading that hit a 3D target, with gravity, air drag and Magnus spin. Uses RK4 numerical simulation, not closed-form physics. Shooter is at (0, 0, 1) m. Distances in meters.

## Requirements

- JDK 17+ (tested on 21)
- JUnit console jar is included at `lib/junit.jar`

## Build

```
mkdir -p out
javac -d out src/*.java
```

## Core: terminal solver

```
java -cp out Main 30 0 2.5
```

Args are target x y z. With no args it prompts for them in terminal. Try:

- `30 0 2.5`: angle 24.25 deg, speed 27.80 m/s, heading 0.00, error 0.003 m
- `10 3 2.5`: angle 66.25 deg, speed 17.84 m/s, heading 12.70 (aims off-axis)
- `80 0 2.5`: "No valid shot found!" (out of range, fails cleanly)

## Core: JUnit tests (5 tests, about 40 s)

```
javac -cp out:lib/junit.jar -d out test/*.java
java -jar lib/junit.jar execute --class-path out --scan-class-path
```

- Windows: use `;` instead of `:` in `-cp`
- Or run `test/TrajectorySolverTest` in IntelliJ

What each core test proves:

- `noDragNoSpinMatchesAnalyticalProjectileMotion`: with no drag or spin, matches hand-calculated motion to 1e-9
- `reachableTargetsConverge`: reachable targets are hit within 0.20 m
- `outOfRangeTargetsFailCleanly`: unreachable targets return null

## Silver: GUI

```
java -cp out Main --gui
```

- Change Target X/Y/Z, press Solve (or Enter)
- Side view and top-down view redraw
- Try X = 80: shows "Out of range" instead of a path

## Gold: multicore

- Tests: `parallelMatchesSequentialAcrossScenarios`, `parallelIsDeterministicAcrossRepeatedRuns` (parallel result equals sequential result, run after run)
- Terminal and GUI both use the parallel solver
- GUI solves run on a background thread and are cancelled when a new one starts

## Code to read (src/)

- `ballShootingWithDrag.rk4Step`, `acceleration`: physics (gravity, drag, Magnus lift)
- `ballShootingWithDrag.simulate`: one flight, finds closest approach
- `ballShootingWithDrag.solveCell`: binary search on speed for one angle
- `ballShootingWithDrag.solveShotParallel`: one task per heading/angle cell, thread pool, results merged in fixed order
- `PhysicsParams`: all physics constants, `noDragNoSpin()` for tests
- `SimulatorFrame` (SwingWorker block): background solve and cancel
- `TrajectoryPanel.drawSideView`, `drawTopDownView`: flight path drawing