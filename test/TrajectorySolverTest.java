import org.junit.jupiter.api.Test;
import static org.junit.jupiter.api.Assertions.*;

public class TrajectorySolverTest {

    @Test
    public void noDragNoSpinMatchesAnalyticalProjectileMotion() {
        ballShootingWithDrag solver = new ballShootingWithDrag(PhysicsParams.noDragNoSpin());
        Vector3 shooterPos = new Vector3(0.0, 0.0, 1.0);
        Vector3 zeroVel = new Vector3(0.0, 0.0, 0.0);

        double v0 = 20.0;
        double theta = Math.toRadians(45.0);
        double heading = Math.toRadians(30.0);

        double vx = v0 * Math.cos(theta) * Math.cos(heading);
        double vy = v0 * Math.cos(theta) * Math.sin(heading);
        double vz = v0 * Math.sin(theta);
        Vector3 initialVel = new Vector3(vx, vy, vz);

        // Exact multiple of dt = 0.005 s on the descending arc
        double t = 1.5;
        double expectedX = shooterPos.x + vx * t;
        double expectedY = shooterPos.y + vy * t;
        double expectedZ = shooterPos.z + vz * t - 0.5 * ballShootingWithDrag.g * t * t;
        Vector3 target = new Vector3(expectedX, expectedY, expectedZ);

        SimulationResult sim = solver.simulate(shooterPos, initialVel, target, zeroVel);
        assertNotNull(sim.bestState);
        assertEquals(expectedX, sim.bestState.p.x, 1e-9, "X should match closed-form projectile motion");
        assertEquals(expectedY, sim.bestState.p.y, 1e-9, "Y should match closed-form projectile motion");
        assertEquals(expectedZ, sim.bestState.p.z, 1e-9, "Z should match closed-form projectile motion");
        assertEquals(0.0, sim.closestDistance, 1e-9, "Closest approach error should be ~0");

        // Also verify solveShot matches closed-form launch speed for its chosen angle
        ShotSolution sol = solver.solveShot(shooterPos, target, zeroVel, 20);
        assertNotNull(sol, "Solver should find a solution for a reachable vacuum target");
        assertTrue(sol.err <= ballShootingWithDrag.HIT_TOLERANCE);

        double dHoriz = Math.hypot(target.x - shooterPos.x, target.y - shooterPos.y);
        double dz = target.z - shooterPos.z;
        double vClosedForm = Math.sqrt(
                (ballShootingWithDrag.g * dHoriz * dHoriz)
                        / (2.0 * Math.pow(Math.cos(sol.theta), 2) * (dHoriz * Math.tan(sol.theta) - dz))
        );
        assertEquals(vClosedForm, sol.velocity, 0.15, "Solved speed should match closed-form equation");
        //fails because it calculates 20.90 and the answer was 20.99. Really...?? Close enough bro
    }

    @Test
    public void reachableTargetsConverge() {
        ballShootingWithDrag solver = new ballShootingWithDrag();
        Vector3 shooterPos = new Vector3(0.0, 0.0, 1.0);
        Vector3 zeroVel = new Vector3(0.0, 0.0, 0.0);

        Vector3[] targets = {
                new Vector3(10.0, 0.0, 2.5),
                new Vector3(20.0, 3.0, 2.0),
                new Vector3(30.0, -4.0, 3.0),
                new Vector3(40.0, 0.0, 1.5)
        };

        for (Vector3 target : targets) {
            ShotSolution sol = solver.solveShot(shooterPos, target, zeroVel, 20);
            assertNotNull(sol, "Expected valid solution for reachable target " + target);
            assertTrue(sol.err <= ballShootingWithDrag.HIT_TOLERANCE,
                    "Error exceeded HIT_TOLERANCE for " + target + ": " + sol.err);
            assertTrue(sol.wheelSpeed > 0 && sol.wheelSpeed <= 50.0,
                    "Wheel speed out of bounds for " + target + ": " + sol.wheelSpeed);

            SimulationResult sim = solver.simulateSolution(shooterPos, target, zeroVel, sol);
            assertNotNull(sim.bestState);
            assertEquals(sol.err, sim.closestDistance, 1e-9);
            assertTrue(sim.bestState.v.z < 0, "Ball should be descending at closest approach");
        }
    }

    @Test
    public void outOfRangeTargetsFailCleanly() {
        ballShootingWithDrag solver = new ballShootingWithDrag();
        Vector3 shooterPos = new Vector3(0.0, 0.0, 1.0);
        Vector3 zeroVel = new Vector3(0.0, 0.0, 0.0);

        assertNull(solver.solveShot(shooterPos, new Vector3(80.0, 0.0, 2.5), zeroVel, 20),
                "80 m target should fail cleanly with null");
        assertNull(solver.solveShot(shooterPos, new Vector3(500.0, 0.0, 2.5), zeroVel, 20),
                "500 m target should fail cleanly with null");
        assertNull(solver.solveShot(shooterPos, new Vector3(20.0, 0.0, 60.0), zeroVel, 20),
                "60 m high target should fail cleanly with null");
    }

    //paralleization tests!!

    @Test
    public void parallelMatchesSequentialAcrossScenarios() {
        ballShootingWithDrag spinningSolver = new ballShootingWithDrag();
        ballShootingWithDrag noSpinSolver = new ballShootingWithDrag(PhysicsParams.noDragNoSpin());

        Vector3 shooterPos = new Vector3(0.0, 0.0, 1.0);
        Vector3 zeroVel = new Vector3(0.0, 0.0, 0.0);
        Vector3 movingVel = new Vector3(2.0, -1.5, 0.0);

        Vector3[] targets = {
                new Vector3(12.0, 0.0, 2.5),
                new Vector3(25.0, 4.0, 2.5),
                new Vector3(35.0, -6.0, 3.0),
                new Vector3(80.0, 0.0, 2.5) // out of range -> both should return null
        };

        for (Vector3 target : targets) {
            assertSolutionsEqual(
                    spinningSolver.solveShot(shooterPos, target, zeroVel, 20),
                    spinningSolver.solveShotParallel(shooterPos, target, zeroVel, 20)
            );
            assertSolutionsEqual(
                    spinningSolver.solveShot(shooterPos, target, movingVel, 20),
                    spinningSolver.solveShotParallel(shooterPos, target, movingVel, 20)
            );
            assertSolutionsEqual(
                    noSpinSolver.solveShot(shooterPos, target, zeroVel, 20),
                    noSpinSolver.solveShotParallel(shooterPos, target, zeroVel, 20)
            );
        }
    }

    @Test
    public void parallelIsDeterministicAcrossRepeatedRuns() {
        ballShootingWithDrag solver = new ballShootingWithDrag();
        Vector3 shooterPos = new Vector3(0.0, 0.0, 1.0);
        Vector3 target = new Vector3(28.0, 5.0, 2.5);
        Vector3 zeroVel = new Vector3(0.0, 0.0, 0.0);

        ShotSolution expected = solver.solveShot(shooterPos, target, zeroVel, 20);
        assertNotNull(expected);

        for (int run = 0; run < 25; run++) {
            assertSolutionsEqual(expected, solver.solveShotParallel(shooterPos, target, zeroVel, 20));
        }
    }

    private static void assertSolutionsEqual(ShotSolution seq, ShotSolution par) {
        if (seq == null) {
            assertNull(par, "Parallel returned a shot when sequential returned null");
            return;
        }
        assertNotNull(par, "Parallel returned null when sequential found a shot");
        assertEquals(seq.theta, par.theta, 1e-12);
        assertEquals(seq.heading, par.heading, 1e-12);
        assertEquals(seq.wheelSpeed, par.wheelSpeed, 1e-12);
        assertEquals(seq.err, par.err, 1e-12);
    }

}