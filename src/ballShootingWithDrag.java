import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.Callable;
import java.util.concurrent.ExecutionException;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.Future;

public class ballShootingWithDrag {

    static final double g = 9.81;
    static final double EPS = 1e-8;
    static final double HIT_TOLERANCE = 0.20; // meters. a shot closer than this counts as a hit

    private static final int WORKER_COUNT = Math.max(1, Runtime.getRuntime().availableProcessors());
    private static final ExecutorService SEARCH_POOL = Executors.newFixedThreadPool(WORKER_COUNT, r -> {
        Thread t = new Thread(r);
        t.setDaemon(true);
        return t;
    });

    final PhysicsParams p;

    //New constructors that use the new params
    ballShootingWithDrag() {
        this(PhysicsParams.defaults());
    }

    ballShootingWithDrag(PhysicsParams p) {
        this.p = p;
    }


    Vector3 dragForce(Vector3 v_rel) {
        double speed = v_rel.magnitude();
        if (speed < 1e-9) return new Vector3(0,0,0);
        // Fd = -0.5 * rho * Cd * A * |v_rel| * v_rel
        double k = 0.5 * p.rho * p.Cd * p.area() * speed;
        return v_rel.scale(-k);
    }

    Vector3 liftForce(Vector3 v_rel, Vector3 omega) {
        double speed = v_rel.magnitude();
        if (speed < 1e-9) return new Vector3(0,0,0);
        Vector3 cross = omega.cross(v_rel);
        double crossMag = cross.magnitude();
        if (crossMag < 1e-9) return new Vector3(0,0,0);
        // direction = (omega x v_rel) normalized
        Vector3 dir = cross.scale(1.0 / crossMag);
        // magnitude = 0.5 * rho * Cl * A * speed^2
        double mag = 0.5 * p.rho * p.Cl * p.area() * speed * speed;
        return dir.scale(mag);
    }

    // acceleration including gravity
    // v_robot is the shooter's velocity (used at launch in solveShot). Wind is zero, so
    // air-relative velocity for drag/Magnus is the ball's world velocity.
    Vector3 acceleration(Vector3 v_world, Vector3 v_robot, Vector3 omega) {

        Vector3 v_rel = v_world;
        Vector3 Fd = dragForce(v_rel);
        Vector3 Fl = liftForce(v_rel, omega);
        Vector3 Fg = new Vector3(0, 0, -p.mass * g);
        Vector3 total = Fd.add(Fl).add(Fg);
        return total.scale(1.0 / p.mass);
    }

    void rk4Step(State s, double dt, Vector3 v_robot) {
        // State s has position p and velocity v (both world-frame)
        Vector3 p0 = s.p;
        Vector3 v0 = s.v;

        // k1
        Vector3 a1 = acceleration(v0, v_robot, p.omega);
        Vector3 k1v = a1.scale(dt);
        Vector3 k1p = v0.scale(dt);

        // k2
        Vector3 v2 = v0.add(k1v.scale(0.5));
        Vector3 a2 = acceleration(v2, v_robot, p.omega);
        Vector3 k2v = a2.scale(dt);
        Vector3 k2p = v2.scale(dt);

        // k3
        Vector3 v3 = v0.add(k2v.scale(0.5));
        Vector3 a3 = acceleration(v3, v_robot, p.omega);
        Vector3 k3v = a3.scale(dt);
        Vector3 k3p = v3.scale(dt);

        // k4
        Vector3 v4 = v0.add(k3v);
        Vector3 a4 = acceleration(v4, v_robot, p.omega);
        Vector3 k4v = a4.scale(dt);
        Vector3 k4p = v4.scale(dt);

        // update
        s.p = p0.add(k1p.add(k2p.scale(2.0)).add(k3p.scale(2.0)).add(k4p).scale(1.0/6.0));
        s.v = v0.add(k1v.add(k2v.scale(2.0)).add(k3v.scale(2.0)).add(k4v).scale(1.0/6.0));
    }

    // simulate trajectory until it passes hub Z or hits ground or max time
    // returns closest approach to hub (distance) and also final state when crossing hub plane
    SimulationResult simulate(Vector3 initialPos, Vector3 initialVelWorld, Vector3 hubPos, Vector3 v_robot) {
        double dt = 0.005; // tune for accuracy/perf
        State s = new State(initialPos.clone(), initialVelWorld.clone());
        double t = 0;
        double maxT = 5.0; // safety
        double bestDist = Double.POSITIVE_INFINITY;
        State bestState = null;
        double bestTime = 0;
        List<Vector3> path = new ArrayList<>();

        double prevZ = initialPos.z;

        while (t < maxT) {
            //Add the paths to the arraylist
            path.add(s.p.clone());

            // update best distance
            double dist = s.p.subtract(hubPos).magnitude();
            if (dist < bestDist) {
                bestDist = dist;
                bestState = new State(s.p.clone(), s.v.clone());
                bestTime = t;
            }
            // if ball passed hub Z going downward and horizontal beyond hub plane, optional rules
            // We'll stop if the ball is below hubZ - 0.5 and descending
            if (s.p.z < 0) break; // hit floor (z=0 ground; was z<-1 which let it go underground)
            // stop if ball has traveled over 100 meters
            if (Math.hypot(s.p.x - initialPos.x, s.p.y - initialPos.y) > 100.0) break;

            // integrate one step
            rk4Step(s, dt, v_robot);
            t += dt;

            if ((s.p.z - hubPos.z) < 0 && (prevZ - hubPos.z) > 0) {
                //crossed hub. If this triggers on the descending, we should break since we've already gone under the hub.
                // but only if we've actually reached the target in XY — otherwise a lob still short of the hub gets cut off
                double dTarget = Math.hypot(hubPos.x - initialPos.x, hubPos.y - initialPos.y);
                double along = 0;
                if (dTarget > EPS) {
                    along = ((s.p.x - initialPos.x) * (hubPos.x - initialPos.x)
                            + (s.p.y - initialPos.y) * (hubPos.y - initialPos.y)) / dTarget;
                }
                if (along >= dTarget) break;
            }
            prevZ = s.p.z;  // update previous z
        }
        // return best distance and state when closest
        return new SimulationResult(bestDist, bestState, bestTime, path);
    }


    ShotSolution solveShot(Vector3 shooterPos, Vector3 hubPos, Vector3 v_robot, int angleSamples) {
        double baseHeading = Math.atan2(hubPos.y - shooterPos.y, hubPos.x - shooterPos.x);
        double dTarget = Math.hypot(hubPos.x - shooterPos.x, hubPos.y - shooterPos.y);

        // with spin the ball curves, so try a few heading offsets around atan2; no spin => just the original heading
        int headingSamples = 1;
        double headingSpan = Math.toRadians(20.0);
        if (p.omega.magnitude() > 1e-8) headingSamples = 11;

        ShotSolution best = null;

        for (int h = 0; h < headingSamples; ++h) {
            double heading = baseHeading;
            if (headingSamples > 1) {
                heading = baseHeading - headingSpan + 2.0 * headingSpan * h / (headingSamples - 1);
            }

            for (int i = 0; i < angleSamples; ++i) {
                double frac = (i + 0.5) / angleSamples;
                double thetaMin = Math.toRadians(5.0), thetaMax = Math.toRadians(75.0);
                double theta = thetaMin + (thetaMax - thetaMin) * frac;

                ShotSolution candidate = solveCell(
                        shooterPos, hubPos, v_robot, dTarget, heading, theta
                );

                if (candidate != null && (best == null || candidate.err < best.err)) {
                    best = candidate;
                }
            }
        }

        if (best == null || best.err > HIT_TOLERANCE) return null;

        return best;
    }

    ShotSolution solveShotParallel(Vector3 shooterPos, Vector3 hubPos, Vector3 v_robot, int angleSamples) {
        double baseHeading = Math.atan2(hubPos.y - shooterPos.y, hubPos.x - shooterPos.x);
        double dTarget = Math.hypot(hubPos.x - shooterPos.x, hubPos.y - shooterPos.y);

        int headingSamples = 1;
        double headingSpan = Math.toRadians(20.0);
        if (p.omega.magnitude() > 1e-8) headingSamples = 11;

        List<Callable<ShotSolution>> tasks = new ArrayList<>();
        for (int h = 0; h < headingSamples; ++h) {
            double heading = (headingSamples > 1)
                    ? baseHeading - headingSpan + 2.0 * headingSpan * h / (headingSamples - 1)
                    : baseHeading;

            for (int i = 0; i < angleSamples; ++i) {
                double frac = (i + 0.5) / angleSamples;
                double theta = Math.toRadians(5.0) + (Math.toRadians(75.0) - Math.toRadians(5.0)) * frac;
                tasks.add(() -> solveCell(shooterPos, hubPos, v_robot, dTarget, heading, theta));
            }
        }

        ShotSolution best = null;
        try {
            for (Future<ShotSolution> future : SEARCH_POOL.invokeAll(tasks)) {
                ShotSolution candidate = future.get();
                if (candidate != null && (best == null || candidate.err < best.err)) {
                    best = candidate;
                }
            }
        } catch (InterruptedException e) {
            Thread.currentThread().interrupt();
            return null;
        } catch (ExecutionException e) {
            throw new RuntimeException(e.getCause());
        }

        if (best == null || best.err > HIT_TOLERANCE) return null;
        return best;
    }

    private ShotSolution solveCell(Vector3 shooterPos, Vector3 hubPos, Vector3 v_robot,
                                   double dTarget, double heading, double theta) {
        ShotSolution bestCell = null;
        double vLow = 1.0, vHigh = 50.0;

        for (int iter = 0; iter < 40; ++iter) {
            if (Thread.currentThread().isInterrupted()) {
                return null;
                //make sure the thread kills itself when we tell it to
            }
            double vMid = 0.5 * (vLow + vHigh);
            Vector3 vRobot = new Vector3(
                    vMid * Math.cos(theta) * Math.cos(heading),
                    vMid * Math.cos(theta) * Math.sin(heading),
                    vMid * Math.sin(theta)
            );
            Vector3 vel = vRobot.add(v_robot);
            SimulationResult res = simulate(shooterPos, vel, hubPos, v_robot);

            double err = res.closestDistance;
            double dAtClosest = 0;
            if (dTarget > EPS && res.bestState != null) {
                dAtClosest = ((res.bestState.p.x - shooterPos.x) * (hubPos.x - shooterPos.x)
                        + (res.bestState.p.y - shooterPos.y) * (hubPos.y - shooterPos.y)) / dTarget;
            }

            double wheelSpeedNeeded = vRobot.magnitude();
            ShotSolution sol = new ShotSolution(theta, vel.magnitude(), heading, wheelSpeedNeeded, err);

            boolean descending = res.bestState != null && res.bestState.v.z < 0;
            if (descending && (bestCell == null || sol.err < bestCell.err)) {
                bestCell = sol;
                if (Math.abs(err) < HIT_TOLERANCE) break;
            }

            if (dAtClosest < dTarget) {
                vLow = vMid;
            } else {
                vHigh = vMid;
            }
        }

        return bestCell;
    }

    //return the actual simulation that created the solution by recreating it
    SimulationResult simulateSolution(Vector3 shooterPos, Vector3 hubPos, Vector3 v_robot, ShotSolution sol) {
        Vector3 vMuzzle = new Vector3(
                sol.wheelSpeed * Math.cos(sol.theta) * Math.cos(sol.heading),
                sol.wheelSpeed * Math.cos(sol.theta) * Math.sin(sol.heading),
                sol.wheelSpeed * Math.sin(sol.theta)
        );
        Vector3 initialVelWorld = vMuzzle.add(v_robot);
        return simulate(shooterPos, initialVelWorld, hubPos, v_robot);
    }
}
