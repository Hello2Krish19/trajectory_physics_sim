// All the tunable physics numbers in one place
// //Immutable, so it is safe to share between threads later (gold)

public class PhysicsParams {
    public final double rho;    // air density kg/m^3
    public final double radius; // ball radius (m)
    public final double Cd;     // drag coefficient (0 = no drag)
    public final double Cl;     // Magnus/lift coefficient
    public final double mass;   // kg
    public final Vector3 omega; // spin vector (rad/s), world frame (zero vector = no spin)

    public PhysicsParams(double rho, double radius, double Cd, double Cl, double mass, Vector3 omega) {
        this.rho = rho;
        this.radius = radius;
        this.Cd = Cd;
        this.Cl = Cl;
        this.mass = mass;
        this.omega = omega;
    }

    // area facing the airflow
    public double area() {
        return Math.PI * radius * radius;
    }

    // same numbers the solver used before this class existed
    public static PhysicsParams defaults() {
        return new PhysicsParams(1.225, 0.0762, 0.47, 0.2, 0.145, new Vector3(0, -10.0, 0));
    }

    // plain vacuum projectile motion, for tests
    public static PhysicsParams noDragNoSpin() {
        return new PhysicsParams(1.225, 0.0762, 0.0, 0.0, 0.145, new Vector3(0, 0, 0));
    }
}