import javax.swing.JFrame;
import java.awt.BorderLayout;

//our jframe
public class SimulatorFrame extends JFrame {
    private final TrajectoryPanel trajectoryPanel;

    public SimulatorFrame() {
        super("Trajectory Physics Simulator");
        setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
        setLayout(new BorderLayout());

        trajectoryPanel = new TrajectoryPanel();
        add(trajectoryPanel, BorderLayout.CENTER);

        pack();
        setLocationRelativeTo(null);
    }

    public void setTrajectory(Vector3 shooterPos, Vector3 hubPos, ShotSolution solution, SimulationResult result) {
        trajectoryPanel.setTrajectory(shooterPos, hubPos, solution, result);
    }
}