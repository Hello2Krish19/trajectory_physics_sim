import javax.swing.JFrame;
import java.awt.BorderLayout;

//Our jframe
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
}