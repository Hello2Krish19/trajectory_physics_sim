
import java.awt.BorderLayout;
import java.awt.Color;
import java.awt.FlowLayout;
import java.awt.Font;
import java.awt.GridLayout;
import java.awt.event.ActionListener;
import javax.swing.BorderFactory;
import javax.swing.JButton;
import javax.swing.JFrame;
import javax.swing.JLabel;
import javax.swing.JPanel;
import javax.swing.JTextField;

//our jframe
public class SimulatorFrame extends JFrame {
    private final TrajectoryPanel trajectoryPanel;
    private final ballShootingWithDrag solver;

    private final Vector3 shooterPos = new Vector3(0.0, 0.0, 1.0);
    private final Vector3 robotVel = new Vector3(0.0, 0.0, 0.0);

    private final JTextField targetXField;
    private final JTextField targetYField;
    private final JTextField targetZField;
    private final JButton solveButton;

    private final JLabel thetaLabel;
    private final JLabel speedLabel;
    private final JLabel headingLabel;
    private final JLabel errorLabel;

    public SimulatorFrame() {
        super("Trajectory Physics Simulator");
        setDefaultCloseOperation(JFrame.EXIT_ON_CLOSE);
        setLayout(new BorderLayout());

        this.solver = new ballShootingWithDrag();

        // --- Top control bar: target (x, y, z) + Solve button ---
        JPanel controlPanel = new JPanel(new FlowLayout(FlowLayout.LEFT, 10, 8));
        controlPanel.setBackground(new Color(32, 35, 42));
        controlPanel.setBorder(BorderFactory.createMatteBorder(
                0, 0, 1, 0, new Color(55, 60, 70)));

        targetXField = createInputField("15.0");
        targetYField = createInputField("0.0");
        targetZField = createInputField("2.5");
        solveButton = new JButton("Solve");

        controlPanel.add(createBarLabel("Target X (m):"));
        controlPanel.add(targetXField);
        controlPanel.add(createBarLabel("Y (m):"));
        controlPanel.add(targetYField);
        controlPanel.add(createBarLabel("Z (m):"));
        controlPanel.add(targetZField);
        controlPanel.add(solveButton);

        add(controlPanel, BorderLayout.NORTH);

        // --- Center trajectory canvas ---
        trajectoryPanel = new TrajectoryPanel();
        add(trajectoryPanel, BorderLayout.CENTER);

        // --- Bottom telemetry readout ---
        JPanel readoutPanel = new JPanel(new GridLayout(1, 4, 12, 0));
        readoutPanel.setBackground(new Color(32, 35, 42));
        readoutPanel.setBorder(BorderFactory.createCompoundBorder(
                BorderFactory.createMatteBorder(
                        1, 0, 0, 0, new Color(55, 60, 70)),
                BorderFactory.createEmptyBorder(8, 14, 8, 14)
        ));

        thetaLabel = createBarLabel("Elevation: --");
        speedLabel = createBarLabel("Speed: --");
        headingLabel = createBarLabel("Heading: --");
        errorLabel = createBarLabel("Error: --");

        readoutPanel.add(thetaLabel);
        readoutPanel.add(speedLabel);
        readoutPanel.add(headingLabel);
        readoutPanel.add(errorLabel);

        add(readoutPanel, BorderLayout.SOUTH);

        ActionListener solveAction = e -> solveFromInputs();
        solveButton.addActionListener(solveAction);
        targetXField.addActionListener(solveAction);
        targetYField.addActionListener(solveAction);
        targetZField.addActionListener(solveAction);

        pack();
        setLocationRelativeTo(null);

        solveFromInputs();
    }

    private JTextField createInputField(String initialValue) {
        JTextField field = new JTextField(initialValue, 6);
        field.setFont(new Font("SansSerif", Font.PLAIN, 13));
        return field;
    }

    private JLabel createBarLabel(String text) {
        JLabel label = new JLabel(text);
        label.setForeground(new Color(220, 225, 235));
        label.setFont(new Font("SansSerif", Font.PLAIN, 13));
        return label;
    }

    private void solveFromInputs() {
        double tx, ty, tz;

        try {
            tx = Double.parseDouble(targetXField.getText().trim());
            ty = Double.parseDouble(targetYField.getText().trim());
            tz = Double.parseDouble(targetZField.getText().trim());

            //actual edge case handling? Real? Am I professional now?
            if (!Double.isFinite(tx) || !Double.isFinite(ty) || !Double.isFinite(tz)) {
                throw new NumberFormatException("Non-finite coordinate");
            }
        } catch (NumberFormatException ex) {
            setStatusMessage("Invalid number");
            trajectoryPanel.setTrajectory(shooterPos, null, null, null);
            return;
        }

        Vector3 hubPos = new Vector3(tx, ty, tz);
        ShotSolution sol = solver.solveShot(shooterPos, hubPos, robotVel, 20);

        if (sol == null) {
            setStatusMessage("Out of range");
            trajectoryPanel.setTrajectory(shooterPos, hubPos, null, null);
            return;
        }

        SimulationResult res = solver.simulateSolution(
                shooterPos, hubPos, robotVel, sol);

        thetaLabel.setText(String.format(
                "Elevation: %.2f deg", Math.toDegrees(sol.theta)));
        speedLabel.setText(String.format(
                "Speed: %.2f m/s", sol.wheelSpeed));
        headingLabel.setText(String.format(
                "Heading: %.2f deg", Math.toDegrees(sol.heading)));
        errorLabel.setText(String.format("Error: %.3f m", sol.err));

        trajectoryPanel.setTrajectory(shooterPos, hubPos, sol, res);
    }

    private void setStatusMessage(String status) {
        thetaLabel.setText("Elevation: --");
        speedLabel.setText("Speed: --");
        headingLabel.setText("Heading: --");
        errorLabel.setText("Status: " + status);
    }

    public void setTrajectory(
            Vector3 shooterPos,
            Vector3 hubPos,
            ShotSolution solution,
            SimulationResult result) {
        trajectoryPanel.setTrajectory(shooterPos, hubPos, solution, result);
    }
}
