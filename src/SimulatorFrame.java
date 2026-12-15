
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

//Thread imports
import java.util.concurrent.ExecutionException;
import javax.swing.SwingWorker;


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

    private SwingWorker<SolveOutcome, Void> activeWorker;
    private long solveGeneration = 0; //keep track of the newest generation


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

        //Kill the old calculation
        if (activeWorker != null && !activeWorker.isDone()) {
            activeWorker.cancel(true);
        }

        final long myGen = ++solveGeneration;
        final Vector3 hubPos = new Vector3(tx, ty, tz);

        solveButton.setText("Solving...");
        thetaLabel.setText("Elevation: --");
        speedLabel.setText("Speed: --");
        headingLabel.setText("Heading: --");
        errorLabel.setText("Status: Solving...");

        activeWorker = new SwingWorker<SolveOutcome, Void>() {
            @Override
            protected SolveOutcome doInBackground() {
                ShotSolution sol = solver.solveShotParallel(shooterPos, hubPos, robotVel, 20);
                SimulationResult res = (sol != null && !isCancelled())
                        ? solver.simulateSolution(shooterPos, hubPos, robotVel, sol)
                        : null;
                return new SolveOutcome(hubPos, sol, res);
            }

            @Override
            protected void done() {
                if (isCancelled() || myGen != solveGeneration) {
                    return;
                }
                solveButton.setText("Solve");
                try {
                    SolveOutcome outcome = get();
                    if (outcome.solution == null) {
                        setStatusMessage("Out of range");
                        trajectoryPanel.setTrajectory(shooterPos, outcome.hubPos, null, null);
                        return;
                    }
                    thetaLabel.setText(String.format("Elevation: %.2f deg", Math.toDegrees(outcome.solution.theta)));
                    speedLabel.setText(String.format("Speed: %.2f m/s", outcome.solution.wheelSpeed));
                    headingLabel.setText(String.format("Heading: %.2f deg", Math.toDegrees(outcome.solution.heading)));
                    errorLabel.setText(String.format("Error: %.3f m", outcome.solution.err));
                    trajectoryPanel.setTrajectory(shooterPos, outcome.hubPos, outcome.solution, outcome.result);
                } catch (InterruptedException | ExecutionException ex) {
                    setStatusMessage("Solve failed");
                    trajectoryPanel.setTrajectory(shooterPos, hubPos, null, null);
                }
            }
        };
        activeWorker.execute();

        //^ replaces trajectoryPanel.setTrajectory(shooterPos, hubPos, sol, res);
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

    //helper class to store everything we need
    private static class SolveOutcome {
        final Vector3 hubPos;
        final ShotSolution solution;
        final SimulationResult result;

        SolveOutcome(Vector3 hubPos, ShotSolution solution, SimulationResult result) {
            this.hubPos = hubPos;
            this.solution = solution;
            this.result = result;
        }
    }
}
