
//our JPanel
import javax.swing.JPanel;
import java.awt.Color;
import java.awt.Dimension;
import java.awt.Font;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.RenderingHints;

public class TrajectoryPanel extends JPanel {
    public TrajectoryPanel() {
        setPreferredSize(new Dimension(760, 500));
        setBackground(new Color(24, 26, 31));
    }

    @Override
    protected void paintComponent(Graphics g) {
        super.paintComponent(g);
        Graphics2D g2 = (Graphics2D) g;
        //^We can do this because swing always passes a graphics2d object at runtime. We can't change the constructor
        //Bc of legacy code
        g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);

        g2.setColor(Color.LIGHT_GRAY);
        g2.setFont(new Font("SansSerif", Font.PLAIN, 15));
        g2.drawString("No trajectory plotted yet.", 40, getHeight() / 2);
    }
}
