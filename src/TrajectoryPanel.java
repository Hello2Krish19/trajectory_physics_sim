
import javax.swing.JPanel;
import java.awt.Color;
import java.awt.Dimension;
import java.awt.Font;
import java.awt.FontMetrics;
import java.awt.Graphics;
import java.awt.Graphics2D;
import java.awt.RenderingHints;
import java.awt.BasicStroke;
import java.awt.geom.Path2D;

public class TrajectoryPanel extends JPanel {

    private SimulationResult result;
    private ShotSolution solution;
    private Vector3 shooterPos;
    private Vector3 hubPos;
    //We need these to actually draw the thing

    public TrajectoryPanel() {
        setPreferredSize(new Dimension(1100, 520));
        setBackground(new Color(24, 26, 31));
    }

    @Override
    protected void paintComponent(Graphics g) {
        super.paintComponent(g);
        Graphics2D g2 = (Graphics2D) g;
        //^We can do this because swing always passes a graphics2d object at runtime. We can't change the constructor
        //Bc of legacy code
        g2.setRenderingHint(RenderingHints.KEY_ANTIALIASING, RenderingHints.VALUE_ANTIALIAS_ON);

        if (result == null || result.path == null || result.path.isEmpty()
                || shooterPos == null || hubPos == null) {
            drawStatusOverlay(g2);
            return;
        }

        int midX = getWidth() / 2;
        g2.setColor(new Color(55, 60, 70));
        g2.setStroke(new BasicStroke(1f));
        g2.drawLine(midX, 55, midX, getHeight() - 25);

        int padLeft = 55, padRight = 25, padTop = 80, padBottom = 45;
        int sideW = midX - padLeft - padRight;
        int sideH = getHeight() - padTop - padBottom;
        if (sideW > 0 && sideH > 0) {
            drawSideView(g2, padLeft, padTop, sideW, sideH);
        }

        int topX = midX + padLeft;
        int topW = getWidth() - midX - padLeft - padRight;
        int topH = getHeight() - padTop - padBottom;
        if (topW > 0 && topH > 0) {
            drawTopDownView(g2, topX, padTop, topW, topH);
        }
    }

    private void drawStatusOverlay(Graphics2D g2) {
        String title;
        String detail = null;
        Color titleColor;

        if (shooterPos != null && hubPos != null) {
            title = "Target out of range";
            titleColor = new Color(255, 110, 90);
            double dist = hubPos.subtract(shooterPos).magnitude();
            detail = String.format(
                    "No valid shot to (%.2f, %.2f, %.2f) — %.2f m away",
                    hubPos.x, hubPos.y, hubPos.z, dist);
        } else if (shooterPos != null) {
            title = "Invalid target coordinates";
            titleColor = new Color(255, 180, 90);
        } else {
            title = "No trajectory plotted yet.";
            titleColor = Color.LIGHT_GRAY;
        }

        Font titleFont = new Font("SansSerif", Font.BOLD, 18);
        g2.setFont(titleFont);
        g2.setColor(titleColor);
        FontMetrics fmTitle = g2.getFontMetrics();
        int titleX = (getWidth() - fmTitle.stringWidth(title)) / 2;
        int titleY = getHeight() / 2 - (detail != null ? 8 : 0);
        g2.drawString(title, titleX, titleY);

        if (detail != null) {
            Font detailFont = new Font("SansSerif", Font.PLAIN, 13);
            g2.setFont(detailFont);
            g2.setColor(new Color(180, 190, 205));
            FontMetrics fmDetail = g2.getFontMetrics();
            int detailX = (getWidth() - fmDetail.stringWidth(detail)) / 2;
            g2.drawString(detail, detailX, titleY + 24);
        }
    }

    private void drawSideView(Graphics2D g2, int plotX, int plotY, int plotW, int plotH) {
        g2.setColor(new Color(180, 190, 205));
        g2.setFont(new Font("SansSerif", Font.BOLD, 13));
        g2.drawString("Side Profile (Range vs. Height Z)", plotX, plotY - 12);

        double minR = Math.min(0.0, alongTrackRange(hubPos));
        double maxR = Math.max(1.0, alongTrackRange(hubPos));
        double maxZ = Math.max(1.0, Math.max(shooterPos.z, hubPos.z));

        for (Vector3 p : result.path) {
            double r = alongTrackRange(p);
            if (r < minR) minR = r;
            if (r > maxR) maxR = r;
            if (p.z > maxZ) maxZ = p.z;
        }

        minR -= 0.5;
        maxR += 0.5;
        maxZ *= 1.15;

        double scale = Math.min(plotW / (maxR - minR), plotH / maxZ);
        int originX = plotX + (int) Math.round(-minR * scale);
        int groundY = plotY + plotH;

        // 1-meter grid lines
        g2.setColor(new Color(42, 46, 54));
        g2.setStroke(new BasicStroke(1f));
        for (int r = (int) Math.floor(minR); r <= (int) Math.ceil(maxR); r++) {
            int gx = originX + (int) Math.round(r * scale);
            if (gx >= plotX && gx <= plotX + plotW) {
                g2.drawLine(gx, plotY, gx, groundY);
            }
        }
        for (int z = 0; z <= (int) Math.ceil(maxZ); z++) {
            int gy = groundY - (int) Math.round(z * scale);
            if (gy >= plotY && gy <= groundY) {
                g2.drawLine(plotX, gy, plotX + plotW, gy);
            }
        }

        // Ground line (z = 0)
        g2.setColor(new Color(110, 120, 130));
        g2.setStroke(new BasicStroke(2f));
        g2.drawLine(plotX, groundY, plotX + plotW, groundY);

        // Flight path curve
        Path2D curve = new Path2D.Double();
        for (int i = 0; i < result.path.size(); i++) {
            Vector3 p = result.path.get(i);
            double px = originX + alongTrackRange(p) * scale;
            double py = groundY - p.z * scale;
            if (i == 0) {
                curve.moveTo(px, py);
            } else {
                curve.lineTo(px, py);
            }
        }
        g2.setColor(new Color(80, 200, 255));
        g2.setStroke(new BasicStroke(2.5f));
        g2.draw(curve);

        // Shooter, Hub, and Closest Approach markers
        g2.setFont(new Font("SansSerif", Font.PLAIN, 12));
        int sx = originX + (int) Math.round(alongTrackRange(shooterPos) * scale);
        int sy = groundY - (int) Math.round(shooterPos.z * scale);
        g2.setColor(new Color(90, 220, 130));
        g2.fillOval(sx - 5, sy - 5, 10, 10);
        g2.drawString("Shooter", sx - 18, sy + 18);

        int hx = originX + (int) Math.round(alongTrackRange(hubPos) * scale);
        int hy = groundY - (int) Math.round(hubPos.z * scale);
        g2.setColor(new Color(255, 110, 90));
        g2.fillOval(hx - 6, hy - 6, 12, 12);
        g2.drawString("Hub", hx - 10, hy - 10);

        if (result.bestState != null) {
            int bx = originX + (int) Math.round(
                    alongTrackRange(result.bestState.p) * scale);
            int by = groundY - (int) Math.round(result.bestState.p.z * scale);
            g2.setColor(new Color(255, 215, 0));
            g2.drawOval(bx - 5, by - 5, 10, 10);
        }
    }

    private void drawTopDownView(Graphics2D g2, int plotX, int plotY, int plotW, int plotH) {
        g2.setColor(new Color(180, 190, 205));
        g2.setFont(new Font("SansSerif", Font.BOLD, 13));
        g2.drawString("Top-Down View (World X vs. Y)", plotX, plotY - 12);

        double minX = Math.min(shooterPos.x, hubPos.x);
        double maxX = Math.max(shooterPos.x, hubPos.x);
        double minY = Math.min(shooterPos.y, hubPos.y);
        double maxY = Math.max(shooterPos.y, hubPos.y);

        for (Vector3 p : result.path) {
            if (p.x < minX) minX = p.x;
            if (p.x > maxX) maxX = p.x;
            if (p.y < minY) minY = p.y;
            if (p.y > maxY) maxY = p.y;
        }

        minX -= 0.5;
        maxX += 0.5;
        minY -= 0.5;
        maxY += 0.5;

        // Keep at least a 2 m span so straight shots along an axis still show surrounding grid context
        double minSpan = 2.0;
        if (maxX - minX < minSpan) {
            double mid = 0.5 * (minX + maxX);
            minX = mid - 0.5 * minSpan;
            maxX = mid + 0.5 * minSpan;
        }
        if (maxY - minY < minSpan) {
            double mid = 0.5 * (minY + maxY);
            minY = mid - 0.5 * minSpan;
            maxY = mid + 0.5 * minSpan;
        }

        double spanX = maxX - minX;
        double spanY = maxY - minY;
        double scale = Math.min(plotW / spanX, plotH / spanY);

        double offsetX = plotX + (plotW - spanX * scale) * 0.5;
        double offsetY = plotY + (plotH - spanY * scale) * 0.5;

        // 1-meter grid lines
        g2.setStroke(new BasicStroke(1f));
        for (int gx = (int) Math.ceil(minX); gx <= (int) Math.floor(maxX); gx++) {
            int px = (int) Math.round(offsetX + (gx - minX) * scale);
            g2.setColor(gx == 0 ? new Color(75, 82, 95) : new Color(42, 46, 54));
            g2.drawLine(px, plotY, px, plotY + plotH);
        }
        for (int gy = (int) Math.ceil(minY); gy <= (int) Math.floor(maxY); gy++) {
            int py = (int) Math.round(offsetY + (maxY - gy) * scale);
            g2.setColor(gy == 0 ? new Color(75, 82, 95) : new Color(42, 46, 54));
            g2.drawLine(plotX, py, plotX + plotW, py);
        }

        int sx = (int) Math.round(offsetX + (shooterPos.x - minX) * scale);
        int sy = (int) Math.round(offsetY + (maxY - shooterPos.y) * scale);
        int hx = (int) Math.round(offsetX + (hubPos.x - minX) * scale);
        int hy = (int) Math.round(offsetY + (maxY - hubPos.y) * scale);

        // Direct line of sight from Shooter to Hub (reference for lateral curve)
        g2.setColor(new Color(110, 120, 130, 140));
        g2.setStroke(new BasicStroke(1f, BasicStroke.CAP_BUTT,
                BasicStroke.JOIN_MITER, 10f, new float[]{5f, 5f}, 0f));
        g2.drawLine(sx, sy, hx, hy);

        // Initial launch heading indicator
        if (solution != null) {
            int aimLenPx = 28;
            int ax = sx + (int) Math.round(Math.cos(solution.heading) * aimLenPx);
            int ay = sy - (int) Math.round(Math.sin(solution.heading) * aimLenPx);
            g2.setColor(new Color(255, 215, 0, 180));
            g2.setStroke(new BasicStroke(1.5f));
            g2.drawLine(sx, sy, ax, ay);
        }

        // Flight path curve (XY projection)
        Path2D curve = new Path2D.Double();
        for (int i = 0; i < result.path.size(); i++) {
            Vector3 p = result.path.get(i);
            double px = offsetX + (p.x - minX) * scale;
            double py = offsetY + (maxY - p.y) * scale;
            if (i == 0) {
                curve.moveTo(px, py);
            } else {
                curve.lineTo(px, py);
            }
        }
        g2.setColor(new Color(80, 200, 255));
        g2.setStroke(new BasicStroke(2.5f));
        g2.draw(curve);

        // Shooter, Hub, and Closest Approach markers
        g2.setFont(new Font("SansSerif", Font.PLAIN, 12));
        g2.setColor(new Color(90, 220, 130));
        g2.fillOval(sx - 5, sy - 5, 10, 10);
        g2.drawString("Shooter", sx - 18, sy + 18);

        g2.setColor(new Color(255, 110, 90));
        g2.fillOval(hx - 6, hy - 6, 12, 12);
        g2.drawString("Hub", hx - 10, hy - 10);

        if (result.bestState != null) {
            int bx = (int) Math.round(
                    offsetX + (result.bestState.p.x - minX) * scale);
            int by = (int) Math.round(
                    offsetY + (maxY - result.bestState.p.y) * scale);
            g2.setColor(new Color(255, 215, 0));
            g2.setStroke(new BasicStroke(1.5f));
            g2.drawOval(bx - 5, by - 5, 10, 10);
        }
    }

    //Load up the trajectory
    public void setTrajectory(Vector3 shooterPos, Vector3 hubPos, ShotSolution solution, SimulationResult result) {
        this.shooterPos = shooterPos;
        this.hubPos = hubPos;
        this.solution = solution;
        this.result = result;
        repaint();
    }

    // Project 3D world point onto horizontal range along the shooter -> hub line
    private double alongTrackRange(Vector3 p) {
        double dx = hubPos.x - shooterPos.x;
        double dy = hubPos.y - shooterPos.y;
        double dTarget = Math.hypot(dx, dy);
        if (dTarget < 1e-8) {
            return Math.hypot(p.x - shooterPos.x, p.y - shooterPos.y);
        }
        return ((p.x - shooterPos.x) * dx + (p.y - shooterPos.y) * dy) / dTarget;
    }
}
