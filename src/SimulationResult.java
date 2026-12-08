import java.util.List;

public class SimulationResult {

     public double closestDistance; // distance to hub at closest approach
     public State bestState;        // ball state at closest approach
     public double time;            // time to reach that state
     public List<Vector3> path;     // sampled world-frame positions along flight


     public SimulationResult(double closestDistance, State bestState, double time,List<Vector3> path) {
         this.closestDistance = closestDistance;
         this.bestState = bestState;
         this.time = time;
         this.path = path;
     }

     @Override
     public String toString() {
         return String.format("SimulationResult(closestDistance=%.3f, bestState=%s, time=%.3f, points=%d)",
                 closestDistance, bestState, time, path != null ? path.size() : 0);
     }
}
