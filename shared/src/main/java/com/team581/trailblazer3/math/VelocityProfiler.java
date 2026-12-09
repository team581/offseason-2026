package com.team581.trailblazer3.math;

import static com.google.common.base.Preconditions.checkArgument;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.Goal;
import com.team581.trailblazer3.TickResult.LimitingFactor;
import edu.wpi.first.math.MathUtil;
import java.util.Arrays;
import java.util.List;
import java.util.Objects;

public final class VelocityProfiler {
  @FunctionalInterface
  public interface NodeBudgetEvaluator {
    void evaluate(double nodeProgress, double[] outSpeedAndTraction);
  }

  public record Result(double speed, boolean infeasible, LimitingFactor limitingFactor) {}

  /** Reuses the fixed path grid, its heading limits, and per-tick scratch buffers. */
  public static final class Workspace {
    private static final int HEADING_BUDGET_WIDTH = 5;

    private PathBuilder.Path fixedPath;
    private DrivetrainLimits fixedLimits;
    private List<HeadingSchedule> fixedSchedules = ImmutableList.of();
    private double[] fixedNodes = new double[0];
    private double[] headingBudgets = new double[0];
    private double[] rawNodes = new double[256];
    private int[] sourceNodes = new int[256];
    private double[] u = new double[256];
    private LimitingFactor[] factors = new LimitingFactor[256];
    private double[] curvature = new double[256];
    private double[] traction = new double[256];
    private double[] yawSlope = new double[256];
    private double[] yawLeft = new double[256];
    private double[] yawRight = new double[256];
    private double[] yawAngle = new double[256];
    private double[] tangentX = new double[256];
    private double[] tangentY = new double[256];
    private double[] signedCurvature = new double[256];
    private final double[] budgetScratch = new double[6];
    private final double[] fixedBudgetScratch = new double[6];
    private final double[] range = new double[2];
    private final double[] coefficients = new double[6];
    private final double[] geometryScratch = new double[5];

    // Pre-computes the fixed path grid and heading budget buffers off the active enable tick.
    public void prepare(
        PathBuilder.Path path, List<HeadingSchedule> schedules, DrivetrainLimits limits) {
      prepareFixedNodes(path, schedules, limits);
    }

    private void applyHeadingBudgets(
        int node, PathBuilder.Path path, List<HeadingSchedule> schedules, DrivetrainLimits limits) {
      int source = sourceNodes[node];
      if (source < 0) {
        for (var schedule : schedules) {
          schedule.constrain(rawNodes[node], path, limits, budgetScratch, geometryScratch);
        }
        return;
      }
      int offset = source * HEADING_BUDGET_WIDTH;
      if (Double.isNaN(headingBudgets[offset])) {
        fixedBudgetScratch[0] = Double.POSITIVE_INFINITY;
        Arrays.fill(fixedBudgetScratch, 2, 6, 0);
        for (var schedule : schedules) {
          schedule.constrain(rawNodes[node], path, limits, fixedBudgetScratch, geometryScratch);
        }
        headingBudgets[offset] = fixedBudgetScratch[0];
        System.arraycopy(fixedBudgetScratch, 2, headingBudgets, offset + 1, 4);
      }
      if (headingBudgets[offset] != Double.POSITIVE_INFINITY) {
        budgetScratch[0] = Math.min(budgetScratch[0], headingBudgets[offset]);
        System.arraycopy(headingBudgets, offset + 1, budgetScratch, 2, 4);
      }
    }

    private void ensureCapacity(int needed) {
      if (needed <= rawNodes.length) {
        return;
      }
      int nextCapacity = Math.max(needed, rawNodes.length * 2);
      rawNodes = new double[nextCapacity];
      sourceNodes = new int[nextCapacity];
      u = new double[nextCapacity];
      factors = new LimitingFactor[nextCapacity];
      curvature = new double[nextCapacity];
      traction = new double[nextCapacity];
      yawSlope = new double[nextCapacity];
      yawLeft = new double[nextCapacity];
      yawRight = new double[nextCapacity];
      yawAngle = new double[nextCapacity];
      tangentX = new double[nextCapacity];
      tangentY = new double[nextCapacity];
      signedCurvature = new double[nextCapacity];
    }

    private void prepareFixedNodes(
        PathBuilder.Path path, List<HeadingSchedule> schedules, DrivetrainLimits limits) {
      if (Objects.equals(path, fixedPath)
          && Objects.equals(limits, fixedLimits)
          && fixedSchedules.equals(schedules)) {
        return;
      }
      int intervals = (int) Math.ceil(path.length() / 0.05);
      int count = intervals + 1 + path.pieces().size() + path.anchors().size();
      for (var schedule : schedules) {
        count += schedule.nodeCount();
      }
      var nodes = new double[count];
      int next = 0;
      for (int i = 0; i <= intervals; i++) {
        nodes[next++] = path.length() * i / intervals;
      }
      for (var piece : path.pieces()) {
        nodes[next++] = piece.end();
      }
      for (double anchor : path.anchors()) {
        nodes[next++] = anchor;
      }
      for (var schedule : schedules) {
        for (int i = 0; i < schedule.nodeCount(); i++) {
          nodes[next++] = schedule.node(i);
        }
      }
      Arrays.sort(nodes);
      ensureCapacity(count + 2);
      fixedPath = path;
      fixedLimits = limits;
      fixedSchedules = List.copyOf(schedules);
      fixedNodes = nodes;
      headingBudgets = new double[schedules.isEmpty() ? 0 : count * HEADING_BUDGET_WIDTH];
      Arrays.fill(headingBudgets, Double.NaN);
    }

    private int selectNodes(double measured, double barrier) {
      // Keep the live endpoints and collapse nearby nodes in the same order as the sorted grid.
      rawNodes[0] = measured;
      sourceNodes[0] = -1;
      int count = 1;
      for (int i = 0; i < fixedNodes.length; i++) {
        double node = fixedNodes[i];
        if (node >= barrier) {
          break;
        }
        if (node - rawNodes[count - 1] > 1e-9) {
          rawNodes[count] = node;
          sourceNodes[count++] = i;
        }
      }
      if (barrier - rawNodes[count - 1] > 1e-9) {
        count++;
      }
      rawNodes[count - 1] = barrier;
      sourceNodes[count - 1] = -1;
      return count;
    }
  }

  public static Result profile(
      PathBuilder.Path path,
      List<Goal> goals,
      double measured,
      double startSpeed,
      double barrier,
      NodeBudgetEvaluator budgets,
      List<HeadingSchedule> headingSchedules,
      DrivetrainLimits limits,
      double dt,
      double lookaheadDt,
      Workspace workspace) {
    if (path.length() <= 1e-9 || measured >= barrier - 1e-9) {
      boolean overspeed = startSpeed > limits.braking() * dt + 1e-3;
      return new Result(
          0, overspeed, overspeed ? LimitingFactor.INFEASIBLE : LimitingFactor.GOAL_DECELERATION);
    }
    checkArgument(path.length() <= 100, "Path exceeds profile capacity");
    workspace.prepareFixedNodes(path, headingSchedules, limits);
    int n = workspace.selectNodes(measured, barrier);
    double[] s = workspace.rawNodes;
    if (n < 2) {
      boolean overspeed = startSpeed > limits.braking() * dt + 1e-3;
      return new Result(
          0, overspeed, overspeed ? LimitingFactor.INFEASIBLE : LimitingFactor.GOAL_DECELERATION);
    }

    double[] u = workspace.u;
    var factors = workspace.factors;
    double[] curvature = workspace.curvature;
    double[] traction = workspace.traction;
    double[] budgetScratch = workspace.budgetScratch;

    double[] geometry = workspace.geometryScratch;
    for (int i = 0; i < n; i++) {
      Arrays.fill(budgetScratch, 2, 6, 0);
      budgets.evaluate(s[i], budgetScratch);
      if (!headingSchedules.isEmpty()) {
        workspace.applyHeadingBudgets(i, path, headingSchedules, limits);
      }
      workspace.yawSlope[i] = budgetScratch[2];
      workspace.yawLeft[i] = budgetScratch[3];
      workspace.yawRight[i] = budgetScratch[4];
      workspace.yawAngle[i] = budgetScratch[5];
      path.sampleInto(s[i], geometry);
      workspace.tangentX[i] = geometry[2];
      workspace.tangentY[i] = geometry[3];
      workspace.signedCurvature[i] = geometry[4];
      u[i] = budgetScratch[0] * budgetScratch[0];
      traction[i] = budgetScratch[1];
      factors[i] = LimitingFactor.TOP_SPEED;
      double cap = nodeCap(workspace, limits, i);
      if (cap < u[i]) {
        u[i] = cap;
        factors[i] = LimitingFactor.CORNER_CENTRIPETAL;
      }
    }
    int segmentCount = n - 1;
    for (int i = 0; i < segmentCount; i++) {
      // Curvature is continuous and linear along each piece, and piece ends are nodes, so the
      // sharper end of an interval is the sharpest point in it.
      double k = Math.max(Math.abs(path.curvatureAt(s[i])), Math.abs(path.curvatureAt(s[i + 1])));
      curvature[i] = k;
      if (k > 0) {
        double turn = limits.turnRate() / k;
        double cap =
            Math.min(
                Math.min(Math.min(traction[i], traction[i + 1]), limits.lateral()) / k,
                turn * turn);
        if (cap < u[i]) {
          u[i] = cap;
          factors[i] = LimitingFactor.CORNER_CENTRIPETAL;
        }
        if (cap < u[i + 1]) {
          u[i + 1] = cap;
          factors[i + 1] = LimitingFactor.CORNER_CENTRIPETAL;
        }
      }
    }
    var anchors = path.anchors();
    for (int i = 0; i < goals.size(); i++) {
      int node = Arrays.binarySearch(s, 0, n, anchors.get(i));
      if (node >= 0) {
        double cap = goals.get(i).passSpeed();
        u[node] = Math.min(u[node], cap * cap);
      }
    }
    u[n - 1] = 0;
    factors[n - 1] =
        barrier < path.length()
            ? LimitingFactor.HEADING_HARD_GATE
            : LimitingFactor.GOAL_DECELERATION;
    for (int i = n - 2; i >= 0; i--) {
      double ds = s[i + 1] - s[i];
      double backward =
          reach(
              workspace,
              limits,
              i,
              ds,
              u[i + 1],
              Math.min(u[i], u[i + 1] + 2 * ds * limits.braking()),
              false,
              0);
      if (backward < u[i]) {
        u[i] = backward;
        factors[i] = factors[i + 1];
      }
    }
    double ceilingAtMeasured = u[0];
    double braking = Math.min(limits.braking(), traction[0]);
    double positiveStart = Math.max(0, startSpeed);
    double maxFeasibleStart = Math.sqrt(Math.max(0, u[0])) + braking * dt + 1e-4;
    boolean infeasible = startSpeed < -(braking * dt + 1e-4) || positiveStart > maxFeasibleStart;
    u[0] = Math.min(u[0], positiveStart * positiveStart);
    double speed = Math.sqrt(u[0]);
    double deceleration = Math.min(limits.braking(), traction[0]);
    if (deceleration <= 1e-6) {
      return new Result(0, true, LimitingFactor.INFEASIBLE);
    }
    double lag = lookaheadDt + limits.lag();
    double taper = Math.max(0.30, u[0] / (2 * deceleration));
    double lead = lag * Math.min(1, (barrier - measured) / taper);
    double lateral = u[0] * curvature[0];
    double available =
        Math.min(
            limits.acceleration(speed),
            Math.sqrt(Math.max(0, traction[0] * traction[0] - lateral * lateral)));
    double evaluation = Math.min(barrier, measured + speed * lead + 0.5 * available * lead * lead);
    int interval = 0;
    while (interval < n - 2 && s[interval + 1] < evaluation) {
      interval++;
    }
    // The full backward pass accounts for downstream braking. The forward pass only needs
    // to propagate acceleration to the two nodes used in the command interpolation.
    for (int i = 0; i <= interval; i++) {
      double ds = s[i + 1] - s[i];
      double cap = Math.min(u[i + 1], u[i] + 2 * ds * limits.accelerationCeiling());
      // The motor limit depends on the speed reached; evaluating it at a first estimate of that
      // speed (higher than the answer) is conservative.
      double estimate = reach(workspace, limits, i, ds, u[i], cap, true, u[i]);
      double forward = reach(workspace, limits, i, ds, u[i], cap, true, estimate);
      if (forward + 1e-9 < u[i + 1]) {
        factors[i + 1] = LimitingFactor.MOTOR_ACCELERATION;
        u[i + 1] = forward;
      }
    }
    double ds = s[interval + 1] - s[interval];
    double target =
        ds <= 1e-9
            ? u[interval]
            : MathUtil.interpolate(u[interval], u[interval + 1], (evaluation - s[interval]) / ds);
    LimitingFactor limitingFactor = factors[interval + 1];
    if (target > ceilingAtMeasured) {
      target = ceilingAtMeasured;
      limitingFactor = factors[0];
    }
    return new Result(
        Math.sqrt(Math.max(0, target)),
        infeasible,
        infeasible ? LimitingFactor.INFEASIBLE : limitingFactor);
  }

  public static Result profile(
      PathBuilder.Path path,
      List<Goal> goals,
      double measured,
      double startSpeed,
      double barrier,
      NodeBudgetEvaluator budgets,
      List<HeadingSchedule> headingSchedules,
      DrivetrainLimits limits,
      double dt,
      Workspace workspace) {
    return profile(
        path,
        goals,
        measured,
        startSpeed,
        barrier,
        budgets,
        headingSchedules,
        limits,
        dt,
        dt,
        workspace);
  }

  /**
   * Per-module coefficients at node {@code i}: with path speed² u and path acceleration x, module
   * {@code m}'s wheel moves along g·ṡ and is pushed with A·x + B·u. Writes {@code [gx, gy, Ax, Ay,
   * Bx, By]}; {@code right} picks the heading curvature on the far side of the node.
   */
  private static void coefficients(
      Workspace w, DrivetrainLimits limits, int i, int m, boolean right, double[] out) {
    double tx = w.tangentX[i];
    double ty = w.tangentY[i];
    double slope = w.yawSlope[i];
    double bend = right ? w.yawRight[i] : w.yawLeft[i];
    double cos = Math.cos(w.yawAngle[i]);
    double sin = Math.sin(w.yawAngle[i]);
    double ex = limits.leverX(m, cos, sin);
    double ey = limits.leverY(m, cos, sin);
    double c = limits.inertiaShare();
    double k = w.signedCurvature[i];
    out[0] = tx + slope * ex;
    out[1] = ty + slope * ey;
    out[2] = tx + c * slope * ex;
    out[3] = ty + c * slope * ey;
    out[4] = -k * ty + c * bend * ex;
    out[5] = k * tx + c * bend * ey;
  }

  /** Modules whose limits differ at node {@code i}: all of them while turning, else one. */
  private static int modules(Workspace w, DrivetrainLimits limits, int i) {
    boolean turning = w.yawSlope[i] != 0 || w.yawLeft[i] != 0 || w.yawRight[i] != 0;
    return turning ? limits.moduleCount() : 1;
  }

  /** Highest speed² at node {@code i} that every module's traction and steering allow. */
  private static double nodeCap(Workspace w, DrivetrainLimits limits, int i) {
    double cap = Double.POSITIVE_INFINITY;
    double[] k = w.coefficients;
    for (int m = 0; m < modules(w, limits, i); m++) {
      for (int side = 0; side < 2; side++) {
        coefficients(w, limits, i, m, side == 1, k);
        // Some x fits |A·x + B·u| <= F only while u·|A × B| <= F·|A|.
        double a = Math.hypot(k[2], k[3]);
        double cross = Math.abs(k[2] * k[5] - k[3] * k[4]);
        if (a < 1e-9) {
          cap = Math.min(cap, w.traction[i] / Math.max(1e-9, Math.hypot(k[4], k[5])));
        } else if (cross > 1e-12) {
          cap = Math.min(cap, w.traction[i] * a / cross);
        }
        // Steering: the wheel's direction changes by (g × g')/|g|² per meter; near |g| = 0 the
        // wheel reverses its drive instead of steering.
        double bend = side == 1 ? w.yawRight[i] : w.yawLeft[i];
        double cos = Math.cos(w.yawAngle[i]);
        double sin = Math.sin(w.yawAngle[i]);
        double ex = limits.leverX(m, cos, sin);
        double ey = limits.leverY(m, cos, sin);
        double slope = w.yawSlope[i];
        double gx = k[0];
        double gy = k[1];
        double dx = -w.signedCurvature[i] * w.tangentY[i] + bend * ex - slope * slope * ey;
        double dy = w.signedCurvature[i] * w.tangentX[i] + bend * ey + slope * slope * ex;
        double length = gx * gx + gy * gy;
        double sweep = Math.abs(gx * dy - gy * dx) / Math.max(length, 1e-12);
        if (length > 1e-4 && sweep > 1e-9) {
          double speed = limits.steerRate() / sweep;
          cap = Math.min(cap, speed * speed);
        }
      }
    }
    return cap;
  }

  /**
   * The highest speed² reachable over one step in closed form. Braking ({@code accelerating}
   * false): the highest speed² at node i from which node i + 1's {@code known} speed² can still be
   * reached. Accelerating: the highest speed² at node i + 1 reachable from node i's {@code known}
   * speed², with each motor evaluated at the speed {@code estimate}. Each module's traction is
   * checked at both ends of the step.
   */
  private static double reach(
      Workspace w,
      DrivetrainLimits limits,
      int i,
      double ds,
      double known,
      double cap,
      boolean accelerating,
      double estimate) {
    double[] range = w.range;
    range[0] = 0;
    range[1] = cap;
    double h = 1 / (2 * ds);
    // x = (u - known)·h when accelerating, (known - u)·h when braking.
    double sign = accelerating ? 1 : -1;
    for (int end = 0; end < 2; end++) {
      int node = i + end;
      // Is this end's speed² the unknown u, or the known one?
      boolean unknownHere = accelerating == (end == 1);
      double[] k = w.coefficients;
      for (int m = 0; m < modules(w, limits, node); m++) {
        coefficients(w, limits, node, m, end == 0, k);
        // Force = A·x + B·u_node = P·u + Q.
        double px = sign * k[2] * h + (unknownHere ? k[4] : 0);
        double py = sign * k[3] * h + (unknownHere ? k[5] : 0);
        double qx = -sign * k[2] * h * known + (unknownHere ? 0 : k[4] * known);
        double qy = -sign * k[3] * h * known + (unknownHere ? 0 : k[5] * known);
        DrivetrainLimits.within(px, py, qx, qy, w.traction[node], range);
        double wheel = Math.hypot(k[0], k[1]);
        if (accelerating && wheel > 1e-9) {
          double dx = k[0] / wheel;
          double dy = k[1] / wheel;
          double speed = wheel * Math.sqrt(Math.max(0, unknownHere ? estimate : known));
          DrivetrainLimits.below(
              px * dx + py * dy, qx * dx + qy * dy, limits.moduleMotor(speed), range);
        }
      }
      double slope = w.yawSlope[node];
      double bend = end == 0 ? w.yawRight[node] : w.yawLeft[node];
      if (slope != 0 || bend != 0) {
        // Turn acceleration θ''·u + θ'·x stays within maxAlpha.
        DrivetrainLimits.within(
            sign * slope * h + (unknownHere ? bend : 0),
            0,
            -sign * slope * h * known + (unknownHere ? 0 : bend * known),
            0,
            limits.maxAlpha(),
            range);
      }
    }
    if (range[0] > range[1]) {
      return Math.min(cap, known);
    }
    return Math.max(0, range[1]);
  }

  private VelocityProfiler() {}
}
