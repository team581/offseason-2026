package com.team581.trailblazer3.math;

import static com.google.common.base.Preconditions.checkArgument;

import com.team581.trailblazer3.Goal;
import com.team581.trailblazer3.HeadingPlan;
import com.team581.trailblazer3.field.FieldClearance;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.ArrayList;
import java.util.List;

public final class PathBuilder {
  public record Path(
      Translation2d origin,
      List<Piece> pieces,
      List<Double> anchors,
      double length,
      List<String> warnings) {
    public Path {
      pieces = List.copyOf(pieces);
      anchors = List.copyOf(anchors);
      warnings = List.copyOf(warnings);
    }

    public double curvatureAt(double s) {
      for (int i = 0; i < pieces.size(); i++) {
        var piece = pieces.get(i);
        if (s <= piece.end()) {
          return piece.curvatureAt(s);
        }
      }
      return pieces.isEmpty() ? 0 : pieces.get(pieces.size() - 1).curvatureAt(length);
    }

    public Sample sample(double s) {
      for (int i = 0; i < pieces.size(); i++) {
        var piece = pieces.get(i);
        if (s <= piece.end()) {
          return piece.sample(s);
        }
      }
      return pieces.isEmpty()
          ? new Sample(origin, Translation2d.kZero, 0)
          : pieces.get(pieces.size() - 1).sample(length);
    }

    /** Zero-allocation sample filling {@code out = [x, y, tx, ty, curvature]}. */
    public void sampleInto(double s, double[] out) {
      for (int i = 0; i < pieces.size(); i++) {
        var piece = pieces.get(i);
        if (s <= piece.end()) {
          piece.sampleInto(s, out);
          return;
        }
      }
      if (pieces.isEmpty()) {
        out[0] = origin.getX();
        out[1] = origin.getY();
        out[2] = 0;
        out[3] = 0;
        out[4] = 0;
        return;
      }
      pieces.get(pieces.size() - 1).sampleInto(length, out);
    }

    public Projection project(Translation2d position, double lower, double upper) {
      double px = position.getX();
      double py = position.getY();
      double bestProgress = lower;
      double bestDistance = Double.POSITIVE_INFINITY;
      for (int i = 0; i < pieces.size(); i++) {
        var piece = pieces.get(i);
        double from = Math.max(piece.start(), lower);
        double to = Math.min(piece.end(), upper);
        if (from > to) {
          continue;
        }
        double progress = piece.project(px, py, from, to);
        double distance = piece.distanceToSample(px, py, progress);
        if (distance < bestDistance - EPSILON) {
          bestProgress = progress;
          bestDistance = distance;
        }
      }
      var closest = sample(bestProgress);
      double cx = closest.position().getX();
      double cy = closest.position().getY();
      double tx = closest.tangent().getX();
      double ty = closest.tangent().getY();
      double crossTrack = (px - cx) * -ty + (py - cy) * tx;
      return new Projection(bestProgress, closest, crossTrack, Math.hypot(px - cx, py - cy));
    }
  }

  /**
   * A line ({@code curvature == 0}), an arc, or an Euler spiral ({@code sharpness != 0}, curvature
   * changing linearly with distance). {@code curvature} is the curvature at {@code entry}.
   */
  public record Piece(
      double start,
      double length,
      Translation2d entry,
      Translation2d direction,
      double curvature,
      double sharpness) {
    /** A line or an arc. */
    public Piece(
        double start,
        double length,
        Translation2d entry,
        Translation2d direction,
        double curvature) {
      this(start, length, entry, direction, curvature, 0);
    }

    public double end() {
      return start + length;
    }

    public double curvatureAt(double s) {
      return curvature + sharpness * MathUtil.clamp(s - start, 0, length);
    }

    public Sample sample(double s) {
      double local = MathUtil.clamp(s - start, 0, length);
      if (sharpness != 0) {
        var out = new double[5];
        spiralInto(local, out);
        return new Sample(
            new Translation2d(out[0], out[1]), new Translation2d(out[2], out[3]), out[4]);
      }
      if (curvature == 0) {
        return new Sample(entry.plus(direction.times(local)), direction, 0);
      }
      double angle = curvature * local;
      var center = entry.plus(left(direction).div(curvature));
      var tangent = direction.rotateBy(Rotation2d.fromRadians(angle));
      return new Sample(center.minus(left(tangent).div(curvature)), tangent, curvature);
    }

    /** Zero-allocation sample filling {@code out = [x, y, tx, ty, curvature]}. */
    public void sampleInto(double s, double[] out) {
      double local = MathUtil.clamp(s - start, 0, length);
      if (sharpness != 0) {
        spiralInto(local, out);
        return;
      }
      double dx = direction.getX();
      double dy = direction.getY();
      if (curvature == 0) {
        out[0] = entry.getX() + dx * local;
        out[1] = entry.getY() + dy * local;
        out[2] = dx;
        out[3] = dy;
        out[4] = 0;
        return;
      }
      double angle = curvature * local;
      double cos = Math.cos(angle);
      double sin = Math.sin(angle);
      double tx = dx * cos - dy * sin;
      double ty = dx * sin + dy * cos;
      double cx = entry.getX() - dy / curvature;
      double cy = entry.getY() + dx / curvature;
      out[0] = cx + ty / curvature;
      out[1] = cy - tx / curvature;
      out[2] = tx;
      out[3] = ty;
      out[4] = curvature;
    }

    public double project(Translation2d point, double lower, double upper) {
      return project(point.getX(), point.getY(), lower, upper);
    }

    /** Point projection onto this piece within {@code [lower, upper]}. */
    public double project(double px, double py, double lower, double upper) {
      if (sharpness != 0) {
        return projectSpiral(px, py, lower, upper);
      }
      double dx = direction.getX();
      double dy = direction.getY();
      if (curvature == 0) {
        double localDot = (px - entry.getX()) * dx + (py - entry.getY()) * dy;
        return MathUtil.clamp(start + localDot, lower, upper);
      }
      double cx = entry.getX() - dy / curvature;
      double cy = entry.getY() + dx / curvature;
      double rx = px - cx;
      double ry = py - cy;
      double mid = (lower + upper) * 0.5;
      double midLocal = MathUtil.clamp(mid - start, 0, length);
      double midAngle = curvature * midLocal;
      double midCos = Math.cos(midAngle);
      double midSin = Math.sin(midAngle);
      double mtx = dx * midCos - dy * midSin;
      double mty = dx * midSin + dy * midCos;
      double mx = mty / curvature;
      double my = -mtx / curvature;
      double offset = MathUtil.angleModulus(Math.atan2(ry, rx) - Math.atan2(my, mx));
      double candidate = mid + offset / curvature;
      if (Math.hypot(rx, ry) > 1e-6 && candidate >= lower && candidate <= upper) {
        return candidate;
      }
      return distanceToSample(px, py, lower) <= distanceToSample(px, py, upper) ? lower : upper;
    }

    private double distanceToSample(double px, double py, double s) {
      double local = MathUtil.clamp(s - start, 0, length);
      if (sharpness != 0) {
        var out = new double[5];
        spiralInto(local, out);
        return Math.hypot(px - out[0], py - out[1]);
      }
      double dx = direction.getX();
      double dy = direction.getY();
      double sx;
      double sy;
      if (curvature == 0) {
        sx = entry.getX() + dx * local;
        sy = entry.getY() + dy * local;
      } else {
        double angle = curvature * local;
        double cos = Math.cos(angle);
        double sin = Math.sin(angle);
        double tx = dx * cos - dy * sin;
        double ty = dx * sin + dy * cos;
        double cx = entry.getX() - dy / curvature;
        double cy = entry.getY() + dx / curvature;
        sx = cx + ty / curvature;
        sy = cy - tx / curvature;
      }
      return Math.hypot(px - sx, py - sy);
    }

    /**
     * Spiral pose {@code local} meters in: the turn is {@code curvature * u + sharpness * u² / 2},
     * and the position is the integral of the tangent (Gauss-Legendre; exact to rounding for the at
     * most quarter-turn spirals the builder makes).
     */
    private void spiralInto(double local, double[] out) {
      double dx = direction.getX();
      double dy = direction.getY();
      double half = 0.5 * local;
      double along = 0;
      double across = 0;
      for (int i = 0; i < GAUSS_NODES.length; i++) {
        double u = half * (1 + GAUSS_NODES[i]);
        double turn = u * (curvature + 0.5 * sharpness * u);
        along += GAUSS_WEIGHTS[i] * Math.cos(turn);
        across += GAUSS_WEIGHTS[i] * Math.sin(turn);
      }
      along *= half;
      across *= half;
      double turn = local * (curvature + 0.5 * sharpness * local);
      double cos = Math.cos(turn);
      double sin = Math.sin(turn);
      out[0] = entry.getX() + dx * along - dy * across;
      out[1] = entry.getY() + dy * along + dx * across;
      out[2] = dx * cos - dy * sin;
      out[3] = dx * sin + dy * cos;
      out[4] = curvature + sharpness * local;
    }

    /** Closest spiral point: the best of a coarse scan, refined by Newton on (p - c)·t = 0. */
    private double projectSpiral(double px, double py, double lower, double upper) {
      var out = new double[5];
      double best = lower;
      double bestDistance = Double.POSITIVE_INFINITY;
      for (int i = 0; i <= SPIRAL_SCAN; i++) {
        double s = lower + (upper - lower) * i / SPIRAL_SCAN;
        spiralInto(s - start, out);
        double distance = Math.hypot(px - out[0], py - out[1]);
        if (distance < bestDistance) {
          best = s;
          bestDistance = distance;
        }
      }
      double s = best;
      for (int iteration = 0; iteration < 8; iteration++) {
        spiralInto(s - start, out);
        double ex = px - out[0];
        double ey = py - out[1];
        double slope = -1 + out[4] * (-ex * out[3] + ey * out[2]);
        if (slope > -1e-6) {
          break;
        }
        double next = MathUtil.clamp(s - (ex * out[2] + ey * out[3]) / slope, lower, upper);
        if (Math.abs(next - s) < 1e-12) {
          break;
        }
        s = next;
      }
      spiralInto(s - start, out);
      return Math.hypot(px - out[0], py - out[1]) <= bestDistance ? s : best;
    }
  }

  public record Projection(double progress, Sample sample, double crossTrack, double distance) {}

  public record Sample(Translation2d position, Translation2d tangent, double curvature) {
    public Translation2d normal() {
      return left(tangent);
    }
  }

  private static final double EPSILON = 1e-9;
  private static final int SPIRAL_SCAN = 8;
  private static final double[] GAUSS_NODES = {
    -0.9602898564975363,
    -0.7966664774136267,
    -0.5255324099163290,
    -0.1834346424956498,
    0.1834346424956498,
    0.5255324099163290,
    0.7966664774136267,
    0.9602898564975363
  };
  private static final double[] GAUSS_WEIGHTS = {
    0.1012285362903763,
    0.2223810344533745,
    0.3137066458778873,
    0.3626837833783620,
    0.3626837833783620,
    0.3137066458778873,
    0.2223810344533745,
    0.1012285362903763
  };

  /**
   * How much of a corner its two spirals turn; the circular arc between them turns the rest. The
   * spirals ramp curvature up from and back down to the straight legs, so the robot's sideways
   * acceleration never has to jump: a drive with response lag can't make a jump, so on a plain
   * circular fillet it always comes out of the corner off the line. Half keeps the peak curvature,
   * and so the corner speed, close to a circular fillet's.
   */
  private static final double SPIRAL_SHARE = 0.5;

  public static Path build(Translation2d origin, List<Goal> goals, double braking) {
    return build(origin, goals, braking, null);
  }

  public static Path build(
      Translation2d origin, List<Goal> goals, double braking, FieldClearance clearance) {
    int count = goals.size();
    var points = new Translation2d[count + 1];
    var directions = new Translation2d[count];
    var lengths = new double[count];
    var turns = new double[count];
    var tangents = new double[count];
    var fillets = new double[count][];
    var scale = new double[count];
    var warnings = new ArrayList<String>();
    points[0] = origin;
    for (int i = 0; i < count; i++) {
      points[i + 1] = goals.get(i).pose().getTranslation();
      var leg = points[i + 1].minus(points[i]);
      lengths[i] = leg.getNorm();
      directions[i] = lengths[i] > EPSILON ? leg.div(lengths[i]) : Translation2d.kZero;
    }
    for (int i = 0; i < count - 1; i++) {
      var goal = goals.get(i);
      checkArgument(lengths[i + 1] > EPSILON, "Duplicate waypoint at goal-%s", i);
      if (lengths[i] <= EPSILON) {
        continue;
      }
      double turn = directions[i + 1].getAngle().minus(directions[i].getAngle()).getRadians();
      double magnitude = Math.abs(turn);
      if (magnitude <= EPSILON) {
        continue;
      }
      checkArgument(
          Math.PI - magnitude > EPSILON && goal.withinMeters() != 0,
          "Corner requires a stop at goal-%s",
          i);
      if (magnitude >= 3 * Math.PI / 4) {
        warnings.add("NEAR_REVERSAL_CORNER goal-" + i);
      }
      double deviation = Math.max(0.5 * goal.withinMeters(), goal.withinMeters() - 0.05);
      fillets[i] = unitFillet(magnitude);
      tangents[i] =
          Math.min(
              deviation * fillets[i][0] / fillets[i][1],
              0.85 * Math.min(lengths[i], lengths[i + 1]));
      turns[i] = turn;
    }
    if (clearance != null) {
      for (int i = 0; i < count - 1; i++) {
        if (turns[i] == 0) {
          continue;
        }
        var bisectorVec = directions[i + 1].minus(directions[i]);
        double bNorm = bisectorVec.getNorm();
        if (bNorm <= EPSILON) {
          continue;
        }
        var bisector = bisectorVec.div(bNorm);
        var goal = goals.get(i);
        double cosH;
        double sinH;
        if (goal.heading() != null
            && goal.heading().target() instanceof HeadingPlan.Target.Fixed fixed) {
          cosH = fixed.angle().getCos();
          sinH = fixed.angle().getSin();
        } else {
          var avgDir = directions[i].plus(directions[i + 1]);
          double avgNorm = avgDir.getNorm();
          cosH = avgNorm > EPSILON ? avgDir.getX() / avgNorm : directions[i].getX();
          sinH = avgNorm > EPSILON ? avgDir.getY() / avgNorm : directions[i].getY();
        }
        double deviationPerTangent = fillets[i][1] / fillets[i][0];
        double tOrig = tangents[i];
        var filletMid = points[i + 1].plus(bisector.times(tOrig * deviationPerTangent));
        double midClearance = clearance.clearance(filletMid.getX(), filletMid.getY(), cosH, sinH);
        double vertexClearance =
            clearance.clearance(points[i + 1].getX(), points[i + 1].getY(), cosH, sinH);
        if (midClearance < clearance.margin()
            && vertexClearance > midClearance + 1e-3
            && tOrig > 0.02) {
          double lo = 0.02;
          double hi = tOrig;
          for (int iter = 0; iter < 6; iter++) {
            double mid = 0.5 * (lo + hi);
            var probe = points[i + 1].plus(bisector.times(mid * deviationPerTangent));
            if (clearance.clearance(probe.getX(), probe.getY(), cosH, sinH) >= clearance.margin()) {
              lo = mid;
            } else {
              hi = mid;
            }
          }
          if (lo < tOrig - 1e-4) {
            tangents[i] = lo;
            warnings.add("CORNER_FILLET_CLAMPED goal-" + i);
          }
        }
      }
    }
    for (int i = 0; i < count; i++) {
      double used = tangents[i] + (i == 0 ? 0 : tangents[i - 1]);
      scale[i] = used > 0.95 * lengths[i] ? 0.95 * lengths[i] / used : 1;
    }
    for (int i = 0; i < count - 1; i++) {
      tangents[i] *= Math.min(scale[i], scale[i + 1]);
    }
    var pieces = new ArrayList<Piece>();
    var anchors = new ArrayList<Double>();
    double progress = 0;
    Translation2d entry = origin;
    for (int i = 0; i < count; i++) {
      double lineLength = lengths[i] - tangents[i] - (i == 0 ? 0 : tangents[i - 1]);
      if (lineLength > EPSILON) {
        pieces.add(new Piece(progress, lineLength, entry, directions[i], 0));
        progress += lineLength;
      }
      entry = points[i + 1];
      if (turns[i] == 0) {
        anchors.add(progress);
      } else {
        double size = tangents[i] / fillets[i][0];
        checkArgument(size > EPSILON, "Unresolved fillet at goal-%s", i);
        double peak = Math.copySign(1 / size, turns[i]);
        double spiralLength = fillets[i][2] * size;
        double arcLength = fillets[i][3] * size;
        var entering =
            new Piece(
                progress,
                spiralLength,
                entry.minus(directions[i].times(tangents[i])),
                directions[i],
                0,
                peak / spiralLength);
        var arcStart = entering.sample(entering.end());
        var arc =
            new Piece(entering.end(), arcLength, arcStart.position(), arcStart.tangent(), peak);
        var arcEnd = arc.sample(arc.end());
        var leaving =
            new Piece(
                arc.end(),
                spiralLength,
                arcEnd.position(),
                arcEnd.tangent(),
                peak,
                -peak / spiralLength);
        pieces.add(entering);
        pieces.add(arc);
        pieces.add(leaving);
        anchors.add(arc.start() + arcLength / 2);
        progress = leaving.end();
        entry = entry.plus(directions[i + 1].times(tangents[i]));
      }
    }
    var terminal = goals.get(count - 1);
    if (terminal.passType() == Goal.PassType.FINISH_THROUGH) {
      Translation2d finishDir =
          lengths[count - 1] > EPSILON
              ? directions[count - 1]
              : (count >= 2 && lengths[count - 2] > EPSILON
                  ? directions[count - 2]
                  : new Translation2d(
                      terminal.pose().getRotation().getCos(),
                      terminal.pose().getRotation().getSin()));
      checkArgument(
          finishDir.getNorm() > EPSILON && braking > 0,
          "finishThrough requires a direction and braking capacity");
      double desired =
          Math.max(1.5, 1.15 * terminal.passSpeed() * terminal.passSpeed() / (2 * braking));
      double overrun = Math.min(desired, terminal.maxOverrunMeters());
      if (clearance != null) {
        double requiredClearance = Math.max(0.02, clearance.margin());
        HeadingPlan.Target.Fixed fixedHeading =
            terminal.heading() != null
                    && terminal.heading().target() instanceof HeadingPlan.Target.Fixed fixed
                ? fixed
                : null;
        double safe = 0.0;
        int steps = Math.max(1, (int) Math.ceil(overrun / 0.05));
        for (int s = 1; s <= steps; s++) {
          double step = s == steps ? overrun : s * 0.05;
          var probe = entry.plus(finishDir.times(step));
          double dist =
              fixedHeading != null
                  ? clearance.clearance(
                      probe.getX(),
                      probe.getY(),
                      fixedHeading.angle().getCos(),
                      fixedHeading.angle().getSin())
                  : clearance.minimumAngleClearance(probe.getX(), probe.getY());
          if (dist < requiredClearance) {
            break;
          }
          safe = step;
        }
        overrun = safe;
      }
      if (overrun < desired - 1e-6) {
        warnings.add("CRUISE_OVERRUN_LIMITED goal-" + (count - 1));
      }
      pieces.add(new Piece(progress, overrun, entry, finishDir, 0));
      progress += overrun;
    }
    return new Path(origin, pieces, anchors, progress, warnings);
  }

  private static Translation2d left(Translation2d direction) {
    return new Translation2d(-direction.getY(), direction.getX());
  }

  /**
   * Corner fillet at peak curvature 1 turning {@code turn} radians: {tangent length (corner point
   * to where the fillet starts), deviation (corner point to the fillet's middle), length of each
   * spiral, length of the arc}.
   */
  private static double[] unitFillet(double turn) {
    // A spiral reaching curvature 1 over length L turns L / 2.
    double spiral = SPIRAL_SHARE * turn;
    double arc = turn - spiral;
    var entering =
        new Piece(0, spiral, Translation2d.kZero, new Translation2d(1, 0), 0, 1 / spiral);
    var end = entering.sample(spiral);
    var middle = new Piece(0, arc / 2, end.position(), end.tangent(), 1).sample(arc / 2).position();
    double halfTurn = turn / 2;
    return new double[] {
      middle.getX() + middle.getY() * Math.tan(halfTurn),
      middle.getY() / Math.cos(halfTurn),
      spiral,
      arc
    };
  }

  private PathBuilder() {}
}
