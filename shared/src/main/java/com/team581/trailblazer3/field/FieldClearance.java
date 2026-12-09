package com.team581.trailblazer3.field;

import static com.google.common.base.Preconditions.checkArgument;
import static java.util.Collections.reverse;
import static java.util.Objects.requireNonNull;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.util.ArrayList;
import java.util.List;
import java.util.Objects;

/** Convex hard keepouts, rectangular robot footprint, and optional clearance margin. */
public final class FieldClearance {
  private static List<String> defaultNames(int count) {
    var names = new ArrayList<String>(count);
    for (int k = 0; k < count; k++) {
      names.add("keepout-" + k);
    }
    return names;
  }

  private static boolean samePolygon(List<Translation2d> a, List<Translation2d> b) {
    if (a.size() != b.size()) {
      return false;
    }
    for (var vertex : a) {
      if (b.stream().noneMatch(other -> other.getDistance(vertex) < 1e-6)) {
        return false;
      }
    }
    return true;
  }

  private final FieldGeometry field;
  private final double halfLength;
  private final double halfWidth;
  private final double cornerRadius;
  private final double margin;

  private final List<List<Translation2d>> keepouts;
  private final List<String> names;
  private final double[][] polyX;
  private final double[][] polyY;
  private final double[][] edgeNx;

  private final double[][] edgeNy;

  private final double[][] edgeBoundary;

  public FieldClearance(
      FieldGeometry field,
      double halfLength,
      double halfWidth,
      double margin,
      List<List<Translation2d>> keepouts) {
    this(field, halfLength, halfWidth, margin, keepouts, defaultNames(keepouts.size()));
  }

  /**
   * Keepouts with names, such as {@code blue-climb-tower}. {@code names} lines up with {@code
   * keepouts}.
   */
  public FieldClearance(
      FieldGeometry field,
      double halfLength,
      double halfWidth,
      double margin,
      List<List<Translation2d>> keepouts,
      List<String> names) {
    this.field = requireNonNull(field);
    requireNonNull(keepouts);
    requireNonNull(names);
    checkArgument(names.size() == keepouts.size(), "One name per keepout");
    this.names = List.copyOf(names);
    checkArgument(
        Double.isFinite(halfLength)
            && halfLength > 0
            && Double.isFinite(halfWidth)
            && halfWidth > 0
            && Double.isFinite(margin)
            && margin >= 0,
        "Invalid footprint or margin");
    this.halfLength = halfLength;
    this.halfWidth = halfWidth;
    this.cornerRadius = Math.hypot(halfLength, halfWidth);
    this.margin = margin;
    this.keepouts = keepouts.stream().map(List::copyOf).toList();

    int polygonCount = this.keepouts.size();
    this.polyX = new double[polygonCount][];
    this.polyY = new double[polygonCount][];
    this.edgeNx = new double[polygonCount][];
    this.edgeNy = new double[polygonCount][];
    this.edgeBoundary = new double[polygonCount][];

    for (int k = 0; k < polygonCount; k++) {
      var polygon = this.keepouts.get(k);
      int n = polygon.size();
      checkArgument(
          n >= 3 && polygon.stream().allMatch(p -> Double.isFinite(p.getNorm())),
          "Invalid keepout polygon");
      double[] px = new double[n];
      double[] py = new double[n];
      double[] nx = new double[n];
      double[] ny = new double[n];
      double[] boundary = new double[n];
      for (int i = 0; i < n; i++) {
        var vertex = polygon.get(i);
        px[i] = vertex.getX();
        py[i] = vertex.getY();
      }
      for (int i = 0; i < n; i++) {
        int next = (i + 1) % n;
        double ax = px[i];
        double ay = py[i];
        double edgeX = px[next] - ax;
        double edgeY = py[next] - ay;
        double norm = Math.hypot(edgeX, edgeY);
        checkArgument(norm >= 1e-9, "Duplicate keepout vertices");
        for (int j = 0; j < n; j++) {
          double offX = px[j] - ax;
          double offY = py[j] - ay;
          checkArgument(
              edgeX * offY - edgeY * offX >= -1e-9, "Keepouts must be convex and counterclockwise");
        }
        double unitNx = edgeY / norm;
        double unitNy = -edgeX / norm;
        nx[i] = unitNx;
        ny[i] = unitNy;
        boundary[i] = ax * unitNx + ay * unitNy;
      }
      this.polyX[k] = px;
      this.polyY[k] = py;
      this.edgeNx[k] = nx;
      this.edgeNy[k] = ny;
      this.edgeBoundary[k] = boundary;
    }
  }

  /**
   * Zero-allocation signed clearance for pose {@code (x, y)} with unit heading {@code (cos, sin)}.
   */
  public double clearance(double x, double y, double cos, double sin) {
    double distance = wallClearance(x, y, cos, sin);
    for (int k = 0; k < polyX.length; k++) {
      double polyClearance = keepoutClearance(k, x, y, cos, sin);
      if (polyClearance < distance) {
        distance = polyClearance;
      }
    }
    return distance;
  }

  public double clearance(Pose2d pose) {
    var rot = pose.getRotation();
    return clearance(pose.getX(), pose.getY(), rot.getCos(), rot.getSin());
  }

  @Override
  public boolean equals(Object obj) {
    return this == obj
        || (obj instanceof FieldClearance other
            && Double.compare(halfLength, other.halfLength) == 0
            && Double.compare(halfWidth, other.halfWidth) == 0
            && Double.compare(margin, other.margin) == 0
            && field.equals(other.field)
            && keepouts.equals(other.keepouts)
            && names.equals(other.names));
  }

  public FieldGeometry field() {
    return field;
  }

  /** Returns a copy of this clearance flipped from the Blue origin to the given alliance. */
  public FieldClearance forAlliance(Alliance alliance) {
    if (alliance == Alliance.Blue) {
      return this;
    }
    var flipped = new ArrayList<List<Translation2d>>(keepouts.size());
    for (var polygon : keepouts) {
      var transformed = new ArrayList<Translation2d>(polygon.size());
      for (var vertex : polygon) {
        transformed.add(field.flipPoint(vertex));
      }
      if (field.symmetry() == FieldGeometry.Symmetry.MIRROR_X) {

        reverse(transformed);
      }
      flipped.add(transformed);
    }
    // Keepout k of the flipped field is keepout k flipped, so it keeps index k (and lines up with
    // the Blue path it came from). Its name is the one of the keepout at that place on the field.
    var flippedNames = new ArrayList<String>(names.size());
    for (int k = 0; k < flipped.size(); k++) {
      String name = names.get(k);
      for (int j = 0; j < keepouts.size(); j++) {
        if (samePolygon(flipped.get(k), keepouts.get(j))) {
          name = names.get(j);
          break;
        }
      }
      flippedNames.add(name);
    }
    return new FieldClearance(field, halfLength, halfWidth, margin, flipped, flippedNames);
  }

  public double halfLength() {
    return halfLength;
  }

  public double halfWidth() {
    return halfWidth;
  }

  @Override
  public int hashCode() {
    return Objects.hash(field, halfLength, halfWidth, margin, keepouts, names);
  }

  /** Signed clearance from keepout {@code index} alone, zero-allocation. */
  public double keepoutClearance(int index, double x, double y, double cos, double sin) {
    double[] px = polyX[index];
    double[] py = polyY[index];
    double minLocalX = Double.POSITIVE_INFINITY;
    double maxLocalX = Double.NEGATIVE_INFINITY;
    double minLocalY = Double.POSITIVE_INFINITY;
    double maxLocalY = Double.NEGATIVE_INFINITY;
    for (int v = 0; v < px.length; v++) {
      double dx = px[v] - x;
      double dy = py[v] - y;
      double localX = dx * cos + dy * sin;
      double localY = -dx * sin + dy * cos;
      minLocalX = Math.min(minLocalX, localX);
      maxLocalX = Math.max(maxLocalX, localX);
      minLocalY = Math.min(minLocalY, localY);
      maxLocalY = Math.max(maxLocalY, localY);
    }
    double sepRobotToPoly =
        Math.max(
            Math.max(minLocalX - halfLength, -maxLocalX - halfLength),
            Math.max(minLocalY - halfWidth, -maxLocalY - halfWidth));

    double[] nx = edgeNx[index];
    double[] ny = edgeNy[index];
    double[] boundary = edgeBoundary[index];
    double sepPolyToRobot = Double.NEGATIVE_INFINITY;
    for (int e = 0; e < nx.length; e++) {
      double enx = nx[e];
      double eny = ny[e];
      double centerProj = x * enx + y * eny;
      double support =
          halfLength * Math.abs(cos * enx + sin * eny)
              + halfWidth * Math.abs(-sin * enx + cos * eny);
      sepPolyToRobot = Math.max(sepPolyToRobot, (centerProj - support) - boundary[e]);
    }
    return Math.max(sepRobotToPoly, sepPolyToRobot);
  }

  public List<List<Translation2d>> keepouts() {
    return keepouts;
  }

  public double margin() {
    return margin;
  }

  /**
   * Zero-allocation conservative lower bound on signed clearance at {@code (x, y)} valid for every
   * robot heading angle.
   */
  public double minimumAngleClearance(double x, double y) {
    double distance =
        Math.min(
            Math.min(x - cornerRadius, field.lengthMeters() - (x + cornerRadius)),
            Math.min(y - cornerRadius, field.widthMeters() - (y + cornerRadius)));
    for (int k = 0; k < edgeNx.length; k++) {
      double[] nx = edgeNx[k];
      double[] ny = edgeNy[k];
      double[] boundary = edgeBoundary[k];
      double sepPoly = Double.NEGATIVE_INFINITY;
      for (int e = 0; e < nx.length; e++) {
        double edgeSep = (x * nx[e] + y * ny[e] - cornerRadius) - boundary[e];
        if (edgeSep > sepPoly) {
          sepPoly = edgeSep;
        }
      }
      if (sepPoly < distance) {
        distance = sepPoly;
      }
    }
    return distance;
  }

  /** The name of keepout {@code index}, such as {@code blue-climb-tower}. */
  public String name(int index) {
    return names.get(index);
  }

  public List<String> names() {
    return names;
  }

  @Override
  public String toString() {
    return "FieldClearance[field="
        + field
        + ", halfLength="
        + halfLength
        + ", halfWidth="
        + halfWidth
        + ", margin="
        + margin
        + ", keepouts="
        + keepouts
        + "]";
  }

  /** Signed clearance from the field perimeter alone, zero-allocation. */
  public double wallClearance(double x, double y, double cos, double sin) {
    double absCos = Math.abs(cos);
    double absSin = Math.abs(sin);
    double extentX = halfLength * absCos + halfWidth * absSin;
    double extentY = halfLength * absSin + halfWidth * absCos;
    return Math.min(
        Math.min(x - extentX, field.lengthMeters() - (x + extentX)),
        Math.min(y - extentY, field.widthMeters() - (y + extentY)));
  }
}
