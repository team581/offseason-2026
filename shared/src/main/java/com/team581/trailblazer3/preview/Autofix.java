package com.team581.trailblazer3.preview;

import static java.util.Comparator.comparingDouble;
import static java.util.Objects.requireNonNull;

import com.fasterxml.jackson.annotation.JsonIgnoreProperties;
import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.field.FieldClearance;
import com.team581.trailblazer3.preview.PreviewSchema.ClipEntry;
import com.team581.trailblazer3.preview.PreviewSchema.PointEntry;
import com.team581.trailblazer3.preview.PreviewSchema.PoseEntry;
import com.team581.trailblazer3.preview.PreviewSchema.PreviewResult;
import com.team581.trailblazer3.preview.PreviewSchema.SampledMathPose;
import com.team581.trailblazer3.preview.PreviewSchema.TrajectorySample;
import com.team581.trailblazer3.preview.PreviewSchema.WaypointEntry;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.util.ArrayList;
import java.util.Comparator;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.function.Function;
import java.util.regex.Matcher;
import java.util.regex.Pattern;
import org.jspecify.annotations.Nullable;

/**
 * Edits to an auto's source that remove one planned clip. Every candidate is checked by running the
 * edited auto: it is only offered if the clip is gone, no other clip appeared, and no heading
 * tolerance is newly missed. Nothing here writes to a file; the editor applies an edit only when
 * the author picks it.
 */
public final class Autofix {
  /**
   * A checked fix.
   *
   * @param code the builder call(s) added or changed, as the author would type them
   * @param applicable whether the editor may apply {@code edit}; if not, {@code reason} says why
   *     and the author copies {@code code} instead
   * @param deltaSeconds change in the whole auto's time
   * @param note what the author should know before picking it, such as how far off the heading
   *     check the edit adds is in simulation; null when there is nothing to add
   * @param path the edited segment's planned path, for drawing over the field
   * @param robot where the simulated robot is with this fix when it passes the old first contact,
   *     so a fix that only changes heading still shows up on the field; null if the segment has no
   *     samples
   */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record Candidate(
      String id,
      String kind,
      String title,
      String code,
      Edit edit,
      boolean applicable,
      @Nullable String reason,
      double deltaSeconds,
      @Nullable String note,
      List<PointEntry> path,
      @Nullable PoseEntry robot) {}

  /**
   * A text replacement: lines are 1-based, columns 0-based, end exclusive. Insertions have equal
   * start and end.
   */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record Edit(int line, int column, int endLine, int endColumn, String text) {}

  /** A waypoint call in the source: offsets into the text, end just past its closing paren. */
  private record Call(int start, int end) {}

  /**
   * @param addsCheck whether the edit adds a heading check at the clip's goal index: a
   *     reach-heading distance, or a new point with a heading inserted before the goal
   */
  private record Draft(String kind, String title, String code, Edit edit, boolean addsCheck) {}

  /** Most edited autos run per request, so a fix shows up in a few seconds. */
  private static final int MAX_RUNS = 10;

  private static final int MAX_CANDIDATES = 3;

  private static final Pattern WAYPOINT_CALL =
      Pattern.compile("\\.(?:through|stopAt|finishThrough|waitAt)\\s*\\(");

  private static final Pattern CHAIN_END = Pattern.compile("\\.build\\s*\\(|;");

  /** {@code source} with {@code edit} applied. */
  public static String apply(String source, Edit edit) {
    int start = offset(source, edit.line(), edit.column());
    int end = offset(source, edit.endLine(), edit.endColumn());
    return source.substring(0, start) + edit.text() + source.substring(end);
  }

  private static String blankCommentsAndStrings(String source) {
    return Pattern.compile(
            "//[^\\r\\n]*|/\\*[\\s\\S]*?\\*/|\"(?:\\\\.|[^\"\\\\])*\"|'(?:\\\\.|[^'\\\\])*'")
        .matcher(source)
        .replaceAll(match -> Matcher.quoteReplacement(match.group().replaceAll("[^\\r\\n]", " ")));
  }

  private static Map<String, Integer> clipCounts(PreviewResult result, String kind) {
    var counts = new HashMap<String, Integer>();
    for (var clip : result.clips()) {
      if (clip.kind().equals(kind)) {
        counts.merge(key(clip), 1, Integer::sum);
      }
    }
    return counts;
  }

  private static String directionCall(String turnDirection) {
    return switch (turnDirection) {
      case "CW" -> ".clockwise()";
      case "CCW" -> ".counterClockwise()";
      default -> "";
    };
  }

  private static List<String> errorCodes(PreviewResult result) {
    return result.diagnostics().stream()
        .filter(d -> d.severity().equals("ERROR"))
        .map(PreviewSchema.DiagnosticEntry::code)
        .filter(code -> !code.equals("PATH_CLIP") && !code.equals("KEEPOUT_VIOLATION"))
        .distinct()
        .toList();
  }

  private static String key(ClipEntry clip) {
    return clip.segmentId() + "|" + clip.obstacleId();
  }

  private static long misses(PreviewResult result) {
    return result.headingArrivals().stream().filter(a -> !a.withinTolerance()).count();
  }

  private static String number(double value) {
    double rounded = Math.round(value * 100) / 100.0;
    if (rounded == Math.rint(rounded)) {
      return String.format(Locale.ROOT, "%.1f", rounded);
    }
    return String.format(Locale.ROOT, "%.2f", rounded).replaceAll("0$", "");
  }

  private static int offset(String source, int line, int column) {
    int at = 0;
    for (int l = 1; l < line; l++) {
      at = source.indexOf('\n', at) + 1;
    }
    return at + column;
  }

  static ClipEntry matchClip(PreviewResult base, ClipEntry wanted) {
    return base.clips().stream()
        .filter(clip -> clip.kind().equals("PLANNED"))
        .filter(clip -> clip.segmentId().equals(wanted.segmentId()))
        .filter(clip -> clip.obstacleId().equals(wanted.obstacleId()))
        .min(
            comparingDouble(clip ->
                Math.hypot(
                    clip.firstContact().x() - wanted.firstContact().x(),
                    clip.firstContact().y() - wanted.firstContact().y())))
        .orElse(null);
  }

  private final PreviewResult base;

  private final ClipEntry clip;

  private final String source;

  private final String code;

  private final Alliance alliance;

  private final FieldClearance clearance;

  private final List<WaypointEntry> waypoints;

  private final List<SampledMathPose> samples;

  private final double segmentStart;

  private final List<Call> calls;

  /**
   * @param base the whole auto, previewed from {@code source}
   * @param clip the planned clip to remove, from {@code base}
   */
  Autofix(
      PreviewResult base,
      ClipEntry clip,
      String source,
      Alliance alliance,
      FieldClearance clearance) {
    this.base = requireNonNull(base);
    this.clip = requireNonNull(clip);
    this.source = requireNonNull(source);
    this.alliance = alliance;
    this.clearance = clearance;
    code = blankCommentsAndStrings(source);
    waypoints =
        base.waypoints().stream().filter(w -> w.segmentId().equals(clip.segmentId())).toList();
    samples =
        base.mathPath().sampledPoses().stream()
            .filter(p -> p.segmentId().equals(clip.segmentId()))
            .toList();
    segmentStart = samples.isEmpty() ? 0 : samples.get(0).s();
    var found = new ArrayList<Call>();
    Matcher matcher = WAYPOINT_CALL.matcher(code);
    while (matcher.find()) {
      int depth = 1;
      for (int i = matcher.end(); i < code.length(); i++) {
        char ch = code.charAt(i);
        if (ch == '(') {
          depth++;
        } else if (ch == ')' && --depth == 0) {
          found.add(new Call(matcher.start(), i + 1));
          break;
        }
      }
    }
    calls = List.copyOf(found);
  }

  private double anchorProgress(WaypointEntry goal) {
    // The planned path passes closest to a goal at its anchor.
    double best = Double.POSITIVE_INFINITY;
    double at = 0;
    for (var sample : samples) {
      double d = Math.hypot(sample.x() - goal.x(), sample.y() - goal.y());
      if (d < best) {
        best = d;
        at = sample.s() - segmentStart;
      }
    }
    return at;
  }

  private String apply(Edit edit) {
    return apply(source, edit);
  }

  private @Nullable Call callFor(WaypointEntry goal) {
    var line = goal.sourceLine();
    if (line == null) {
      return null;
    }
    Call match = null;
    for (var call : calls) {
      if (lineOf(call.start()) == line) {
        if (match != null) {
          return null;
        }
        match = call;
      }
    }
    return match;
  }

  // ----- Source edits -----

  private Candidate candidate(Draft draft, PreviewResult result, int index) {
    var path =
        result.mathPath().sampledPoses().stream()
            .filter(p -> p.segmentId().equals(clip.segmentId()))
            .map(p -> new PointEntry(p.x(), p.y()))
            .toList();
    String reason = whyNotApplicable();
    return new Candidate(
        "fix-" + index,
        draft.kind(),
        draft.title(),
        draft.code(),
        draft.edit(),
        reason == null,
        reason,
        PreviewSchema.round6(result.totalDurationSeconds() - base.totalDurationSeconds()),
        note(draft, result),
        path,
        robotAtContact(result));
  }

  private int closingParen(int from) {
    int depth = 1;
    for (int i = from; i < code.length(); i++) {
      char ch = code.charAt(i);
      if (ch == '(') {
        depth++;
      } else if (ch == ')' && --depth == 0) {
        return i;
      }
    }
    return -1;
  }

  /** Groups of drafts to try in order; the first that works in each group is kept. */
  private List<List<Draft>> drafts() {
    var groups = new ArrayList<List<Draft>>();
    Integer goalIndex = clip.goalIndex();
    if (goalIndex == null || goalIndex < 0 || goalIndex >= waypoints.size()) {
      return groups;
    }
    var goal = waypoints.get(goalIndex);
    if ("TURN".equals(clip.cause())) {
      groups.add(reachHeadingEarlier(goal));
      groups.add(finishTurnAtNewPoint(goal));
      groups.add(turnTheOtherWay(goal));
    } else {
      groups.add(pointOffTheObstacle(goal));
      for (int corner = goalIndex - 1; corner <= goalIndex; corner++) {
        if (corner >= 0 && corner < waypoints.size() - 1) {
          groups.add(tighterCorner(waypoints.get(corner)));
        }
      }
    }
    groups.removeIf(List::isEmpty);
    return groups;
  }

  private List<Draft> finishTurnAtNewPoint(WaypointEntry goal) {
    var drafts = new ArrayList<Draft>();
    if (goal.targetHeadingDegrees() == null) {
      return drafts;
    }
    var call = callFor(goal);
    if (call == null) {
      return drafts;
    }
    double contact = local(clip.startProgressMeters());
    for (double back : new double[] {0.3, 0.8, 1.3}) {
      double at = contact - back;
      if (at < 0.3) {
        break;
      }
      var sample = sampleAt(at);
      var blue =
          toBlue(
              new Pose2d(
                  sample.x(), sample.y(), Rotation2d.fromDegrees(goal.targetHeadingDegrees())));
      var calls =
          ".through(%s, %s).face(%s)%s"
              .formatted(
                  number(blue.getX()),
                  number(blue.getY()),
                  number(blue.getRotation().getDegrees()),
                  directionCall(goal.turnDirection()));
      drafts.add(
          new Draft(
              "FINISH_TURN_AT_POINT",
              "Finish the turn at a new point %s m before contact".formatted(number(back)),
              calls,
              insertBefore(call, calls),
              true));
    }
    return drafts;
  }

  /**
   * Whether {@code result} removes the clip without making anything else worse: no new planned or
   * simulated clip, no new error, and no tolerance check missed that the auto already had. A
   * heading check the edit itself adds may miss; the candidate then says by how much.
   */
  private boolean fixes(PreviewResult result, boolean addsCheck) {
    for (var kind : ImmutableList.of("PLANNED", "SIMULATED")) {
      var allowed = clipCounts(base, kind);
      if (kind.equals("PLANNED")) {
        allowed.merge(key(clip), -1, Integer::sum);
      }
      for (var entry : clipCounts(result, kind).entrySet()) {
        if (entry.getValue() > allowed.getOrDefault(entry.getKey(), 0)) {
          return false;
        }
      }
    }
    long misses =
        result.headingArrivals().stream()
            .filter(a -> !a.withinTolerance())
            .filter(a -> !(addsCheck && isAddedCheck(a)))
            .count();
    if (misses > misses(base)) {
      return false;
    }
    var baseErrors = errorCodes(base);
    return errorCodes(result).stream().allMatch(baseErrors::contains);
  }

  /** After the call: on its own line when the call starts its line, else inline. */
  private Edit insertAfter(Call call, String text) {
    int lineStart = lineStart(call.start());
    if (code.substring(lineStart, call.start()).isBlank()) {
      String indent = source.substring(lineStart, call.start());
      return replace(call.end(), call.end(), newline() + indent + text);
    }
    return replace(call.end(), call.end(), text);
  }

  /** Before the call: on its own line when the call starts its line, else inline. */
  private Edit insertBefore(Call call, String text) {
    int lineStart = lineStart(call.start());
    if (code.substring(lineStart, call.start()).isBlank()) {
      String indent = source.substring(lineStart, call.start());
      return replace(lineStart, lineStart, indent + text + newline());
    }
    return replace(call.start(), call.start(), text);
  }

  private boolean isAddedCheck(PreviewSchema.HeadingArrivalEntry arrival) {
    return arrival.segmentId().equals(clip.segmentId())
        && Integer.valueOf(arrival.goalIndex()).equals(clip.goalIndex());
  }

  private int lineOf(int offset) {
    int line = 1;
    for (int i = 0; i < offset; i++) {
      if (source.charAt(i) == '\n') {
        line++;
      }
    }
    return line;
  }

  private int lineStart(int offset) {
    return source.lastIndexOf('\n', offset - 1) + 1;
  }

  private double local(@Nullable Double cumulative) {
    return (cumulative == null ? 0 : cumulative) - segmentStart;
  }

  /** Where the chain of modifiers after {@code call} ends: the next point, build, or semicolon. */
  private int modifiersEnd(Call call) {
    int end = code.length();
    for (var other : calls) {
      if (other.start() >= call.end()) {
        end = Math.min(end, other.start());
        break;
      }
    }
    var chainEnd = CHAIN_END.matcher(code);
    if (chainEnd.find(call.end())) {
      end = Math.min(end, chainEnd.start());
    }
    return end;
  }

  private String newline() {
    return source.contains("\r\n") ? "\r\n" : "\n";
  }

  private @Nullable String note(Draft draft, PreviewResult result) {
    if (!draft.addsCheck()) {
      return null;
    }
    return result.headingArrivals().stream()
        .filter(a -> !a.withinTolerance() && isAddedCheck(a))
        .findFirst()
        .map(a ->
            "In simulation the robot is %s° off the heading there, more than its tolerance."
                .formatted(number(Math.abs(a.errorDegrees()))))
        .orElse(null);
  }

  private ImmutableList<Draft> pointOffTheObstacle(WaypointEntry goal) {
    var call = callFor(goal);
    if (call == null || samples.size() < 2) {
      return ImmutableList.of();
    }
    double middle = (local(clip.startProgressMeters()) + local(clip.endProgressMeters())) / 2.0;
    var at = sampleAt(middle);
    var ahead = sampleAt(middle + 0.05);
    var behind = sampleAt(middle - 0.05);
    double tx = ahead.x() - behind.x();
    double ty = ahead.y() - behind.y();
    double norm = Math.hypot(tx, ty);
    if (norm < 1e-6) {
      return ImmutableList.of();
    }
    double nx = -ty / norm;
    double ny = tx / norm;
    record Option(double x, double y, double clearance) {}
    var options = new ArrayList<Option>();
    double heading = at.headingRadians();
    for (int side : new int[] {1, -1}) {
      for (double extra : new double[] {0.05, 0.3}) {
        double offset = Math.min(1.5, clip.depthMeters() + clearance.margin() + extra);
        double x = at.x() + side * offset * nx;
        double y = at.y() + side * offset * ny;
        options.add(
            new Option(x, y, clearance.clearance(x, y, Math.cos(heading), Math.sin(heading))));
      }
    }
    options.sort(comparingDouble(Option::clearance).reversed());
    var drafts = new ArrayList<Draft>();
    for (var option : options.subList(0, 3)) {
      var blue = toBlue(new Pose2d(option.x(), option.y(), Rotation2d.kZero));
      var text = ".through(%s, %s)".formatted(number(blue.getX()), number(blue.getY()));
      drafts.add(
          new Draft(
              "POINT_OFF_OBSTACLE",
              "Go around %s through a new point".formatted(clip.obstacleLabel()),
              text,
              insertBefore(call, text),
              false));
    }
    return ImmutableList.copyOf(drafts);
  }

  // ----- Geometry -----

  private List<Draft> reachHeadingEarlier(WaypointEntry goal) {
    var drafts = new ArrayList<Draft>();
    double anchor = anchorProgress(goal);
    for (double meters : new double[] {0.5, 1.0, 1.5, 2.0, 2.5, 3.0}) {
      if (meters > anchor - 0.3) {
        break;
      }
      var call = "reachHeadingBefore(%s)".formatted(number(meters));
      var edit = setModifier(goal, "reachHeadingBefore", call);
      if (edit != null) {
        drafts.add(
            new Draft(
                "FINISH_TURN_EARLIER",
                "Finish the turn %s m sooner".formatted(number(meters)),
                "." + call,
                edit,
                true));
      }
    }
    return drafts;
  }

  private Edit replace(int start, int end, String text) {
    return new Edit(
        lineOf(start), start - lineStart(start), lineOf(end), end - lineStart(end), text);
  }

  /** The candidate's simulated pose in the clipped segment nearest the old first contact. */
  private @Nullable PoseEntry robotAtContact(PreviewResult result) {
    TrajectorySample best = null;
    double bestDistance = Double.POSITIVE_INFINITY;
    for (var sample : result.trajectory()) {
      if (!sample.segmentId().equals(clip.segmentId())) {
        continue;
      }
      double d =
          Math.hypot(sample.x() - clip.firstContact().x(), sample.y() - clip.firstContact().y());
      if (d < bestDistance) {
        bestDistance = d;
        best = sample;
      }
    }
    if (best == null) {
      return null;
    }
    return new PoseEntry(best.x(), best.y(), best.headingRadians(), best.headingDegrees());
  }

  private SampledMathPose sampleAt(double localProgress) {
    double last = samples.get(samples.size() - 1).s() - segmentStart;
    double s = segmentStart + MathUtil.clamp(localProgress, 0, last);
    SampledMathPose best = samples.get(0);
    for (var sample : samples) {
      if (Math.abs(sample.s() - s) < Math.abs(best.s() - s)) {
        best = sample;
      }
    }
    return best;
  }

  private @Nullable Edit setDirection(WaypointEntry goal, String call) {
    var goalCall = callFor(goal);
    if (goalCall == null) {
      return null;
    }
    var existing =
        Pattern.compile("\\.(?:clockwise|counterClockwise)\\s*\\(\\s*\\)")
            .matcher(code.substring(0, modifiersEnd(goalCall)));
    if (existing.find(goalCall.end())) {
      return replace(existing.start() + 1, existing.end(), call);
    }
    return insertAfter(goalCall, "." + call);
  }

  /** Replaces {@code .name(...)} after the goal's call, or adds {@code .call} right after it. */
  private @Nullable Edit setModifier(WaypointEntry goal, String name, String call) {
    var goalCall = callFor(goal);
    if (goalCall == null) {
      return null;
    }
    var existing =
        Pattern.compile("\\." + name + "\\s*\\(")
            .matcher(code.substring(0, modifiersEnd(goalCall)));
    if (existing.find(goalCall.end())) {
      int close = closingParen(existing.end());
      return close < 0 ? null : replace(existing.start() + 1, close + 1, call);
    }
    return insertAfter(goalCall, "." + call);
  }

  private ImmutableList<Draft> tighterCorner(WaypointEntry corner) {
    double within = corner.withinMeters();
    double anchor = anchorProgress(corner);
    double contact = local(clip.startProgressMeters());
    double end = local(clip.endProgressMeters());
    if (within <= 0.05 || end < anchor - 2 * within || contact > anchor + 2 * within) {
      return ImmutableList.of();
    }
    var drafts = new ArrayList<Draft>();
    for (double share : new double[] {0.5, 0.25}) {
      double value = Math.max(0.05, Math.round(within * share * 20) / 20.0);
      var call = "within(%s)".formatted(number(value));
      var edit = setModifier(corner, "within", call);
      if (edit != null) {
        drafts.add(
            new Draft(
                "TIGHTER_CORNER",
                "Keep closer to the corner (within %s m)".formatted(number(value)),
                "." + call,
                edit,
                false));
      }
    }
    return ImmutableList.copyOf(drafts);
  }

  private Pose2d toBlue(Pose2d pose) {
    return alliance == Alliance.Blue ? pose : PreviewRunner.FIELD_2026.flipPose(pose);
  }

  private List<Draft> turnTheOtherWay(WaypointEntry goal) {
    var drafts = new ArrayList<Draft>();
    for (var direction : ImmutableList.of("CW", "CCW")) {
      if (direction.equals(goal.turnDirection())) {
        continue;
      }
      var name = direction.equals("CW") ? "clockwise" : "counterClockwise";
      var edit = setDirection(goal, name + "()");
      if (edit != null) {
        drafts.add(
            new Draft(
                "TURN_OTHER_WAY",
                direction.equals("CW") ? "Turn clockwise" : "Turn counterclockwise",
                "." + name + "()",
                edit,
                false));
      }
    }
    return drafts;
  }

  /** Why the editor shouldn't apply the edit itself, or null if it may. */
  private @Nullable String whyNotApplicable() {
    Integer goalIndex = clip.goalIndex();
    if (goalIndex == null || goalIndex >= waypoints.size()) {
      return "The point isn't written in this file.";
    }
    var line = waypoints.get(goalIndex).sourceLine();
    if (line == null) {
      return "The point isn't written in this file.";
    }
    long segmentsUsingLine =
        base.waypoints().stream()
            .filter(w -> line.equals(w.sourceLine()))
            .map(WaypointEntry::segmentId)
            .distinct()
            .count();
    if (segmentsUsingLine > 1) {
      return "Other segments use this code too, so an edit here would change them as well.";
    }
    return null;
  }

  /** Checked candidates, fastest first. {@code run} previews edited source, or returns null. */
  List<Candidate> find(Function<String, @Nullable PreviewResult> run, Runnable checkCancelled) {
    var candidates = new ArrayList<Candidate>();
    int runs = 0;
    for (var group : drafts()) {
      for (var draft : group) {
        if (runs >= MAX_RUNS) {
          break;
        }
        checkCancelled.run();
        runs++;
        var result = run.apply(apply(draft.edit()));
        if (result != null && fixes(result, draft.addsCheck())) {
          candidates.add(candidate(draft, result, candidates.size()));
          break;
        }
      }
    }
    candidates.sort(
        Comparator.<Candidate, Boolean>comparing(c -> c.note() != null)
            .thenComparingDouble(Candidate::deltaSeconds));
    return List.copyOf(candidates.subList(0, Math.min(MAX_CANDIDATES, candidates.size())));
  }
}
