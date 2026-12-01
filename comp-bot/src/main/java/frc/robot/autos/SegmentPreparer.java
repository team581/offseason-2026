package frc.robot.autos;

import static java.util.Objects.requireNonNull;

import com.team581.trailblazer3.model.AutoSegment;
import com.team581.trailblazer3.model.TickResult.RuntimeStatus;
import com.team581.trailblazer3.runtime.Trailblazer;
import com.team581.trailblazer3.runtime.Trailblazer.PreparedSegment;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.config.CompAutoField;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.Executor;
import org.jspecify.annotations.Nullable;

/**
 * Prepares Blue-authored segments off the main loop for one alliance: async preparation, start
 * acceptance, refresh from the current pose, and alliance mirroring. Shared by autonomous routines
 * and teleop features.
 */
public final class SegmentPreparer {
  public record Failed(String reason) implements Plan {}

  /** Outcome of a preparation. */
  public sealed interface Plan permits Failed, Ready {}

  /** A prepared segment plus its launch command from rest (zero unless launch preview is on). */
  public record Ready(PreparedSegment segment, ChassisSpeeds launch) implements Plan {}

  private record Planning(CompletableFuture<Plan> result, boolean live) {}

  private final Trailblazer trailblazer;
  private final Alliance alliance;
  private final Executor pathExecutor;
  private final @Nullable AutoSegment launchPreviewSegment;
  private final Map<AutoSegment, Planning> paths = new HashMap<>();

  public SegmentPreparer(Trailblazer trailblazer, Alliance alliance, Executor pathExecutor) {
    this(trailblazer, alliance, pathExecutor, null);
  }

  /**
   * @param launchPreviewSegment Blue segment whose preparation also previews the launch command
   */
  public SegmentPreparer(
      Trailblazer trailblazer,
      Alliance alliance,
      Executor pathExecutor,
      @Nullable AutoSegment launchPreviewSegment) {
    this.trailblazer = requireNonNull(trailblazer);
    this.alliance = requireNonNull(alliance);
    this.pathExecutor = requireNonNull(pathExecutor);
    this.launchPreviewSegment = launchPreviewSegment;
  }

  public Alliance alliance() {
    return alliance;
  }

  public void discard() {
    paths.values().forEach(path -> path.result().cancel(false));
  }

  /** Mirrors a Blue-authored pose for this preparer's alliance. */
  public Pose2d fieldPose(Pose2d bluePose) {
    return CompAutoField.pose(requireNonNull(bluePose), alliance);
  }

  /** Mirrors a Blue-authored segment for this preparer's alliance. */
  public AutoSegment fieldSegment(AutoSegment blueSegment) {
    return CompAutoField.segment(requireNonNull(blueSegment), alliance);
  }

  public boolean hasPending() {
    for (var planning : paths.values()) {
      if (!planning.result().isDone()) {
        return true;
      }
    }
    return false;
  }

  /** Returns the finished plan for {@code blueSegment}, or null if none or still running. */
  public @Nullable Plan poll(AutoSegment blueSegment) {
    var planning = paths.get(blueSegment);
    return planning == null ? null : planning.result().getNow(null);
  }

  /** Queues a chain of segments, each starting where the previous one ends. */
  public void queueChain(List<AutoSegment> blueSegments, Pose2d start) {
    var nextStart = CompletableFuture.completedFuture(start);
    for (var blueSegment : blueSegments) {
      var fieldSegment = fieldSegment(blueSegment);
      var result =
          nextStart.thenApplyAsync(
              pose -> preparePath(blueSegment, fieldSegment, pose), pathExecutor);
      paths.put(blueSegment, new Planning(result, false));
      nextStart =
          result.thenApply(plan ->
              plan instanceof Ready ready
                  ? ready.segment().endPose()
                  : fieldSegment.goals().get(fieldSegment.goals().size() - 1).pose());
    }
  }

  /** Returns a finished plan that accepts {@code pose} as its start, if there is one. */
  public Optional<Ready> readyFrom(AutoSegment blueSegment, Pose2d pose) {
    return poll(blueSegment) instanceof Ready ready && ready.segment().acceptsStart(pose)
        ? Optional.of(ready)
        : Optional.empty();
  }

  /**
   * Ensures a preparation for {@code blueSegment} exists that can start from {@code pose}. Starts a
   * new preparation from {@code pose} when there is none, or when the finished one is stale (no
   * longer accepts {@code pose}) or a queued one failed. A failed on-demand preparation is not
   * retried.
   *
   * @return whether a new preparation was started
   */
  public boolean request(AutoSegment blueSegment, Pose2d pose) {
    var planning = paths.get(blueSegment);
    if (planning != null) {
      if (!planning.result().isDone()) {
        return false;
      }
      var plan = planning.result().join();
      if ((plan instanceof Ready ready && ready.segment().acceptsStart(pose))
          || (plan instanceof Failed && planning.live())) {
        return false;
      }
    }
    var fieldSegment = fieldSegment(blueSegment);
    paths.put(
        blueSegment,
        new Planning(
            CompletableFuture.supplyAsync(
                () -> preparePath(blueSegment, fieldSegment, pose), pathExecutor),
            true));
    return true;
  }

  private Plan preparePath(AutoSegment blueSegment, AutoSegment fieldSegment, Pose2d start) {
    try {
      var plan = trailblazer.prepare(fieldSegment, CompAutoField.clearance(alliance), start);
      var speeds = new ChassisSpeeds();
      if (blueSegment.equals(launchPreviewSegment)) {
        var result = trailblazer.previewLaunch(plan);
        if (result.status() == RuntimeStatus.RUNNING
            && result.diagnostic().isEmpty()
            && !result.infeasible()) {
          speeds = result.commandedFieldSpeeds();
        }
      }
      return new Ready(plan, speeds);
    } catch (RuntimeException exception) {
      var reason = fieldSegment.id() + ": " + exception;
      DriverStation.reportWarning("Trailblazer3 " + reason, false);
      return new Failed(reason);
    }
  }
}
