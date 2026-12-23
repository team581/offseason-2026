package com.team581.trailblazer3;

import com.team581.math.MathHelpers;
import com.team581.trailblazer3.math.Follower;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.EnumMap;
import java.util.Map;
import java.util.function.Consumer;

/**
 * When each step of driving one segment happened, in seconds since it was asked for. Comparing from
 * the request keeps a plan that hides a delay before it starts from looking fast.
 */
public final class MotionTiming {
  public enum Event {
    /** A plan that can start from where the robot is was ready. */
    PLAN_READY,
    /** The first speeds came out of the follower. */
    FIRST_COMMAND,
    /** The robot was first measured moving. */
    FIRST_MOVEMENT,
    /** The robot was first close enough to the last point, or passed it. */
    FINISH_REACHED,
    /** The robot was at the last point and slow enough, and stayed that way. */
    POSITION_SETTLED,
    /** The robot faced the last heading and turned slowly enough, and stayed that way. */
    HEADING_SETTLED,
    /** The segment finished, after settling. */
    COMPLETED,
    /** The next segment took over, or the robot stopped following. */
    HANDOFF
  }

  /** Slower than this, the robot isn't moving yet. */
  private static final double MOVING_METERS_PER_SECOND = 0.05;

  private static final double MOVING_RADIANS_PER_SECOND = Math.toRadians(5);

  private static void tell(boolean happened, Event event, Consumer<Event> changed) {
    if (happened) {
      changed.accept(event);
    }
  }

  private final Map<Event, Double> seconds = new EnumMap<>(Event.class);

  private final String segment;

  private final double requestedAt;

  /** Starts timing {@code segment}, which was just asked for. */
  public MotionTiming(String segment, double now) {
    this.segment = segment;
    requestedAt = now;
  }

  /** Records {@code event} the first time it happens. Returns whether this was that time. */
  public boolean mark(Event event, double now) {
    if (seconds.containsKey(event)) {
      return false;
    }
    seconds.put(event, now - requestedAt);
    return true;
  }

  /**
   * Records how far the segment {@code follower} is driving has got, after its update.
   *
   * @param changed told about every event that happened or stopped being true
   */
  public void observe(
      Follower follower, double now, Pose2d pose, ChassisSpeeds measured, Consumer<Event> changed) {
    if (seconds.containsKey(Event.COMPLETED)) {
      return;
    }
    tell(mark(Event.FIRST_COMMAND, now), Event.FIRST_COMMAND, changed);
    if (MathHelpers.getLinearVelocity(measured) > MOVING_METERS_PER_SECOND
        || Math.abs(measured.omegaRadiansPerSecond) > MOVING_RADIANS_PER_SECOND) {
      tell(mark(Event.FIRST_MOVEMENT, now), Event.FIRST_MOVEMENT, changed);
    }
    if (follower.finishReached(pose)) {
      tell(mark(Event.FINISH_REACHED, now), Event.FINISH_REACHED, changed);
    }
    tell(
        settle(Event.POSITION_SETTLED, follower.positionSettled(pose, measured), now),
        Event.POSITION_SETTLED,
        changed);
    tell(
        settle(Event.HEADING_SETTLED, follower.headingSettled(pose, measured), now),
        Event.HEADING_SETTLED,
        changed);
    if (follower.atGoal()) {
      tell(mark(Event.COMPLETED, now), Event.COMPLETED, changed);
    }
  }

  /** The clock time the segment was asked for. */
  public double requestedAt() {
    return requestedAt;
  }

  /** When {@code event} happened, in seconds since the request, or NaN if it has not. */
  public double seconds(Event event) {
    return seconds.getOrDefault(event, Double.NaN);
  }

  /** The segment being timed. */
  public String segment() {
    return segment;
  }

  /** Records when {@code event} last became true, or forgets it when it stops being true. */
  private boolean settle(Event event, boolean settled, double now) {
    if (settled) {
      return mark(event, now);
    }
    return seconds.remove(event) != null;
  }
}
