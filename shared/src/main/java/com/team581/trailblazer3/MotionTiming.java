package com.team581.trailblazer3;

import java.util.EnumMap;
import java.util.Map;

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

  private final Map<Event, Double> seconds = new EnumMap<>(Event.class);
  private String segment = "";
  private double requestedAt = Double.NaN;

  /** Records {@code event} the first time it happens. Returns whether this was that time. */
  public boolean mark(Event event, double now) {
    if (Double.isNaN(requestedAt) || seconds.containsKey(event)) {
      return false;
    }
    seconds.put(event, now - requestedAt);
    return true;
  }

  /**
   * Starts timing {@code segmentId}, unless it was already asked for and hasn't started driving
   * yet. Returns whether timing started over.
   */
  public boolean request(String segmentId, double now) {
    if (segment.equals(segmentId)
        && !Double.isNaN(requestedAt)
        && Double.isNaN(seconds(Event.FIRST_COMMAND))) {
      return false;
    }
    segment = segmentId;
    requestedAt = now;
    seconds.clear();
    return true;
  }

  /** When {@code event} happened, in seconds since the request, or NaN if it has not. */
  public double seconds(Event event) {
    return seconds.getOrDefault(event, Double.NaN);
  }

  /** The segment being timed, or empty before the first request. */
  public String segment() {
    return segment;
  }

  /** Records when {@code event} last became true, or forgets it when it stops being true. */
  public boolean settle(Event event, boolean settled, double now) {
    if (settled) {
      return mark(event, now);
    }
    return seconds.remove(event) != null;
  }
}
