package com.team581.trailblazer3.preview;

import com.team581.trailblazer3.ModuleSnapshot;
import com.team581.trailblazer3.TrailblazerConfig;
import com.team581.trailblazer3.math.Follower;
import com.team581.trailblazer3.math.Follower.PlannedPath;
import com.team581.trailblazer3.math.ModuleResponse;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.ArrayList;
import java.util.List;

/**
 * Predicts a whole segment before the robot drives it, by running the real follower against {@link
 * ModuleResponse}. It only knows what Trailblazer expects of the robot, so it is off by as much as
 * the simulated robot differs from that.
 */
final class MotionForecast {
  /**
   * @param moments one per loop, from the start
   * @param finished false when the segment never finished
   */
  record Forecast(List<Moment> moments, boolean finished) {
    Moment last() {
      return moments.get(moments.size() - 1);
    }
  }

  /** Where the robot should be {@code seconds} after it starts the segment. */
  record Moment(double seconds, double progress, Pose2d pose, ChassisSpeeds speeds) {}

  private static final double MAX_SECONDS = 25.0;

  /**
   * @param rampFrom the speeds the first command ramps on from
   */
  static Forecast run(
      TrailblazerConfig config,
      double dt,
      PlannedPath path,
      Pose2d pose,
      ModuleSnapshot wheels,
      ChassisSpeeds rampFrom) {
    var follower = new Follower(config, dt);
    follower.activate(path);
    var robot = new ModuleResponse(config, dt);
    robot.start(pose, wheels);
    var moments = new ArrayList<Moment>();
    for (int i = 0; i * dt <= MAX_SECONDS; i++) {
      var speeds = robot.fieldSpeeds();
      var tick = follower.update(i * dt, robot.pose(), i == 0 ? rampFrom : speeds);
      moments.add(new Moment(i * dt, tick.progress(), robot.pose(), speeds));
      if (follower.atGoal()) {
        return new Forecast(moments, true);
      }
      robot.step(tick.commandedFieldSpeeds(), dt);
    }
    return new Forecast(moments, false);
  }

  private MotionForecast() {}
}
