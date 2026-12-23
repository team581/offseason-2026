package frc.robot.autos;

import com.team581.trailblazer3.TickResult;
import com.team581.trailblazer3.Trailblazer;
import com.team581.util.profiling.LoopTiming;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.robot_manager.RobotManager;
import frc.robot.swerve.Swerve.TrajectoryOwner;

/**
 * Runs Trailblazer for a loop and sends what it asks for to swerve, the same way for autos and auto
 * align. Each loop, call {@link #update} and then one of the submit methods.
 */
public final class TrajectoryDriver {
  private final RobotManager robot;
  private final Trailblazer trailblazer;

  public TrajectoryDriver(RobotManager robot, Trailblazer trailblazer) {
    this.robot = robot;
    this.trailblazer = trailblazer;
  }

  /** Sends the follower's command, ramped over the loop with wheel force feedforwards. */
  public void submit(TickResult result) {
    robot.swerve.setTrajectoryCommand(result.commandedFieldSpeeds(), result.velocityStep());
    log(result.commandedFieldSpeeds());
  }

  /** Sends {@code command} at once, without a ramp, and logs {@code owner} as who chose it. */
  public void submitDirect(ChassisSpeeds command, TrajectoryOwner owner) {
    robot.swerve.setDirectTrajectoryCommand(command, owner);
    log(command);
  }

  /** Runs the follower, driving toward swerve's own aim while it has one. */
  public TickResult update() {
    long start = LoopTiming.start();
    var result =
        trailblazer.update(
            robot.localization.getPose(),
            robot.swerve.getFieldRelativeSpeeds(),
            robot.swerve.trajectoryHeadingOverride());
    LoopTiming.end("Scheduler/Trailblazer/FollowerUpdate", start);
    return result;
  }

  private void log(ChassisSpeeds submitted) {
    trailblazer.log(
        submitted, robot.swerve.getFieldRelativeSpeeds(), robot.swerve.getModuleSnapshot());
  }
}
