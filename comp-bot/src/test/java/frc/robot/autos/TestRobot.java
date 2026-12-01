package frc.robot.autos;

import com.team581.trailblazer3.runtime.Trailblazer;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.robot_manager.RobotManager;
import java.util.concurrent.Executor;
import java.util.function.DoubleSupplier;

/** Public test fixtures for tests outside {@code frc.robot.autos}. */
public final class TestRobot {
  public static TrailblazerDriver driver(Trailblazer trailblazer, Executor pathExecutor) {
    return new TrailblazerDriver(robotManager(), trailblazer, pathExecutor);
  }

  /** The shared simulated robot, reset to idle. */
  public static RobotManager robotManager() {
    return TrailblazerTrenchAutoTest.testContext(TestTrailblazer.create(), Alliance.Blue).robot();
  }

  public static Trailblazer trailblazer() {
    return TestTrailblazer.create();
  }

  public static Trailblazer trailblazer(DoubleSupplier clock) {
    return TestTrailblazer.create(clock);
  }

  private TestRobot() {}
}
