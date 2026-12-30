package frc.robot;

import com.ctre.phoenix6.hardware.Pigeon2;
import com.revrobotics.PersistMode;
import com.revrobotics.REVLibError;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.FeedbackSensor;
import com.revrobotics.spark.SparkLowLevel.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.XboxController;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import java.util.HashSet;

/** Team 6901 | WPILib 2026 Timed Robot | REV MAXSwerve + Pigeon 2.
 * Install REVLib 2026 and Phoenix 6 2026. Keep the generated Main.java.
 * Measure forward turns while disabled before enabling. Teleop only, no autonomous movement.
 */
public class Robot extends TimedRobot {
  // EDIT HERE. Forward = dashboard absolute turns with wheel pointing forward.
  private record Corner(String name, int driveId, int steerId, double forward,
                        boolean driveReversed, boolean encoderReversed) {}
  private static final int PIGEON_ID = -1; // roboRIO CAN
  private static final Corner[] MAP = {
    //          name  drive steer forward     driveRev encoderRev
    new Corner("FL",   -1,   -1, Double.NaN, false,   true),
    new Corner("FR",   -1,   -1, Double.NaN, false,   true),
    new Corner("RL",   -1,   -1, Double.NaN, false,   true),
    new Corner("RR",   -1,   -1, Double.NaN, false,   true)
  };
  private static final double WHEELBASE_M = 0.57; // example, measure pivot to pivot
  private static final double TRACK_M = 0.57;     // example, measure pivot to pivot
  private static final double MAX_DRIVE_DUTY = 0.15;
  private static final double MAX_STEER_DUTY = 0.18;
  private static final double TURN_KP = 2.0; // duty per turn, tune on stands

  private final XboxController pad = new XboxController(0);
  private final Wheel[] wheels = new Wheel[4];
  private final SwerveDriveKinematics kinematics = new SwerveDriveKinematics(
      new Translation2d( WHEELBASE_M/2,  TRACK_M/2),
      new Translation2d( WHEELBASE_M/2, -TRACK_M/2),
      new Translation2d(-WHEELBASE_M/2,  TRACK_M/2),
      new Translation2d(-WHEELBASE_M/2, -TRACK_M/2));
  private Pigeon2 pigeon;
  private boolean configured, calibrated, fault;
  private double zeroDegrees;

  private static boolean validIds() {
    var ids = new HashSet<Integer>();
    for (var c : MAP) {
      for (int id : new int[]{c.driveId(), c.steerId()}) {
        if (id < 0 || id > 62 || !ids.add(id)) return false;
      }
    }
    // A Pigeon is a different CAN device type and may share a numeric ID.
    return PIGEON_ID >= 0 && PIGEON_ID <= 62;
  }

  @Override public void robotInit() {
    if (!validIds()) {
      status("Locked: fill all CAN IDs and check duplicate SPARK IDs");
      return;
    }
    pigeon = new Pigeon2(PIGEON_ID);
    calibrated = true;
    for (int i = 0; i < 4; i++) {
      Corner c = MAP[i];
      wheels[i] = new Wheel(c);
      if (!wheels[i].ok) {
        fail("SPARK configuration failed at " + c.name());
        return;
      }
      calibrated &= c.forward() >= 0 && c.forward() < 1;
    }
    configured = true;
    status(calibrated ? "Configured" : "Locked: measure forward turns");
  }

  @Override public void robotPeriodic() {
    if (!configured || fault) return;
    for (Wheel w : wheels) {
      w.read();
      SmartDashboard.putNumber(w.c.name() + "/AbsoluteTurns", w.raw);
      SmartDashboard.putBoolean(w.c.name() + "/ReadOK", w.readOK);
    }
  }

  @Override public void teleopPeriodic() {
    if (!configured || !calibrated || fault) return;
    if (!DriverStation.isJoystickConnected(0)) {
      stopAll();
      status("Controller disconnected");
      return;
    }
    for (Wheel w : wheels) {
      if (!w.readOK) {
        fail("Invalid steering reading at " + w.c.name());
        return;
      }
    }
    var yaw = pigeon.getYaw();
    double degrees = yaw.getValueAsDouble();
    boolean gyroOK = yaw.getStatus().isOK() && Double.isFinite(degrees)
        && yaw.getTimestamp().getLatency() < 0.15;
    boolean robotRelative = pad.getRightBumperButton();
    if (pad.getYButtonPressed() && gyroOK) zeroDegrees = degrees;
    if (!gyroOK && !robotRelative) {
      stopAll();
      status("No fresh Pigeon yaw. Hold RB for robot-relative");
      return;
    }
    status(robotRelative ? "Robot-relative" : "Field-relative");
    boolean lock = pad.getXButton();
    double x = -MathUtil.applyDeadband(pad.getLeftY(), 0.09);
    double y = -MathUtil.applyDeadband(pad.getLeftX(), 0.09);
    double omega = -MathUtil.applyDeadband(pad.getRightX(), 0.09)
        * 2 / Math.hypot(WHEELBASE_M, TRACK_M);
    if (!lock && x == 0 && y == 0 && omega == 0) {
      stopAll();
      return;
    }
    // Normalized velocity commands. Drive output is open-loop duty cycle.
    var speeds = robotRelative ? new ChassisSpeeds(x, y, omega)
        : ChassisSpeeds.fromFieldRelativeSpeeds(x, y, omega,
            Rotation2d.fromDegrees(degrees - zeroDegrees));
    var states = kinematics.toSwerveModuleStates(speeds);
    SwerveDriveKinematics.desaturateWheelSpeeds(states, 1.0);
    double limit = MAX_DRIVE_DUTY * (pad.getLeftBumperButton() ? 0.4 : 1);
    for (int i = 0; i < 4; i++) {
      if (lock) {
        double angle = Math.atan2(TRACK_M, WHEELBASE_M);
        states[i] = new SwerveModuleState(0, new Rotation2d(i == 0 || i == 3 ? angle : -angle));
      }
      if (!wheels[i].apply(states[i], limit)) {
        fail("Steer command failed at " + MAP[i].name());
        return;
      }
    }
  }

  private void stopAll() {
    for (Wheel w : wheels) if (w != null) {
      w.drive.stopMotor();
      w.steer.stopMotor();
    }
  }
  @Override public void disabledInit() { stopAll(); }
  @Override public void autonomousInit() { stopAll(); }
  @Override public void testInit() { stopAll(); }
  private void status(String s) { SmartDashboard.putString("Swerve/Status", s); }
  private void fail(String reason) {
    fault = true;
    stopAll();
    status(reason);
    DriverStation.reportError(reason, false);
  }

  private static final class Wheel {
    final Corner c;
    final SparkMax drive, steer;
    final boolean ok;
    double raw;
    boolean readOK;

    Wheel(Corner corner) {
      c = corner;
      drive = new SparkMax(c.driveId(), MotorType.kBrushless);
      steer = new SparkMax(c.steerId(), MotorType.kBrushless);
      var d = new SparkMaxConfig();
      d.idleMode(IdleMode.kBrake).smartCurrentLimit(30).inverted(c.driveReversed());
      var s = new SparkMaxConfig();
      s.idleMode(IdleMode.kBrake).smartCurrentLimit(15);
      s.absoluteEncoder.setSparkMaxDataPortConfig();
      s.absoluteEncoder.inverted(c.encoderReversed()).positionConversionFactor(1.0);
      s.closedLoop.feedbackSensor(FeedbackSensor.kAbsoluteEncoder)
          .pid(TURN_KP, 0, 0).outputRange(-MAX_STEER_DUTY, MAX_STEER_DUTY)
          .positionWrappingEnabled(true).positionWrappingInputRange(0, 1);
      var a = drive.configure(d, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
      var b = steer.configure(s, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
      ok = a == REVLibError.kOk && b == REVLibError.kOk;
    }

    void read() {
      raw = steer.getAbsoluteEncoder().getPosition();
      readOK = steer.getLastError() == REVLibError.kOk && raw >= 0 && raw <= 1;
    }

    boolean apply(SwerveModuleState target, double limit) {
      var measured = Rotation2d.fromRotations(raw - c.forward());
      target.optimize(measured);
      double alignment = Math.max(0, target.angle.minus(measured).getCos());
      double turns = target.angle.getRotations() + c.forward();
      turns -= Math.floor(turns);
      var result = steer.getClosedLoopController().setSetpoint(turns, ControlType.kPosition);
      if (result != REVLibError.kOk) return false;
      drive.set(target.speedMetersPerSecond * limit * alignment);
      return true;
    }
  }
}

