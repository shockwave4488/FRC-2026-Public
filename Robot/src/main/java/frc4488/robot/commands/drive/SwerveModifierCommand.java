package frc4488.robot.commands.drive;

import edu.umd.cs.findbugs.annotations.SuppressFBWarnings;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.Vector;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.numbers.N2;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import frc4488.lib.autonomous.AutoPIDControllerContainer;
import frc4488.lib.flowcontrol.EdgeTrigger;
import frc4488.lib.misc.VectorUtil;
import frc4488.robot.subsystems.drive.DriveRelativeTo;
import frc4488.robot.subsystems.drive.SwerveDrive;
import frc4488.robot.subsystems.drive.SwerveModule;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleUnaryOperator;
import java.util.stream.Stream;

public class SwerveModifierCommand extends Command {

  public static record GuideParams(
      double minSpeed, double minDist, double maxDist, DoubleUnaryOperator curve) {
    public static final GuideParams DEFAULT =
        new GuideParams(0.0001, 0.01, 1, a -> Math.pow(a, 1 / 2.0));
    public static final GuideParams SLOW =
        new GuideParams(0.01, 0.01, 1, a -> Math.pow(a, 1 / 2.0));

    public GuideParams(double minSpeed, double minDist, double maxDist) {
      this(minSpeed, minDist, maxDist, DoubleUnaryOperator.identity());
    }

    public double calcScale(double dist) {
      return curve.applyAsDouble(Math.max(0, Math.min(1, (dist - minDist) / (maxDist - minDist))))
              * (1 - minSpeed)
          + minSpeed;
    }
  }

  @SuppressFBWarnings(value = "EI_EXPOSE_REP", justification = "moveScale is an immutable list")
  public static record SwerveModifier(
      /** Robot relative */
      List<Vector<N2>> moveScale, double rotationScale, Translation2d centerOffset) {
    public static SwerveModifier forSpeed(double moveScale, double rotationSpeed) {
      return new SwerveModifier(
          List.of(VecBuilder.fill(moveScale, 0), VecBuilder.fill(0, moveScale)),
          rotationSpeed,
          new Translation2d());
    }

    public static SwerveModifier forSpeed(double scale) {
      return forSpeed(scale, scale);
    }

    public static SwerveModifier forCenterOffset(Translation2d offset) {
      return new SwerveModifier(List.of(), 1, offset);
    }

    public static SwerveModifier forCenterOffset(double x, double y) {
      return forCenterOffset(new Translation2d(x, y));
    }

    public static SwerveModifier forSwerveModule(SwerveModule module) {
      return forCenterOffset(module.getLocation());
    }

    public static SwerveModifier forNone() {
      return new SwerveModifier(List.of(), 1, new Translation2d());
    }

    public static SwerveModifier forGuideToPoint(
        Translation2d target, Translation2d swervePos, GuideParams guide) {
      return forSpeed(guide.calcScale(swervePos.getDistance(target)), 1);
    }

    /**
     * @param line A point on the line and a rotation
     * @param linePerpendicular If false, the rotation points in the direction of the line; if true,
     *     the rotation points perpendicular to the line
     * @param swervePos The position of the robot
     * @param guide
     * @return
     */
    public static SwerveModifier forGuideToLine(
        Pose2d line, boolean linePerpendicular, Pose2d swervePos, GuideParams guide) {
      Vector<N2> dir = VectorUtil.fromRotation(line.getRotation());
      if (linePerpendicular) {
        dir = VectorUtil.perpendicular(dir);
      }
      Vector<N2> linePointToRobot =
          VectorUtil.fromTranslation(swervePos.getTranslation())
              .minus(VectorUtil.fromTranslation(line.getTranslation()));
      Vector<N2> robotToLine = dir.times(linePointToRobot.dot(dir)).minus(linePointToRobot);
      double scale = guide.calcScale(robotToLine.norm());
      return new SwerveModifier(
          List.of(
              VectorUtil.rotate(robotToLine.unit(), swervePos.getRotation().unaryMinus())
                  .times(scale)),
          1,
          Translation2d.kZero);
    }

    /**
     * Guides to both the line and a line perpendicular to the line, where they intersect at the
     * point
     *
     * @param line A point and a rotation that points in the direction of one of the lines
     * @param swervePos The position of the robot
     * @param guide
     * @return
     */
    public static SwerveModifier forGuideToPointOnLine(
        Pose2d pointAndLine, Pose2d swervePos, GuideParams guide) {
      return forGuideToLine(pointAndLine, false, swervePos, guide)
          .with(forGuideToLine(pointAndLine, true, swervePos, guide));
    }

    public SwerveModifier with(SwerveModifier other) {
      return new SwerveModifier(
          Stream.concat(moveScale.stream(), other.moveScale.stream()).toList(),
          rotationScale * other.rotationScale,
          centerOffset.plus(other.centerOffset));
    }

    public SwerveModifier rotateBy(Rotation2d rot) {
      return new SwerveModifier(moveScale, rotationScale, centerOffset.rotateBy(rot));
    }
  }

  public static Command guidedDriveToPosition(
      SwerveDrive swerve,
      Pose2d target,
      ProfiledPIDController thetaPID,
      GuideParams guide,
      double maxPosDiff,
      double maxAngleDiff,
      double maxPosVel,
      double maxAngleVel) {
    return Commands.runEnd(
            () ->
                swerve.setModifier(
                    SwerveModifier.forGuideToPointOnLine(target, swerve.getOdometry(), guide)),
            () -> swerve.setModifier(SwerveModifier.forSpeed(0)),
            swerve.modifierRequirement)
        .alongWith(new RotateToAngle(swerve, thetaPID, target::getRotation))
        .until(() -> swerve.isNear(target, maxPosDiff, maxAngleDiff, maxPosVel, maxAngleVel));
  }

  public static Command guidedDriveToPositionWithPID(
      SwerveDrive swerve,
      Pose2d target,
      AutoPIDControllerContainer pids,
      double maxPIDSpeed,
      GuideParams guide,
      double transitionPosDiff,
      double transitionAngleDiff,
      double maxPosDiff,
      double maxAngleDiff,
      double maxPosVel,
      double maxAngleVel) {
    return guidedDriveToPosition(
            swerve,
            target,
            pids.thetaPidController,
            guide,
            transitionPosDiff,
            transitionAngleDiff,
            Double.MAX_VALUE,
            Double.MAX_VALUE)
        .andThen(
            new RotateToAngle(swerve, pids.thetaPidController, target::getRotation)
                .alongWith(
                    new InstantCommand(swerve::clearModifier),
                    PIDDrive.create(swerve, pids, maxPIDSpeed, target.getTranslation()).asProxy())
                .until(
                    () -> swerve.isNear(target, maxPosDiff, maxAngleDiff, maxPosVel, maxAngleVel)));
  }

  private final Map<BooleanSupplier, SwerveModifier> modifiers = new HashMap<>();
  private boolean offsetStarted; // Freezes the axis of rotation while rotating
  private Rotation2d startRotation;
  private final SwerveDrive swerve;

  public SwerveModifierCommand(SwerveDrive swerve) {
    this.swerve = swerve;
    addRequirements(swerve.modifierRequirement);
  }

  public SwerveModifierCommand bindModifier(BooleanSupplier trigger, SwerveModifier modifier) {
    modifiers.put(trigger, modifier);
    return this;
  }

  public SwerveModifierCommand bindModifierToggle(
      BooleanSupplier trigger, SwerveModifier modifier) {
    return bindModifier(
        new BooleanSupplier() {
          private final EdgeTrigger edge = new EdgeTrigger();
          private boolean toggle;

          @Override
          public boolean getAsBoolean() {
            if (edge.getRisingUpdate(trigger.getAsBoolean())) {
              toggle = !toggle;
            }
            return toggle;
          }
        },
        modifier);
  }

  private SwerveModifier calculateModifiers() {
    SwerveModifier output = SwerveModifier.forNone();
    for (Map.Entry<BooleanSupplier, SwerveModifier> modifier : modifiers.entrySet()) {
      if (modifier.getKey().getAsBoolean()) {
        output = output.with(modifier.getValue());
      }
    }
    if (swerve.getRelative() != DriveRelativeTo.ROBOT) {
      if (output.centerOffset().getX() == 0 && output.centerOffset().getY() == 0) {
        offsetStarted = false;
      } else {
        Rotation2d relativeRot =
            swerve.getRelative() == DriveRelativeTo.GYRO
                ? swerve.getGyroYaw()
                : swerve.getOdometry().getRotation();
        if (offsetStarted) {
          output = output.rotateBy(relativeRot.minus(startRotation));
        } else {
          offsetStarted = true;
          startRotation = relativeRot;
        }
      }
    } else {
      offsetStarted = false;
    }
    return output;
  }

  @Override
  public void execute() {
    swerve.setModifier(calculateModifiers());
  }

  @Override
  public void end(boolean interrupted) {
    swerve.clearModifier();
  }
}
