package frc4488.robot.constants;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc4488.lib.misc.MatchUtil;

public class Constants2026 {

  public static class FieldConstants {
    public static final double FIELD_WIDTH = 8.07;
    public static final double FIELD_LENGTH = 16.54048;
    public static final double START_LINE = 4.03;
    private static final AprilTagFieldLayout PRE_INITIALIZED_APRIL_TAGS =
        AprilTagFieldLayout.loadField(AprilTagFields.k2026RebuiltWelded);

    private static FieldConstants instance;

    public static synchronized FieldConstants getInstance() {
      if (instance == null) {
        if (MatchUtil.isRealMatch().isEmpty() && DriverStation.isDisabled()) {
          throw new RuntimeException(
              """
              No FieldConstants instance available at the time of calling getInstance(). \
              Most likely the call should be moved to a place that will only be run \
              when the robot is enabled.""");
        } else {
          instance = new FieldConstants();
        }
      }
      return instance;
    }

    public enum Trench {
      LEFT(3.896, 7.430262, 0), // The exact location will need be calculated from our field
      RIGHT(3.896, 0.639318, 0);

      private final Pose2d pos;

      private Trench(double x, double y, double deg) {
        this.pos = new Pose2d(x, y, Rotation2d.fromDegrees(deg));
      }

      public Pose2d getPos(TrenchAlignment alignment) {
        return new Pose2d(pos.getTranslation().plus(alignment.getOffset(this)), pos.getRotation());
      }

      public Rotation2d getRotation() {
        return pos.getRotation();
      }
    }

    public enum TrenchAlignment {
      CENTER(Translation2d.kZero);

      private final Translation2d leftOffset;
      private final Translation2d rightOffset;

      private TrenchAlignment(Translation2d leftOffset) {
        this.leftOffset = leftOffset;
        this.rightOffset = new Translation2d(-leftOffset.getX(), leftOffset.getY());
      }

      public Translation2d getOffset(Trench trench) {
        return switch (trench) {
          case LEFT -> leftOffset;
          case RIGHT -> rightOffset;
        };
      }
    }

    public enum TrenchPosition {
      LEFT_CENTER(Trench.LEFT, TrenchAlignment.CENTER),
      RIGHT_CENTER(Trench.RIGHT, TrenchAlignment.CENTER);

      public static TrenchPosition of(Trench trench, TrenchAlignment align) {
        for (TrenchPosition pos : TrenchPosition.values()) {
          if (pos.trench == trench && pos.align == align) {
            return pos;
          }
        }
        return null;
      }

      public static TrenchPosition getNearest(Translation2d robotPose) {
        TrenchPosition nearest = null;
        double nearestDist = Double.POSITIVE_INFINITY;
        for (TrenchPosition trenchPos : values()) {
          double dist = trenchPos.getPos().getTranslation().getDistance(robotPose);
          if (dist < nearestDist) {
            nearest = trenchPos;
            nearestDist = dist;
          }
        }
        return nearest;
      }

      private final Trench trench;
      private final TrenchAlignment align;

      private TrenchPosition(Trench trench, TrenchAlignment align) {
        this.trench = trench;
        this.align = align;
      }

      public Trench getTrench() {
        return trench;
      }

      public TrenchAlignment getAlign() {
        return align;
      }

      public Pose2d getPos() {
        return trench.getPos(align);
      }

      @Override
      public String toString() {
        return "trench=" + trench + ", align=" + align;
      }
    }

    public enum Hub {
      CENTER(4.625, 4.03479); // This will also need to be calculated using our field

      private final Translation2d pos;

      private Hub(double x, double y) {
        this.pos = new Translation2d(x, y);
      }

      public Translation2d getPos() {
        return pos;
      }
    }

    public enum Tower {
      CENTER(1.0605, 3.746); // This will also need to be calculated using our field

      private final Translation2d pos;

      private Tower(double x, double y) {
        this.pos = new Translation2d(x, y);
      }

      public Translation2d getPos() {
        return pos;
      }
    }

    public final int northTrenchAlliance;
    public final int northTrenchNeutral;
    public final int southTrenchAlliance;
    public final int southTrenchNeutral;
    public final int towerCenter;
    public final int towerRight;
    public final int outpostCenter;
    public final int outpostRight;
    public final int northHubCenter;
    public final int northHubRight;
    public final int southHubCenter;
    public final int southHubLeft;
    public final int eastHubCenter;
    public final int eastHubLeft;
    public final int westHubCenter;
    public final int westHubLeft;
    public final AprilTagFieldLayout aprilTags = PRE_INITIALIZED_APRIL_TAGS;

    {
      if (DriverStation.getAlliance().orElseThrow() == Alliance.Red) {
        aprilTags.setOrigin(AprilTagFieldLayout.OriginPosition.kRedAllianceWallRightSide);
        southTrenchNeutral = 1;
        southHubCenter = 2;
        westHubLeft = 3;
        westHubCenter = 4;
        northHubCenter = 5;
        northTrenchNeutral = 6;
        northTrenchAlliance = 7;
        northHubRight = 8;
        eastHubCenter = 9;
        eastHubLeft = 10;
        southHubLeft = 11;
        southTrenchAlliance = 12;
        outpostCenter = 13;
        outpostRight = 14;
        towerCenter = 15;
        towerRight = 16;
      } else {
        southTrenchNeutral = 17;
        southHubCenter = 18;
        westHubLeft = 19;
        westHubCenter = 20;
        northHubCenter = 21;
        northTrenchNeutral = 22;
        northTrenchAlliance = 23;
        northHubRight = 28;
        eastHubCenter = 25;
        eastHubLeft = 26;
        southHubLeft = 27;
        southTrenchAlliance = 28;
        outpostCenter = 29;
        outpostRight = 30;
        towerCenter = 31;
        towerRight = 32;
      }
    }
  }
}
