package frc4488.robot.constants;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc4488.lib.misc.MatchUtil;

public class Constants2025 {

  public static class FieldConstants {

    public static final double FIELD_WIDTH = 8.0518;
    public static final double FIELD_LENGTH = 17.548122;
    public static final Translation2d REEF_POS = new Translation2d(4.489274, 4.025923);
    public static final double START_LINE = 7.580261;
    private static final AprilTagFieldLayout PRE_INITIALIZED_APRIL_TAGS =
        AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeWelded);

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

    public enum Source {
      LEFT(0.851489, 7.395865, 125.988608),
      RIGHT(0.851489, 0.655935, 234.011392);

      private final Pose2d pos;

      private Source(double x, double y, double deg) {
        this.pos = new Pose2d(x, y, Rotation2d.fromDegrees(deg));
      }

      public Pose2d getPos(SourceAlignment alignment) {
        return new Pose2d(pos.getTranslation().plus(alignment.getOffset(this)), pos.getRotation());
      }

      public Rotation2d getRotation() {
        return pos.getRotation();
      }
    }

    public enum SourceAlignment {
      LEFT(new Translation2d(-0.493248, -0.358216)),
      CENTER(Translation2d.kZero),
      RIGHT(new Translation2d(0.493248, 0.358216));

      private final Translation2d leftOffset;
      private final Translation2d rightOffset;

      private SourceAlignment(Translation2d leftOffset) {
        this.leftOffset = leftOffset;
        this.rightOffset = new Translation2d(-leftOffset.getX(), leftOffset.getY());
      }

      public Translation2d getOffset(Source source) {
        return switch (source) {
          case LEFT -> leftOffset;
          case RIGHT -> rightOffset;
        };
      }
    }

    public enum SourcePosition {
      LEFT_LEFT(Source.LEFT, SourceAlignment.LEFT),
      LEFT_CENTER(Source.LEFT, SourceAlignment.CENTER),
      LEFT_RIGHT(Source.LEFT, SourceAlignment.RIGHT),
      RIGHT_LEFT(Source.RIGHT, SourceAlignment.LEFT),
      RIGHT_CENTER(Source.RIGHT, SourceAlignment.CENTER),
      RIGHT_RIGHT(Source.RIGHT, SourceAlignment.RIGHT);

      public static SourcePosition of(Source source, SourceAlignment align) {
        for (SourcePosition pos : SourcePosition.values()) {
          if (pos.source == source && pos.align == align) {
            return pos;
          }
        }
        return null;
      }

      public static SourcePosition getNearest(Translation2d robotPose) {
        SourcePosition nearest = null;
        double nearestDist = Double.POSITIVE_INFINITY;
        for (SourcePosition sourcePos : values()) {
          double dist = sourcePos.getPos().getTranslation().getDistance(robotPose);
          if (dist < nearestDist) {
            nearest = sourcePos;
            nearestDist = dist;
          }
        }
        return nearest;
      }

      private final Source source;
      private final SourceAlignment align;

      private SourcePosition(Source source, SourceAlignment align) {
        this.source = source;
        this.align = align;
      }

      public Source getSource() {
        return source;
      }

      public SourceAlignment getAlign() {
        return align;
      }

      public Pose2d getPos() {
        return source.getPos(align);
      }

      @Override
      public String toString() {
        return "source=" + source + ", align=" + align;
      }
    }

    public enum ReefSide {
      AB(0, true),
      CD(60, false),
      EF(120, true),
      GH(180, false),
      IJ(240, true),
      KL(300, false);

      public static ReefSide getNearest(Translation2d robotPose) {
        ReefSide nearest = null;
        double nearestDist = Double.POSITIVE_INFINITY;
        for (ReefSide side : values()) {
          double dist = side.getCenterPos().getTranslation().getDistance(robotPose);
          if (dist < nearestDist) {
            nearest = side;
            nearestDist = dist;
          }
        }
        return nearest;
      }

      private final Rotation2d angle;
      private final boolean algaeL3;

      private ReefSide(double deg, boolean algaeL3) {
        this.angle = Rotation2d.fromDegrees(deg);
        this.algaeL3 = algaeL3;
      }

      public Pose2d getCenterPos() {
        return ReefPillar.of(this, ReefAlign.LEFT)
            .getPos()
            .interpolate(ReefPillar.of(this, ReefAlign.RIGHT).getPos(), 0.5);
      }

      public Rotation2d getAngle() {
        return angle;
      }

      public boolean isAlgaeL3() {
        return algaeL3;
      }
    }

    public enum ReefAlign {
      LEFT,
      RIGHT
    }

    public enum ReefPillar {
      A(ReefSide.AB, ReefAlign.LEFT, 3.709666, 4.190231),
      B(ReefSide.AB, ReefAlign.RIGHT, 3.708523, 3.861614),
      C(ReefSide.CD, ReefAlign.LEFT, 3.957175, 3.432917),
      D(ReefSide.CD, ReefAlign.RIGHT, 4.241194, 3.267619),
      E(ReefSide.EF, ReefAlign.LEFT, 4.736782, 3.268609),
      F(ReefSide.EF, ReefAlign.RIGHT, 5.021944, 3.431928),
      G(ReefSide.GH, ReefAlign.LEFT, 5.268881, 3.861615),
      H(ReefSide.GH, ReefAlign.RIGHT, 5.270024, 4.190232),
      I(ReefSide.IJ, ReefAlign.LEFT, 5.021372, 4.618929),
      J(ReefSide.IJ, ReefAlign.RIGHT, 4.737353, 4.784227),
      K(ReefSide.KL, ReefAlign.LEFT, 4.241765, 4.783237),
      L(ReefSide.KL, ReefAlign.RIGHT, 3.956603, 4.619918);

      public static ReefPillar of(ReefSide side, ReefAlign align) {
        for (ReefPillar pillar : ReefPillar.values()) {
          if (pillar.side == side && pillar.align == align) {
            return pillar;
          }
        }
        return null;
      }

      private final ReefSide side;
      private final ReefAlign align;
      private final Pose2d pos;

      private ReefPillar(ReefSide side, ReefAlign align, double x, double y) {
        this.side = side;
        this.align = align;
        this.pos = new Pose2d(x, y, side.getAngle());
      }

      public ReefSide getSide() {
        return side;
      }

      public ReefAlign getAlign() {
        return align;
      }

      public Pose2d getPos() {
        return pos;
      }
    }

    public enum ReefHeight {
      L1(0.457200),
      L2(0.792953),
      L3(1.196053),
      L4(1.828663);

      private final double height;

      private ReefHeight(double height) {
        this.height = height;
      }

      public double getHeight() {
        return height;
      }
    }

    public enum PresetPiecesPosition {
      PROCESSOR_SIDE(1.219136, 2.1971),
      CENTER(1.219136, 4.0259),
      BARGE_SIDE(1.219136, 5.8547);

      private final Translation2d pos;

      private PresetPiecesPosition(double x, double y) {
        this.pos = new Translation2d(x, y);
      }

      public Translation2d getPos() {
        return pos;
      }
    }

    public enum StartPosition {
      PROCESSOR_SIDE(2.971074),
      CENTER(4.03),
      BARGE_SIDE(5.088926);

      private final Pose2d forwardPos;
      private final Pose2d backwardPos;

      private StartPosition(double y) {
        forwardPos = new Pose2d(FieldConstants.START_LINE, y, Rotation2d.kZero);
        backwardPos = new Pose2d(FieldConstants.START_LINE, y, Rotation2d.kPi);
      }

      /**
       * @param far If the robot will move to AB, CD, or KL
       * @param l3l4 If the robot will score on L3 or L4
       * @return The starting position, where the rotation of the robot is the rotation that
       *     minimizes turning based on where the robot will score
       */
      public Pose2d getPos(boolean far, boolean l3l4) {
        return far == l3l4 ? backwardPos : forwardPos;
      }
    }

    public final int northBarge;
    public final int southBarge;
    public final int SouthSourceTag;
    public final int NorthSourceTag;
    public final int Processor;
    public final int ABReef;
    public final int CDReef;
    public final int EFReef;
    public final int GHReef;
    public final int IJReef;
    public final int KLReef;
    public final AprilTagFieldLayout aprilTags = PRE_INITIALIZED_APRIL_TAGS;

    {
      if (DriverStation.getAlliance().orElseThrow() == Alliance.Red) {
        aprilTags.setOrigin(AprilTagFieldLayout.OriginPosition.kRedAllianceWallRightSide);
        SouthSourceTag = 1;
        NorthSourceTag = 2;
        Processor = 3;
        northBarge = 4;
        southBarge = 5;
        KLReef = 6;
        ABReef = 7;
        CDReef = 8;
        EFReef = 9;
        GHReef = 10;
        IJReef = 11;
      } else {
        SouthSourceTag = 12;
        NorthSourceTag = 13;
        northBarge = 14;
        southBarge = 15;
        Processor = 16;
        KLReef = 17;
        ABReef = 18;
        CDReef = 19;
        EFReef = 20;
        GHReef = 21;
        IJReef = 22;
      }
    }
  }
}
