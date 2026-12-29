package frc4488.robot.autonomous.modes.riptide;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc4488.lib.autonomous.choreo.ChoreoProject;
import frc4488.lib.autonomous.choreo.ChoreoTrajectory;
import frc4488.lib.autonomous.choreo.ChoreoWaypoint;
import frc4488.lib.autonomous.choreo.constraints.ChoreoConstraint;
import frc4488.lib.autonomous.choreo.constraints.KeepOutCircleChoreoConstraint;
import frc4488.lib.geometry.PoseUtil;
import frc4488.robot.commands.riptide.CoralIntake;
import frc4488.robot.commands.riptide.CoralScore;
import frc4488.robot.constants.Constants2025;
import frc4488.robot.constants.Constants2025.FieldConstants;
import frc4488.robot.constants.Constants2025.FieldConstants.PresetPiecesPosition;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefPillar;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefSide;
import frc4488.robot.constants.Constants2025.FieldConstants.SourcePosition;
import frc4488.robot.constants.Constants2025.FieldConstants.StartPosition;
import java.io.File;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Random;
import java.util.function.BiFunction;
import java.util.function.Function;

public class CreateRiptideTrajectoriesTask {
  private static final int NUM_PROCESSES = Runtime.getRuntime().availableProcessors();
  private static final double REEF_RADIUS = 1;
  private static final double PASS_REEF_PILLAR_TO_SWERVE_CENTER_DIST = 1;
  private static final double PRESET_PIECES_RADIUS = 0.25;
  private static final Translation2d PRESET_PIECE_AVOIDANCE_WAYPOINT = new Translation2d(3, 0.5);

  /**
   * The maximum number of seconds a generated path can take without it being discarded as if the
   * generation failed
   */
  private static final double MAX_TIME = 2;

  // Slightly shifts generation-guiding waypoints (not actual waypoints) to help Choreo converge
  private static final int NUM_REATTEMPTS = 3;
  private static final double REATTEMPT_RAND_RADIUS = 0.3;

  private static enum NonReefPOI {
    START_PROCESSOR_SIDE(
        StartPosition.PROCESSOR_SIDE::getPos,
        target -> getStartPassedSides(target, true),
        "StartTemplate",
        false),
    START_CENTER(
        StartPosition.CENTER::getPos,
        target -> getStartPassedSides(target, false),
        "StartTemplate",
        false),
    START_BARGE_SIDE(
        StartPosition.BARGE_SIDE::getPos,
        target -> getStartPassedSides(target, false),
        "StartTemplate",
        false),
    SOURCE_LEFT_LEFT(
        transformSource(SourcePosition.LEFT_LEFT.getPos()),
        NonReefPOI::getLeftSourcePassedSides,
        "SourceTemplate",
        true),
    SOURCE_LEFT_CENTER(
        transformSource(SourcePosition.LEFT_CENTER.getPos()),
        NonReefPOI::getLeftSourcePassedSides,
        "SourceTemplate",
        true),
    SOURCE_LEFT_RIGHT(
        transformSource(SourcePosition.LEFT_RIGHT.getPos()),
        NonReefPOI::getLeftSourcePassedSides,
        "SourceTemplate",
        true),
    SOURCE_RIGHT_LEFT(
        transformSource(SourcePosition.RIGHT_LEFT.getPos()),
        NonReefPOI::getRightSourcePassedSides,
        "SourceTemplate",
        true),
    SOURCE_RIGHT_CENTER(
        transformSource(SourcePosition.RIGHT_CENTER.getPos()),
        NonReefPOI::getRightSourcePassedSides,
        "SourceTemplate",
        true),
    SOURCE_RIGHT_RIGHT(
        transformSource(SourcePosition.RIGHT_RIGHT.getPos()),
        NonReefPOI::getRightSourcePassedSides,
        "SourceTemplate",
        true);

    private static List<ReefSide> getStartPassedSides(ReefSide target, boolean processorSide) {
      return switch (target) {
        case KL -> List.of(ReefSide.IJ);
        case AB -> processorSide
            ? List.of(ReefSide.EF, ReefSide.CD)
            : List.of(ReefSide.IJ, ReefSide.KL);
        case CD -> List.of(ReefSide.EF);
        default -> null;
      };
    }

    private static List<ReefSide> getLeftSourcePassedSides(ReefSide target) {
      return switch (target) {
        case CD -> List.of(ReefSide.AB);
        case EF -> List.of(ReefSide.IJ, ReefSide.GH);
        case GH -> List.of(ReefSide.IJ);
        default -> null;
      };
    }

    private static List<ReefSide> getRightSourcePassedSides(ReefSide target) {
      return switch (target) {
        case GH -> List.of(ReefSide.EF);
        case IJ -> List.of(ReefSide.EF, ReefSide.GH);
        case KL -> List.of(ReefSide.AB);
        default -> null;
      };
    }

    private static Pose2d transformSource(Pose2d pose) {
      return pose.transformBy(
          new Transform2d(-CoralIntake.SOURCE_TO_SWERVE_CENTER_DIST, 0, Rotation2d.kZero));
    }

    private final BiFunction<Boolean, Boolean, Pose2d> pose;
    private final Function<ReefSide, List<ReefSide>> passedSides;
    private final String template;
    private final boolean needsReverse;

    private NonReefPOI(
        BiFunction<Boolean, Boolean, Pose2d> pose,
        Function<ReefSide, List<ReefSide>> passedSides,
        String template,
        boolean needsReverse) {
      this.pose = pose;
      this.passedSides = passedSides;
      this.template = template;
      this.needsReverse = needsReverse;
    }

    private NonReefPOI(
        Pose2d pose,
        Function<ReefSide, List<ReefSide>> passedSides,
        String template,
        boolean needsReverse) {
      this((far, l3l4) -> pose, passedSides, template, needsReverse);
    }
  }

  private static interface TrajectoryCreator {
    public void create(ChoreoProject project, int attempt) throws IOException;
  }

  private static final Map<String, TrajectoryCreator> TRAJECTORIES;

  static {
    TRAJECTORIES = new HashMap<>();
    for (NonReefPOI nonReefPOI : NonReefPOI.values()) {
      for (ReefPillar pillar : ReefPillar.values()) {
        for (boolean l3l4 : new boolean[] {false, true}) {
          for (boolean fromReef :
              nonReefPOI.needsReverse ? new boolean[] {false, true} : new boolean[] {false}) {
            TRAJECTORIES.put(
                getTrajectoryName(nonReefPOI, pillar, l3l4, fromReef),
                (project, attempt) ->
                    createTrajectory(project, nonReefPOI, pillar, l3l4, fromReef, attempt));
          }
        }
      }
    }
  }

  public static void main(String[] args) throws Exception {
    if (args.length == 0) {
      System.err.println(
          "Missing the path to choreo-cli.exe; use ./gradlew createRiptideTrajs --args=\"<path to choreo-cli.exe>\"");
      System.exit(-1);
    }
    if (args.length > 1) {
      System.err.println(
          "Too many arguments! Do you need to surround the path with double quotes?");
      System.exit(-1);
    }
    if (!new File(args[0]).exists()) {
      System.err.println("Could not find '" + args[0] + "'!");
      System.exit(-1);
    }

    Path sourceChoreo = Path.of("src/main/pathplanner/choreo");
    Path targetChoreo = Path.of("src/main/deploy/choreo");

    if (Files.exists(targetChoreo)) {
      for (Path file : Files.list(targetChoreo).toArray(Path[]::new)) {
        if (Files.isRegularFile(file)) {
          Files.delete(file);
        }
      }
    } else {
      Files.createDirectories(targetChoreo);
    }

    for (String file : new String[] {"project.chor", "StartTemplate.traj", "SourceTemplate.traj"}) {
      Files.copy(sourceChoreo.resolve(file), targetChoreo.resolve(file));
    }

    ChoreoProject project = new ChoreoProject(Path.of("src/main/deploy/choreo/project.chor"));

    for (TrajectoryCreator trajectory : TRAJECTORIES.values()) {
      trajectory.create(project, 0);
    }
    project.generateAllInParallel(args[0], NUM_PROCESSES);

    int reattemptCount = 0;
    int reattemptedTrajectoriesCount = 0;
    for (int i = 0; i < NUM_REATTEMPTS; i++) {
      List<String> reattempting = new ArrayList<>();
      for (Map.Entry<String, TrajectoryCreator> entry : TRAJECTORIES.entrySet()) {
        ChoreoTrajectory trajectory = project.getTrajectory(entry.getKey());
        if (!isAcceptable(trajectory)) {
          if (i == 0) {
            reattemptedTrajectoriesCount++;
          }
          reattemptCount++;
          System.out.println("Reattempting " + entry.getKey() + " (#" + (i + 1) + ") ...");
          entry.getValue().create(project, i + 1);
          reattempting.add(entry.getKey());
        }
      }
      if (reattempting.isEmpty()) {
        break;
      }
      project.generateInParallel(args[0], reattempting, NUM_PROCESSES);
    }

    int successCount = 0;
    for (String name : TRAJECTORIES.keySet()) {
      if (isAcceptable(project.getTrajectory(name))) {
        successCount++;
      }
    }

    System.out.println();
    System.out.println("-".repeat(40));
    System.out.println("Generated trajectories: " + successCount + "/" + TRAJECTORIES.size());
    System.out.println(
        reattemptCount + " reattempts over " + reattemptedTrajectoriesCount + " trajectories");

    project.deleteTrajectory("StartTemplate");
    project.deleteTrajectory("SourceTemplate");

    if (successCount < TRAJECTORIES.size()) {
      System.err.println(
          "Failed to generate all trajectories! Consider increasing NUM_REATTEMPTS or MAX_TIME");
      System.exit(-1);
    } else {
      System.out.println("Successfully generated all trajectories!");
    }
  }

  private static String getTrajectoryName(
      NonReefPOI nonReefPOI, ReefPillar pillar, boolean l3l4, boolean fromReef) {
    String pillarStr = pillar.name() + (l3l4 ? "_L3_L4" : "_L1_L2");
    if (fromReef) {
      return pillarStr + "_to_" + nonReefPOI.name();
    } else {
      return nonReefPOI.name() + "_to_" + pillarStr;
    }
  }

  private static void createTrajectory(
      ChoreoProject project,
      NonReefPOI nonReefPOI,
      ReefPillar pillar,
      boolean l3l4,
      boolean fromReef,
      int attempt)
      throws IOException {
    Random rand =
        (attempt == 0 ? null : new Random(attempt)); // Seeded with attempt number for repeatability

    ChoreoTrajectory trajectory =
        project.createTrajectory(
            getTrajectoryName(nonReefPOI, pillar, l3l4, fromReef), nonReefPOI.template);
    trajectory.setTimeStep(0.02);
    List<ChoreoWaypoint> waypoints = new ArrayList<>();
    List<ChoreoConstraint> constraints = trajectory.getConstraints();

    List<ReefSide> passedSides = nonReefPOI.passedSides.apply(pillar.getSide());
    Pose2d nonReefPos = nonReefPOI.pose.apply(passedSides != null, l3l4);

    waypoints.add(new ChoreoWaypoint(nonReefPos));

    if (passedSides == null || passedSides.size() < 2) {
      // When passing multiple sides, the first waypoint is far enough in +x so that the trajectory
      // can make it around the preset pieces
      switch (nonReefPOI) {
        case SOURCE_LEFT_LEFT, SOURCE_LEFT_CENTER -> waypoints.add(
            new ChoreoWaypoint(
                new Pose2d(
                    PRESET_PIECE_AVOIDANCE_WAYPOINT.getX(),
                    FieldConstants.FIELD_WIDTH - PRESET_PIECE_AVOIDANCE_WAYPOINT.getY(),
                    Rotation2d.kZero),
                0,
                false,
                false,
                false,
                false));
        case SOURCE_RIGHT_RIGHT, SOURCE_RIGHT_CENTER -> waypoints.add(
            new ChoreoWaypoint(
                new Pose2d(PRESET_PIECE_AVOIDANCE_WAYPOINT, Rotation2d.kZero),
                0,
                false,
                false,
                false,
                false));
        default -> {}
      }
    }

    if (passedSides == null) {
      // Short side

      if (rand != null) {
        waypoints.add(
            new ChoreoWaypoint(
                randShift(PoseUtil.interpolate(nonReefPos, pillar.getPos(), 0.5), rand),
                0,
                false,
                false,
                false,
                false));
      }
    } else {
      // Long side

      for (ReefSide side : passedSides) {
        waypoints.add(
            new ChoreoWaypoint(
                randShift(
                    side.getCenterPos()
                        .transformBy(
                            new Transform2d(
                                -PASS_REEF_PILLAR_TO_SWERVE_CENTER_DIST, 0, Rotation2d.kZero)),
                    rand),
                0,
                false,
                false,
                false,
                false));
      }
    }

    waypoints.add(
        new ChoreoWaypoint(
            pillar
                .getPos()
                .transformBy(
                    new Transform2d(
                        l3l4
                            ? -CoralScore.PILLAR_TO_SWERVE_CENTER_DIST_L3_L4
                            : -CoralScore.PILLAR_TO_SWERVE_CENTER_DIST_L2,
                        0,
                        l3l4 ? Rotation2d.kPi : Rotation2d.kZero))));

    constraints.add(
        new KeepOutCircleChoreoConstraint(
            Integer.MIN_VALUE,
            Integer.MAX_VALUE,
            true,
            Constants2025.FieldConstants.REEF_POS.getX(),
            Constants2025.FieldConstants.REEF_POS.getY(),
            REEF_RADIUS));

    for (PresetPiecesPosition presetPieces : PresetPiecesPosition.values()) {
      constraints.add(
          new KeepOutCircleChoreoConstraint(
              Integer.MIN_VALUE,
              Integer.MAX_VALUE,
              true,
              presetPieces.getPos().getX(),
              presetPieces.getPos().getY(),
              PRESET_PIECES_RADIUS));
    }

    if (fromReef) {
      Collections.reverse(waypoints);
    }

    trajectory.setWaypoints(waypoints);
    trajectory.setConstraints(constraints);
    trajectory.save();
  }

  private static boolean isAcceptable(ChoreoTrajectory trajectory) {
    return trajectory.isGenerated() && trajectory.getGeneratedTime() < MAX_TIME;
  }

  private static Pose2d randShift(Pose2d pose, Random rand) {
    if (rand == null) {
      return pose;
    }
    return new Pose2d(
        pose.getX() + rand.nextDouble(-REATTEMPT_RAND_RADIUS, REATTEMPT_RAND_RADIUS),
        pose.getY() + rand.nextDouble(-REATTEMPT_RAND_RADIUS, REATTEMPT_RAND_RADIUS),
        pose.getRotation());
  }
}
