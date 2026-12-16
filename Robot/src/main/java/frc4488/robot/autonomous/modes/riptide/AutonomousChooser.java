package frc4488.robot.autonomous.modes.riptide;

import com.google.gson.Gson;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.path.PathPlannerPath;
import edu.umd.cs.findbugs.annotations.SuppressFBWarnings;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.Filesystem;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import frc4488.lib.autonomous.AutoPIDControllerContainer;
import frc4488.lib.dashboard.gui.DropdownWidget;
import frc4488.lib.dashboard.gui.FieldWidget;
import frc4488.lib.dashboard.gui.GroupWidget;
import frc4488.lib.logging.LogLevel;
import frc4488.lib.logging.LogManager;
import frc4488.lib.logging.LoggingUtil;
import frc4488.lib.math.RobotParameters;
import frc4488.robot.commands.riptide.CoralIntake;
import frc4488.robot.commands.riptide.CoralScore;
import frc4488.robot.constants.Constants2025;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefHeight;
import frc4488.robot.constants.Constants2025.FieldConstants.ReefPillar;
import frc4488.robot.constants.Constants2025.FieldConstants.SourcePosition;
import frc4488.robot.constants.Constants2025.FieldConstants.StartPosition;
import frc4488.robot.subsystems.drive.SwerveDrive;
import frc4488.robot.subsystems.riptide.Arm;
import frc4488.robot.subsystems.riptide.Manipulator;
import java.io.File;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;

public class AutonomousChooser {

  private final SwerveDrive swerve;
  private final Arm arm;
  private final Manipulator manipulator;
  private final LogManager logger;
  private final DropdownWidget<AutoPath> paths;
  private final AutoPIDControllerContainer pids;
  private final AutoPIDControllerContainer finePids;
  private AutoPath manualPath;

  public AutonomousChooser(
      SwerveDrive swerve,
      Arm arm,
      Manipulator manipulator,
      AutoPIDControllerContainer pids,
      AutoPIDControllerContainer finePids,
      RobotParameters params,
      LogManager logger) {
    this.swerve = swerve;
    this.arm = arm;
    this.manipulator = manipulator;
    this.logger = logger;
    this.pids = pids;
    this.finePids = finePids;
    this.paths = new DropdownWidget<>("Preset Path");

    List<File> pathFolders = new ArrayList<>();
    pathFolders.add(Filesystem.getDeployDirectory());
    for (File root : File.listRoots()) {
      pathFolders.add(root);
    }
    if (RobotBase.isSimulation()) {
      pathFolders.add(new File(Filesystem.getOperatingDirectory(), "simulation"));
    }

    paths.addOption("<none>", null);
    paths.setSelected("<none>");
    for (File pathFolder : pathFolders) {
      File[] autoPathFiles =
          new File(pathFolder, "autos")
              .listFiles((dir, name) -> name.endsWith(".reefscapeAutoPath"));
      if (autoPathFiles == null) {
        continue;
      }
      for (File autoPathFile : autoPathFiles) {
        AutoPath.readFromFile(autoPathFile, logger.getMainLog())
            .ifPresent(
                autoPath ->
                    paths.addOption(
                        autoPathFile
                            .getName()
                            .substring(0, autoPathFile.getName().lastIndexOf('.')),
                        autoPath));
      }
    }
    paths.addListener(autoPath -> generatePath());

    swerve.configurePathPlanner(params, pids, false);
  }

  @SuppressFBWarnings("FL_FLOATS_AS_LOOP_COUNTERS")
  public void addFieldButtons(FieldWidget widget) {
    for (StartPosition startPos : StartPosition.values()) {
      widget.addButton(
          startPos.name(),
          startPos.getPos(false, false).getTranslation(),
          false,
          () -> {
            manualPath = new AutoPath(startPos);
            generatePath();
          });
    }

    for (ReefPillar pillar : ReefPillar.values()) {
      for (boolean l4 : new boolean[] {false, true}) {
        Translation2d pos =
            pillar
                .getPos()
                .getTranslation()
                .minus(Constants2025.FieldConstants.REEF_POS)
                .times(l4 ? 2.5 : 2)
                .plus(Constants2025.FieldConstants.REEF_POS);
        widget.addButton(
            pillar.name() + (l4 ? " L4" : " L2"),
            pos,
            true,
            () -> {
              if (manualPath != null
                  && manualPath.pillars().size() == manualPath.sources().size()) {
                manualPath.pillars().add(pillar);
                manualPath.levels().add(l4 ? 4 : 2);
                generatePath();
              }
            });
      }
    }

    for (SourcePosition sourcePos : SourcePosition.values()) {
      widget.addButton(
          sourcePos.name(),
          sourcePos.getPos().getTranslation(),
          false,
          () -> {
            if (manualPath != null
                && manualPath.sources().size() == manualPath.pillars().size() - 1) {
              manualPath.sources().add(sourcePos);
              generatePath();
            }
          });
    }
  }

  public void addPresetDropdown(GroupWidget group) {
    group.addWidget(paths);
  }

  public AutoPath getAutoPath() {
    return paths.getSelected() == null ? manualPath : paths.getSelected();
  }

  private Command generatePath() {
    AutoPath autoPath = getAutoPath();

    autoPath = recordAutoPath(autoPath);

    if (autoPath == null || autoPath.pillars().isEmpty()) {
      swerve.getField().getObject("[Trajectory] Auto").setPoses();
      return null;
    }

    List<String> waypoints = new ArrayList<>();
    List<Pose2d> poses = new ArrayList<>();
    List<Command> commands = new ArrayList<>();
    String startPos;

    // Get a list of all places to move to
    for (int i = 0; i < autoPath.pillars().size(); i++) {
      waypoints.add(
          autoPath.pillars().get(i).name() + (autoPath.levels().get(i) == 2 ? "_L1_L2" : "_L3_L4"));
      if (i < autoPath.sources().size()) {
        waypoints.add("SOURCE_" + autoPath.sources().get(i).name());
      }
    }

    // Calculate each path
    startPos = "START_" + autoPath.start().name();
    for (String waypoint : waypoints) {
      PathPlannerPath path;
      try {
        // path = PathPlannerPath.fromChoreoTrajectory(startPos + "_to_" + waypoint);
        path = PathPlannerPath.fromPathFile(startPos + "_to_" + waypoint);
      } catch (IOException e) {
        path = null;
      } catch (org.json.simple.parser.ParseException e) {
        path = null;
      }
      if (path == null) {
        swerve.getField().getObject("[Trajectory] Auto").setPoses();
        return new InstantCommand();
      }
      path.preventFlipping = true;
      poses.addAll(path.getPathPoses());
      if (commands.isEmpty()) {
        Pose2d startPose = path.getStartingHolonomicPose().get();
        commands.add(new InstantCommand(() -> swerve.resetOdometry(startPose)));
      }
      commands.add(AutoBuilder.followPath(path).raceWith(manipulator.stopCommand()));

      if (waypoint.charAt(waypoint.length() - 1) == '2') {
        commands.add(
            CoralScore.autoScore(
                swerve,
                arm,
                manipulator,
                finePids,
                ReefPillar.valueOf(String.valueOf(waypoint.charAt(0))),
                ReefHeight.L2));
        commands.add(arm.moveTo(Arm.Position.HP_INTAKE, false).until(() -> arm.isNearTarget()));
      } else if (waypoint.charAt(waypoint.length() - 1) == '4') {
        commands.add(
            CoralScore.autoScore(
                swerve,
                arm,
                manipulator,
                finePids,
                ReefPillar.valueOf(String.valueOf(waypoint.charAt(0))),
                ReefHeight.L4));
        commands.add(arm.moveTo(Arm.Position.HP_INTAKE, false).until(() -> arm.isNearTarget()));
      } else {
        commands.add(
            CoralIntake.autoIntake(
                swerve, arm, manipulator, SourcePosition.valueOf(waypoint.substring(7)), pids));
      }

      startPos = waypoint;
    }

    swerve.getField().getObject("[Trajectory] Auto").setPoses(poses);
    return new SequentialCommandGroup(commands.toArray(Command[]::new))
        .withName("Autonomous Command Group");
  }

  public Command getCommand() {
    Command command = generatePath();

    if (command == null) {
      logger.getMainLog().println(LogLevel.INFO, "No auto");
      return new InstantCommand();
    }

    StringBuilder pathStr = new StringBuilder("Auto (");
    pathStr.append(paths.getSelectedKey());
    pathStr.append("): ");
    pathStr.append(getAutoPath());
    logger.getMainLog().println(LogLevel.INFO, pathStr.toString());

    return command;
  }

  private AutoPath recordAutoPath(AutoPath autoPath) {
    Gson gson = new Gson();
    return gson.fromJson(LoggingUtil.record("auto", gson.toJson(autoPath)), AutoPath.class);
  }
}
