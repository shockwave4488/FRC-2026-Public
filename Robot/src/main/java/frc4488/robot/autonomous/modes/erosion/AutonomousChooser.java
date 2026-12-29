package frc4488.robot.autonomous.modes.erosion;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.path.PathPlannerPath;
import com.pathplanner.lib.util.FileVersionException;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.InstantCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.StartEndCommand;
import edu.wpi.first.wpilibj2.command.WaitCommand;
import edu.wpi.first.wpilibj2.command.WaitUntilCommand;
import frc4488.lib.autonomous.AutoPIDControllerContainer;
import frc4488.lib.dashboard.gui.DropdownWidget;
import frc4488.lib.math.RobotParameters;
import frc4488.lib.misc.Timed;
import frc4488.lib.sensors.vision.PhotonCamera;
import frc4488.robot.commands.drive.PIDDrive;
import frc4488.robot.commands.erosion.HopperAgitation;
import frc4488.robot.commands.erosion.ShootOnTheMove;
import frc4488.robot.constants.Constants2026;
import frc4488.robot.subsystems.drive.SwerveDrive;
import frc4488.robot.subsystems.erosion.Indexer;
import frc4488.robot.subsystems.erosion.Indexer.IndexerMotorState;
import frc4488.robot.subsystems.erosion.Intake;
import frc4488.robot.subsystems.erosion.Intake.RollerSpeed;
import frc4488.robot.subsystems.erosion.Shooter;
import java.io.IOException;
import java.util.Optional;
import org.json.simple.parser.ParseException;

public class AutonomousChooser {

  private final SwerveDrive swerve;
  private final Intake intake;
  private final Shooter shooter;
  private final Indexer indexer;
  private final PhotonCamera cameras[];
  private final AutoPIDControllerContainer pid;
  public final DropdownWidget<AutonomousMode> widget = new DropdownWidget<>("Auto mode");
  private Command cachedAuto = new InstantCommand();

  private static final double MAX_PID_DRIVE_SPEED = 3.0;
  private static final double MAX_PID_DRIVE_DIST = 0.1;
  private static final double MAX_PID_DRIVE_END_VEL = 0.05;
  private static final double CLIMB_OFFSET_X = 0.015;
  private static final double CLIMB_OFFSET_Y = 0.8506;
  private static final double CLIMB_FIRST_STEP_OFFSET = 0.2;

  public AutonomousChooser(
      SwerveDrive swerve,
      Intake intake,
      Shooter shooter,
      Indexer indexer,
      PhotonCamera cameras[],
      AutoPIDControllerContainer pid,
      RobotParameters params) {
    this.swerve = swerve;
    this.intake = intake;
    this.shooter = shooter;
    this.indexer = indexer;
    this.cameras = cameras;
    this.pid = pid;
    // We aren't flipping the path here because our code maintains an origin based on whichever
    // alliance we are on. PathPlanner's origin is ALWAYS blue, which throws off our pose
    // estimation.
    swerve.configurePathPlanner(params, pid, false);
    registerCommands();

    for (AutonomousMode mode : AutonomousMode.values()) {
      if (mode == AutonomousMode.NOTHING) {
        widget.addDefaultOption(mode.getNiceName(), mode);
      } else {
        widget.addOption(mode.getNiceName(), mode);
      }
    }

    widget.addListener(option -> cacheCommand(option));
  }

  public enum AutonomousMode {
    CENTER_PRELOAD("1. Shoot preload (Center)"),
    CENTER_DEPOT("2. Shoot preload and depot (Center)"),
    COLLECT_CENTER_TWICE_LEFT("3. Collect in center twice left (Trench)"),
    COLLECT_CENTER_NEAR_LEFT("4. Collect in center twice shoot near left (Trench)"),
    COLLECT_CENTER_DEPOT_LEFT("5. Collect in center then in depot (Trench)"),
    COLLECT_CENTER_STEAL_LEFT("6. Collect in center twice steal left (Trench)"),
    COLLECT_CENTER_BUMP_LEFT("7. Collect in center twice bump left (Trench)"),
    CENTER_BUMP_LEFT("8. Shoot preload then go over left bump (Center)"),
    CENTER_BUMP_LEFT_DELAY("9. Shoot preload then go over left bump with 1.5s delay (Center)"),
    COLLECT_CENTER_BEHIND_LEFT(
        "10. Shoot preload behind starting line then collect in center left (Trench)"),
    COLLECT_CENTER_TWICE_RIGHT("11. Collect in center twice right (Trench)"),
    COLLECT_CENTER_NEAR_RIGHT("12. Collect in center twice shoot near right (Trench)"),
    COLLECT_CENTER_STEAL_RIGHT("13. Collect in center twice steal right (Trench)"),
    COLLECT_CENTER_BUMP_RIGHT("14. Collect in center twice bump right (Trench)"),
    CENTER_BUMP_RIGHT("15. Shoot preload then go over right bump (Center)"),
    CENTER_BUMP_RIGHT_DELAY("16. Shoot preload then go over right bump with 1.5s delay (Center)"),
    COLLECT_CENTER_BEHIND_RIGHT(
        "17. Shoot preload behind starting line then collect in center right (Trench)"),
    STRAIGHT("Straight 2 meter test"),
    NOTHING("Do Nothing");

    private final String name;

    private AutonomousMode(String name) {
      this.name = name;
    }

    public String getNiceName() {
      return name;
    }
  }

  private void registerCommands() {
    NamedCommands.registerCommand("intake", getExtendHopperAndIntakeCommand());
    NamedCommands.registerCommand("haltIntake", getHaltIntakeCommand());
    NamedCommands.registerCommand("shootCommandLong", getShootOnTheMoveCommand(5));
    NamedCommands.registerCommand("shootCommandShort", getShootOnTheMoveCommand(3));
    NamedCommands.registerCommand("stopEverything", getStopEverythingCommand());
    NamedCommands.registerCommand(
        "prepClimbLeft",
        getPIDDriveCommand(
            Constants2026.FieldConstants.Tower.CENTER.getPos().plus(new Translation2d(0.1, 1.5))));
    NamedCommands.registerCommand(
        "prepClimbRight",
        getPIDDriveCommand(
            Constants2026.FieldConstants.Tower.CENTER.getPos().plus(new Translation2d(0.1, -1.5))));
    NamedCommands.registerCommand("trenchPoseInitLeft", getTrenchPoseInitCommand(true));
    NamedCommands.registerCommand("trenchPoseInitRight", getTrenchPoseInitCommand(false));
    NamedCommands.registerCommand("prespin", shooter.preSpin(swerve));
  }

  public Command getCenterPreloadAuto() {
    Pose2d pose = new Pose2d(3.68, 4.03, Rotation2d.kZero);

    Command command =
        new SequentialCommandGroup(
            new InstantCommand(
                () -> {
                  swerve.resetOdometry(pose, true);
                }),
            getShootOnTheMoveCommand(3.5),
            getStopEverythingCommand());

    return command;
  }

  public Command getCenterDepotAuto() {
    PathPlannerAuto auto = new PathPlannerAuto("CenterDepotCollect", true);

    auto.addRequirements(swerve.rotationRequirement);

    Command command = new SequentialCommandGroup(getCenterPreloadAuto(), auto);

    return command;
  }

  public Command getCenterBumpAuto(double delay, boolean left) {
    PathPlannerAuto auto = new PathPlannerAuto("CenterBumpCollectRight", left);

    auto.addRequirements(swerve.rotationRequirement);

    Command command =
        new SequentialCommandGroup(
            getCenterPreloadAuto(), new WaitCommand(delay), auto, getShootOnTheMoveCommand(2));

    return command;
  }

  public Command getRightCollectTwiceAuto() {
    PathPlannerAuto auto = new PathPlannerAuto("CollectCenter^2Right", false);

    auto.addRequirements(swerve.rotationRequirement);

    Command command =
        new SequentialCommandGroup(
            new InstantCommand(
                () -> {
                  swerve.resetOdometry(auto.getStartingPose(), true);
                }),
            auto);

    return command;
  }

  public Command getLeftCollectTwiceAuto() {
    PathPlannerAuto auto = new PathPlannerAuto("CollectCenter^2Left", true);

    auto.addRequirements(swerve.rotationRequirement);

    Command command =
        new SequentialCommandGroup(
            new InstantCommand(
                () -> {
                  swerve.resetOdometry(auto.getStartingPose(), true);
                }),
            auto);

    return command;
  }

  public Command getRightCollectNearAuto() {
    PathPlannerAuto auto = new PathPlannerAuto("CollectCenterNearRight", false);

    auto.addRequirements(swerve.rotationRequirement);

    Command command =
        new SequentialCommandGroup(
            new InstantCommand(
                () -> {
                  swerve.resetOdometry(auto.getStartingPose(), true);
                }),
            auto);

    return command;
  }

  public Command getLeftCollectNearAuto() {
    PathPlannerAuto auto = new PathPlannerAuto("CollectCenterNearLeft", true);

    auto.addRequirements(swerve.rotationRequirement);

    Command command =
        new SequentialCommandGroup(
            new InstantCommand(
                () -> {
                  swerve.resetOdometry(auto.getStartingPose(), true);
                }),
            auto);

    return command;
  }

  public Command getRightCollectBumpAuto() {
    PathPlannerAuto auto = new PathPlannerAuto("CollectCenterBumpRight", false);

    auto.addRequirements(swerve.rotationRequirement);

    Command command =
        new SequentialCommandGroup(
            new InstantCommand(
                () -> {
                  swerve.resetOdometry(auto.getStartingPose(), true);
                }),
            auto);

    return command;
  }

  public Command getLeftCollectBumpAuto() {
    PathPlannerAuto auto = new PathPlannerAuto("CollectCenterBumpLeft", true);

    auto.addRequirements(swerve.rotationRequirement);

    Command command =
        new SequentialCommandGroup(
            new InstantCommand(
                () -> {
                  swerve.resetOdometry(auto.getStartingPose(), true);
                }),
            auto);

    return command;
  }

  public Command getRightCollectStealAuto() {
    PathPlannerAuto auto = new PathPlannerAuto("CollectCenterStealRight", false);

    auto.addRequirements(swerve.rotationRequirement);

    Command command =
        new SequentialCommandGroup(
            new InstantCommand(
                () -> {
                  swerve.resetOdometry(auto.getStartingPose(), true);
                }),
            auto);

    return command;
  }

  public Command getLeftCollectStealAuto() {
    PathPlannerAuto auto = new PathPlannerAuto("CollectCenterStealLeft", true);

    auto.addRequirements(swerve.rotationRequirement);

    Command command =
        new SequentialCommandGroup(
            new InstantCommand(
                () -> {
                  swerve.resetOdometry(auto.getStartingPose(), true);
                }),
            auto);

    return command;
  }

  public Command getRightCollectBehindAuto() {
    PathPlannerAuto auto = new PathPlannerAuto("CollectCenterRightBehind", false);

    auto.addRequirements(swerve.rotationRequirement);

    Command command =
        new SequentialCommandGroup(
            new InstantCommand(
                () -> {
                  swerve.resetOdometry(
                      new Pose2d(auto.getStartingPose().getTranslation(), Rotation2d.kCCW_90deg),
                      true);
                }),
            getShootOnTheMoveCommand(3.5),
            getStopEverythingCommand(),
            auto);

    return command;
  }

  public Command getLeftCollectBehindAuto() {
    PathPlannerAuto auto = new PathPlannerAuto("CollectCenterLeftBehind", true);

    auto.addRequirements(swerve.rotationRequirement);

    Command command =
        new SequentialCommandGroup(
            new InstantCommand(
                () -> {
                  swerve.resetOdometry(
                      new Pose2d(auto.getStartingPose().getTranslation(), Rotation2d.kCW_90deg),
                      true);
                }),
            getShootOnTheMoveCommand(3.5),
            getStopEverythingCommand(),
            auto);

    return command;
  }

  public Command getLeftCollectDepotAuto() {
    PathPlannerAuto auto = new PathPlannerAuto("CollectCenterDepotLeft", true);

    auto.addRequirements(swerve.rotationRequirement);

    Command command =
        new SequentialCommandGroup(
            new InstantCommand(
                () -> {
                  swerve.resetOdometry(auto.getStartingPose(), true);
                }),
            auto);

    return command;
  }

  // Default
  public Command getDoNothingCommand() {
    return new InstantCommand();
  }

  // Example auto using paths
  public Command getStraightPath() {
    PathPlannerPath autoPath;
    try {
      autoPath = PathPlannerPath.fromPathFile("Blue-Straight");
    } catch (FileVersionException | IOException | ParseException e) {
      throw new RuntimeException("Failed to read path", e);
    }

    Command followPath =
        new InstantCommand(() -> swerve.resetOdometry(autoPath.getStartingDifferentialPose(), true))
            .andThen(AutoBuilder.followPath(autoPath));

    return followPath;
  }

  public void cacheCommand(AutonomousMode selectedAutoMode) {
    Command autoCommand =
        switch (selectedAutoMode) {
          case CENTER_PRELOAD -> getCenterPreloadAuto();
          case CENTER_DEPOT -> getCenterDepotAuto();
          case COLLECT_CENTER_DEPOT_LEFT -> getLeftCollectDepotAuto();
          case COLLECT_CENTER_TWICE_LEFT -> getLeftCollectTwiceAuto();
          case COLLECT_CENTER_TWICE_RIGHT -> getRightCollectTwiceAuto();
          case COLLECT_CENTER_STEAL_LEFT -> getLeftCollectStealAuto();
          case COLLECT_CENTER_STEAL_RIGHT -> getRightCollectStealAuto();
          case COLLECT_CENTER_BUMP_LEFT -> getLeftCollectBumpAuto();
          case COLLECT_CENTER_BUMP_RIGHT -> getRightCollectBumpAuto();
          case CENTER_BUMP_LEFT -> getCenterBumpAuto(0, true);
          case CENTER_BUMP_RIGHT -> getCenterBumpAuto(0, false);
          case CENTER_BUMP_LEFT_DELAY -> getCenterBumpAuto(1.5, true);
          case CENTER_BUMP_RIGHT_DELAY -> getCenterBumpAuto(1.5, false);
          case COLLECT_CENTER_BEHIND_LEFT -> getLeftCollectBehindAuto();
          case COLLECT_CENTER_BEHIND_RIGHT -> getRightCollectBehindAuto();
          case COLLECT_CENTER_NEAR_LEFT -> getLeftCollectNearAuto();
          case COLLECT_CENTER_NEAR_RIGHT -> getRightCollectNearAuto();
          default -> getDoNothingCommand();
        };
    autoCommand.setName(selectedAutoMode.getNiceName().replaceAll("\\s+", ""));
    cachedAuto = autoCommand;
  }

  public Command getCommand() {
    return cachedAuto.asProxy();
  }

  private Command getExtendHopperAndIntakeCommand() {
    return new WaitCommand(1.3)
        .andThen(
            new StartEndCommand(
                () -> intake.setRollerSpeed(RollerSpeed.HighSpeed),
                () -> {},
                intake.rollerRequirement))
        .alongWith(
            new StartEndCommand(
                () -> intake.hopperPercentOverride(0.2), () -> {}, intake.hopperRequirement));
  }

  private Command getHaltIntakeCommand() {
    return new WaitCommand(0.2)
        .andThen(
            new StartEndCommand(
                () -> intake.setRollerSpeed(RollerSpeed.Off), () -> {}, intake.rollerRequirement));
  }

  private Command getShootOnTheMoveCommand(double timeout) {
    return ShootOnTheMove.create(swerve, shooter, indexer)
        .alongWith(new HopperAgitation(intake))
        .withTimeout(timeout);
  }

  private Command getStopEverythingCommand() {
    return new InstantCommand(
        () -> {
          intake.setRollerSpeed(RollerSpeed.Off);
          shooter.setRPM(0);
          shooter.setHoodPosition(Shooter.HOOD_MINIMUM);
          indexer.setFeederRPM(0);
          indexer.setIndexerMotorState(IndexerMotorState.Off);
        },
        intake.rollerRequirement,
        shooter,
        indexer);
  }

  private Command getPIDDriveCommand(Translation2d target) {
    return PIDDrive.createFinishing(
        swerve, pid, MAX_PID_DRIVE_SPEED, target, MAX_PID_DRIVE_DIST, MAX_PID_DRIVE_END_VEL);
  }

  private Command getTrenchPoseInitCommand(boolean leftSide) {
    PhotonCamera camera = (leftSide) ? cameras[0] : cameras[2];
    return new WaitUntilCommand(() -> camera.hasTargets())
        .andThen(
            new InstantCommand(
                () -> {
                  Optional<Timed<Pose3d>> pose = camera.getRobotPose();

                  if (camera.hasTargets() && pose.isPresent()) {
                    swerve.resetOdometry(pose.get().value().toPose2d(), false);
                  }
                }))
        .withTimeout(0.1);
  }
}
