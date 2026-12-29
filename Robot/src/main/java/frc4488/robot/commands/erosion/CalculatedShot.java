package frc4488.robot.commands.erosion;

import edu.wpi.first.wpilibj2.command.ParallelRaceGroup;

// TODO: after Indexer is ready and tested work can begin on CalculatedShot command

public class CalculatedShot extends ParallelRaceGroup {
  //   public static final int MIN_HAS_TARGET_CYCLES = 8;

  // public CalculatedShot(
  //     Shooter shooter,
  //     // Indexer conveyor,
  //     // SmartPCM compressor,
  //     SwerveDrive swerve,
  //     double rotationMultiplier,
  //     HeadingRotation headingCommand,
  //     DoneCycleCommand<VisionAlignToTarget> alignToTarget) {

  //   DoneCycleCommand<?> spinFlywheel =
  //       new DoneCycleCommand<>(
  //               new SpinFlywheel(
  //                   shooter,
  //                   // limelight,
  //                   conveyor.getIndexerStates()::getFlywheelBeamBreak,
  //                   swerve::getOdometry,
  //                   true,
  //                   true),
  //               false)

  // .withDoneCycles(DoneCycleMachine.fromSupplier(shooter::hoodReady).withName("hoodReady"))
  // .withDoneCycles(shooter.flywheelVelocityMachine);

  //   // addCommands(
  //   //     LogCommand.arrayOf(
  //   //         this,
  //   //         LogCommand.parallel(spinFlywheel),
  //   //         LogCommand.sequence(
  //   //             turnToHubCommand,
  //   //             headingCommand,
  //   //             LogCommand.race(
  //   //                 alignToTarget,
  //   //                 LogCommand.sequence(
  //   //                     new WaitUntilCommand(
  //   //                         () -> alignToTarget.isReady() && spinFlywheel.isReady()),
  //   //                     new IndexerAdvance2(conveyor))))));
  // }
}
