// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj.RobotState;
import edu.wpi.first.wpilibj2.command.sysid.SysIdRoutine;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.Autos;
import frc.robot.commands.ExampleCommand;
import frc.robot.commands.Drive.DriveCommand;
import frc.robot.subsystems.ExampleSubsystem;
import frc.robot.subsystems.Drive.DriveSubsystem;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final DriveSubsystem drive = new DriveSubsystem();
  private final ExampleSubsystem m_exampleSubsystem = new ExampleSubsystem();

  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    // Configure the trigger bindings
    configureBindings();

    drive.setDefaultCommand(new DriveCommand(drive,() -> -m_driverController.getLeftY(),() -> -m_driverController.getLeftX(),() -> -m_driverController.getRightX())
    );
  }

  /**
   * Use this method to define your trigger->command mappings. Triggers can be created via the
   * {@link Trigger#Trigger(java.util.function.BooleanSupplier)} constructor with an arbitrary
   * predicate, or via the named factories in {@link
   * edu.wpi.first.wpilibj2.command.button.CommandGenericHID}'s subclasses for {@link
   * CommandXboxController Xbox}/{@link edu.wpi.first.wpilibj2.command.button.CommandPS4Controller
   * PS4} controllers or {@link edu.wpi.first.wpilibj2.command.button.CommandJoystick Flight
   * joysticks}.
   */
  private void configureBindings() {
    // SysId is only available in enabled Test mode. Hold Back plus one button.
    Trigger sysIdMode = new Trigger(() -> RobotState.isTest() && RobotState.isEnabled());
    Trigger sysIdHeld = m_driverController.back().and(sysIdMode);
    sysIdHeld.and(m_driverController.a())
        .whileTrue(drive.sysIdQuasistatic(SysIdRoutine.Direction.kForward));
    sysIdHeld.and(m_driverController.b())
        .whileTrue(drive.sysIdQuasistatic(SysIdRoutine.Direction.kReverse));
    sysIdHeld.and(m_driverController.x())
        .whileTrue(drive.sysIdDynamic(SysIdRoutine.Direction.kForward));
    sysIdHeld.and(m_driverController.y())
        .whileTrue(drive.sysIdDynamic(SysIdRoutine.Direction.kReverse));
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`
    new Trigger(m_exampleSubsystem::exampleCondition)
        .onTrue(new ExampleCommand(m_exampleSubsystem));
      
    m_driverController.start().and(() -> !RobotState.isTest()).onTrue(drive.runOnce(drive::resetGyro).ignoringDisable(true)
);

    // Schedule `exampleMethodCommand` when the Xbox controller's B button is pressed,
    // cancelling on release.
    m_driverController.b().and(() -> !RobotState.isTest())
        .whileTrue(m_exampleSubsystem.exampleMethodCommand());
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   */
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return Autos.exampleAuto(m_exampleSubsystem);
  }
}
