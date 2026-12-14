// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.OperatorConstants;
import frc.robot.commands.Autos;
import frc.robot.commands.ExampleCommand;
import frc.robot.subsystems.DriveSubsystem;
import frc.robot.subsystems.ExampleSubsystem;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
  // The robot's subsystems and commands are defined here...
  private final ExampleSubsystem m_exampleSubsystem = new ExampleSubsystem();

  // Replace with CommandPS4Controller or CommandJoystick if needed
  private final CommandXboxController m_driverController =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  private final SlewRateLimiter m_turnLimiter = 
    new SlewRateLimiter(Constants.DriveConstants.kTurnSlewRate);

  private double m_prevForward = 0.0;

  private final DriveSubsystem m_drive;



  /** The container for the robot. Contains subsystems, OI devices, and commands. */
  public RobotContainer() {
    m_drive = new DriveSubsystem();
    
    // Configure the trigger bindings
    configureBindings();

    m_drive.setDefaultCommand(
      new RunCommand(
        () -> {
          double forward = 
            m_driverController.getHID().getRightTriggerAxis()
            - m_driverController.getHID().getLeftTriggerAxis();
          double turn = m_driverController.getHID().getRightX();

          forward = 
            MathUtil.applyDeadband(forward, Constants.DriveConstants.kDeadband)
              * Constants.DriveConstants.kMaxOutput;
          double forwardDelta = forward - m_prevForward;
          double forwardLimit = (Math.abs(forward) < Math.abs(m_prevForward))
            ? Constants.DriveConstants.kForwardDecelSlewRate * 0.02
            : Constants.DriveConstants.kForwardAccelSlewRate * 0.02;
          forward = m_prevForward + MathUtil.clamp(forwardDelta, -forwardLimit, forwardLimit);
          m_prevForward = forward;

          turn = 
            MathUtil.applyDeadband(turn, Constants.DriveConstants.kDeadband)
              * Constants.DriveConstants.kTurnMaxOutput;
          turn = m_turnLimiter.calculate(turn);

          m_drive.arcadeDrive(forward, turn);
        },
      m_drive));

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
    // Schedule `ExampleCommand` when `exampleCondition` changes to `true`
    /* new Trigger(m_exampleSubsystem::exampleCondition)
        .onTrue(new ExampleCommand(m_exampleSubsystem));
    */

    // Schedule `exampleMethodCommand` when the Xbox controller's B button is pressed,
    // cancelling on release.
    /* m_driverController.b().whileTrue(m_exampleSubsystem.exampleMethodCommand());
    */
  }

  /**
   * Use this to pass the autonomous command to the main {@link Robot} class.
   *
   * @return the command to run in autonomous
   *
  public Command getAutonomousCommand() {
    // An example command will be run in autonomous
    return Autos.exampleAuto(m_exampleSubsystem);
  }
  */
}
