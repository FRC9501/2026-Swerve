// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands.AutoCommand;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.Constants.LEDConstants;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;
import frc.robot.subsystems.SwerveSubsystem;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class AutoPushShooter extends Command {
  /** Creates a new AutoPushShooter. */
  private final SwerveSubsystem m_SwerveSubsystem;
  private final IntakeSubsystem m_IntakeSubsystem;
  private final ShooterSubsystem m_ShooterSubsystem;
  private final ConveyorSubsystem m_ConveyorSubsystem;
  public AutoPushShooter(SwerveSubsystem swerveSubsystem, IntakeSubsystem intakeSubsystem, ShooterSubsystem shooterSubsystem, ConveyorSubsystem conveyorSubsystem) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.m_ConveyorSubsystem = conveyorSubsystem;
    this.m_IntakeSubsystem = intakeSubsystem;
    this.m_ShooterSubsystem = shooterSubsystem;
    this.m_SwerveSubsystem = swerveSubsystem;
    addRequirements(m_ConveyorSubsystem, m_IntakeSubsystem, m_ShooterSubsystem, m_SwerveSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    LEDConstants.shootHUB = true;
    LEDConstants.ledFlag = true;
    m_ShooterSubsystem.pull_Indexer();
    m_ConveyorSubsystem.run_Wheel();
    m_SwerveSubsystem.stopWithX();
    m_IntakeSubsystem.intake_Wheel();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    if(m_IntakeSubsystem.arriveIn()) {
      m_IntakeSubsystem.intakeFuel_Pivot();
    }else {
      m_IntakeSubsystem.pushFuel_Auto();
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_ConveyorSubsystem.stop_Wheel();
    m_IntakeSubsystem.intakeFuel_Pivot();
    m_IntakeSubsystem.stop_Wheel();
    m_ShooterSubsystem.stop_Indexer();
    m_ShooterSubsystem.stop_Shooter();
    m_SwerveSubsystem.drive(0, 0, 0, false);
    LEDConstants.shootHUB = true;
    LEDConstants.ledFlag = true;
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
