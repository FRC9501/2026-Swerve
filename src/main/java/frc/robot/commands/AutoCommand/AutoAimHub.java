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
public class AutoAimHub extends Command {
  private final SwerveSubsystem m_SwerveSubsystem;
  private final ConveyorSubsystem m_ConveyorSubsystem;
  private final IntakeSubsystem m_IntakeSubsystem;
  private final ShooterSubsystem m_ShooterSubsystem;
  private boolean indexerReady;
  /** Creates a new AimHub. */
  public AutoAimHub(SwerveSubsystem m_SwerveSubsystem, ConveyorSubsystem conveyorSubsystem, IntakeSubsystem intakeSubsystem, ShooterSubsystem shooterSubsystem) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.m_SwerveSubsystem = m_SwerveSubsystem;
    this.m_ConveyorSubsystem = conveyorSubsystem;
    this.m_IntakeSubsystem = intakeSubsystem;
    this.m_ShooterSubsystem = shooterSubsystem;
    addRequirements(m_SwerveSubsystem, m_ConveyorSubsystem, m_IntakeSubsystem, m_ShooterSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    indexerReady = false;
    m_IntakeSubsystem.intakeFuel_Pivot();
    m_IntakeSubsystem.intake_Wheel();
    if(m_SwerveSubsystem.outOfAllianceZone()) {
      LEDConstants.shootHome = true;
      m_ShooterSubsystem.setAngleOfElevationToHome();
      m_ShooterSubsystem.shootHome_Shooter();
    }else {
      LEDConstants.shootHUB = true;
      m_ShooterSubsystem.setAngleOfElevation();
      m_ShooterSubsystem.shoot_Shooter();
    }
    LEDConstants.ledFlag = true;
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    if(!m_SwerveSubsystem.arriveAimHubRotation()) {
      m_SwerveSubsystem.aimHubRotation_Auto();
    }else {
      m_SwerveSubsystem.stopWithX();
    }
    if(m_ShooterSubsystem.elevationArriveSetpoint() && (m_ShooterSubsystem.readyShoot_Shooter_Left() || m_ShooterSubsystem.readyShoot_Shooter_Right())) {
      m_ShooterSubsystem.pull_Indexer();
      if(m_ShooterSubsystem.readyShoot_Indexer()) {
        m_ConveyorSubsystem.run_Wheel();
      }
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_SwerveSubsystem.stopWithX();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
