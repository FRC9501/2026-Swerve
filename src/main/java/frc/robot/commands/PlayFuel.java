// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import java.util.function.BooleanSupplier;

import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.ConveyorSubsystem;
import frc.robot.subsystems.IntakeSubsystem;
import frc.robot.subsystems.ShooterSubsystem;

/* You should consider using the more terse Command factories API instead https://docs.wpilib.org/en/stable/docs/software/commandbased/organizing-command-based.html#defining-commands */
public class PlayFuel extends Command {
  /** Creates a new PlayFuel. */
  private final IntakeSubsystem m_IntakeSubsystem;
  private final ShooterSubsystem m_ShooterSubsystem;
  private final ConveyorSubsystem m_ConveyorSubsystem;
  private BooleanSupplier ifPushFunc;
  private boolean ifPush;
  private boolean ifIndexer;
  public PlayFuel(IntakeSubsystem intakeSubsystem, ShooterSubsystem shooterSubsystem, ConveyorSubsystem conveyorSubsystem, BooleanSupplier ifPushFunc) {
    // Use addRequirements() here to declare subsystem dependencies.
    this.m_IntakeSubsystem = intakeSubsystem;
    this.m_ShooterSubsystem = shooterSubsystem;
    this.m_ConveyorSubsystem = conveyorSubsystem;
    this.ifPushFunc = ifPushFunc;
    addRequirements(m_IntakeSubsystem, m_ShooterSubsystem, m_ConveyorSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    ifIndexer = false;
    ifPush = false;
    m_ShooterSubsystem.setShooter();
    m_ShooterSubsystem.setHood();
    m_IntakeSubsystem.intakeFuel_Pivot();
    m_IntakeSubsystem.intake_Wheel();
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    ifPush = ifPushFunc.getAsBoolean();
    if(ifPush)  m_IntakeSubsystem.primitive_Pivot();
    else m_IntakeSubsystem.intakeFuel_Pivot();
    if((m_ShooterSubsystem.readyShoot_Shooter_Left() || m_ShooterSubsystem.readyShoot_Shooter_Right()) && m_ShooterSubsystem.elevationArriveSetpoint()) {
      m_ShooterSubsystem.pull_Indexer();
    }
    if(m_ShooterSubsystem.readyShoot_Indexer()) {
      ifIndexer = true;
    }
    if (ifIndexer) {
      m_ConveyorSubsystem.run_Wheel();
    }
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    m_IntakeSubsystem.intakeFuel_Pivot();
    m_IntakeSubsystem.stop_Wheel();
    m_ShooterSubsystem.stop_Indexer();
    m_ShooterSubsystem.stop_Shooter();
    m_ShooterSubsystem.primitiveAngleOfElevation();
    m_ConveyorSubsystem.stop_Wheel();
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return false;
  }
}
