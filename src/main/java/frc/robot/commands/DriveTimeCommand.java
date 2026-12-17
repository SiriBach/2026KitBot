// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.commands;

import frc.robot.subsystems.DriveSubsystem;
import edu.wpi.first.wpilibj2.command.Command;

public class DriveTimeCommand extends Command {
  private final DriveSubsystem driveSubsystem;
  private final double speed;
  private final double time;
  private long startTime;

  /**
   * Creates a new DriveDistance. This command will drive your your robot for a desired distance at
   * a desired speed.
   *
   * @param speed The speed at which the robot will drive
   * @param time The time for which the robot will drive
   * @param drive The drivetrain subsystem on which this command will run
   */
  public DriveTimeCommand(double speed, double time, DriveSubsystem driveSubsystem) {
    this.speed = speed;
    this.time = time;
    this.driveSubsystem = driveSubsystem;
    addRequirements(driveSubsystem);
  }

  // Called when the command is initially scheduled.
  @Override
  public void initialize() {
    startTime = System.currentTimeMillis();
    driveSubsystem.driveArcade(() -> 0, () -> 0);
  }

  // Called every time the scheduler runs while the command is scheduled.
  @Override
  public void execute() {
    driveSubsystem.driveArcade(() -> speed, () -> 0);
  }

  // Called once the command ends or is interrupted.
  @Override
  public void end(boolean interrupted) {
    driveSubsystem.driveArcade(() -> 0, () -> 0);
  }

  // Returns true when the command should end.
  @Override
  public boolean isFinished() {
    return System.currentTimeMillis() - startTime >= time * 1000;
  }
}
