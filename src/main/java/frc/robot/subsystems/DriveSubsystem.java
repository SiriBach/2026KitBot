// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import java.util.function.DoubleSupplier;

import com.revrobotics.PersistMode;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.wpilibj.drive.DifferentialDrive;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

// import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.networktables.NetworkTable;
import edu.wpi.first.networktables.NetworkTableInstance;

public class DriveSubsystem extends SubsystemBase {
  /** Creates a new DriveSubsystem. */

  // TO DO: need to store in constants file for easy access and to avoid magic numbers
  private static final int LEFT_LEADER_CAN_ID = 1;
  private static final int LEFT_FOLLOWER_CAN_ID = 2;
  private static final int RIGHT_LEADER_CAN_ID = 3;
  private static final int RIGHT_FOLLOWER_CAN_ID = 4;
  private static final int DRIVE_MOTOR_CURRENT_LIMIT = 60; // in amps

  private final SparkMax leftLeader;
  private final SparkMax leftFollower;
  private final SparkMax rightLeader;
  private final SparkMax rightFollower;

  private final DifferentialDrive diffDrive;

  private NetworkTable dashboardTable;

  public DriveSubsystem() {

    // Get the default NetworkTable instance
    // Connect to the "Elastic" table (Elastic Dashboard listens here)
    NetworkTableInstance inst = NetworkTableInstance.getDefault();
    dashboardTable = inst.getTable("Elastic");

    // create brushless motors for drive (we're using NEOs)
    leftLeader = new SparkMax(LEFT_LEADER_CAN_ID, MotorType.kBrushless);
    leftFollower = new SparkMax(LEFT_FOLLOWER_CAN_ID, MotorType.kBrushless);
    rightLeader = new SparkMax(RIGHT_LEADER_CAN_ID, MotorType.kBrushless);
    rightFollower = new SparkMax(RIGHT_FOLLOWER_CAN_ID, MotorType.kBrushless);

    // set up differential drive class
    diffDrive = new DifferentialDrive(leftLeader, rightLeader);

    // Set can timeout. Because this project only sets parameters once on
    // construction, the timeout can be long without blocking robot operation. Code
    // which sets or gets parameters during operation may need a shorter timeout.
    leftLeader.setCANTimeout(250);
    rightLeader.setCANTimeout(250);
    leftFollower.setCANTimeout(250);
    rightFollower.setCANTimeout(250);

    // Create the configurations to apply to motors.
    // Voltage compensation helps the robot perform more similarly on different
    // battery voltages (at the cost of a little bit of top speed on a fully charged
    // battery).
    // The current limit helps prevent trippingbreakers.
    // set up followers and leaders for the drivetrain, and invert the left side
    SparkMaxConfig leftLeaderConfig = new SparkMaxConfig();
    leftLeaderConfig.inverted(false);
    leftLeaderConfig.voltageCompensation(12);
    leftLeaderConfig.smartCurrentLimit(DRIVE_MOTOR_CURRENT_LIMIT);
    leftLeader.configure(leftLeaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    SparkMaxConfig leftFollowerConfig = new SparkMaxConfig();
    leftFollowerConfig.follow(leftLeader);
    leftFollowerConfig.inverted(false);
    leftFollowerConfig.voltageCompensation(12);
    leftFollowerConfig.smartCurrentLimit(DRIVE_MOTOR_CURRENT_LIMIT);
    leftFollower.configure(leftFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    SparkMaxConfig rightLeaderConfig = new SparkMaxConfig();
    rightLeaderConfig.inverted(true);
    rightLeaderConfig.voltageCompensation(12);
    rightLeaderConfig.smartCurrentLimit(DRIVE_MOTOR_CURRENT_LIMIT);
    rightLeader.configure(rightLeaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    SparkMaxConfig rightFollowerConfig = new SparkMaxConfig();
    rightFollowerConfig.follow(rightLeader);
    rightFollowerConfig.inverted(true);
    rightFollowerConfig.voltageCompensation(12);
    rightFollowerConfig.smartCurrentLimit(DRIVE_MOTOR_CURRENT_LIMIT);
    rightFollower.configure(rightFollowerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
  }

  @Override
  public void periodic() {
    // This method will be called once per scheduler run
    dashboardTable.getEntry("Left Leader Speed").setDouble(leftLeader.get());
    dashboardTable.getEntry("Right Leader Speed").setDouble(rightLeader.get());
  }

  @Override
  public void simulationPeriodic() {
    // This method will be called once per scheduler run during simulation
  }

  // Command factory to create command to drive the robot with joystick inputs.
  public Command driveArcade(DoubleSupplier xSpeed, DoubleSupplier zRotation) {
    return this.run(
        () -> diffDrive.arcadeDrive(xSpeed.getAsDouble(), zRotation.getAsDouble(), true));
  }

}
