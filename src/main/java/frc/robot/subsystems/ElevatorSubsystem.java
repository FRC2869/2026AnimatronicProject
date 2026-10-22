// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.RelativeEncoder;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkBase.PersistMode;
import com.revrobotics.spark.SparkBase.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.ClosedLoopConfig.FeedbackSensor;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;
import com.revrobotics.spark.config.SparkMaxConfig;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants;
import frc.robot.Constants.ElevatorConstants;

/**
 * Two-motor elevator using SPARK MAX controllers and NEO motors.
 *
 * Position units: motor rotations.
 *
 * IMPORTANT:
 * This subsystem assumes the elevator starts at the bottom, where the
 * encoder is zeroed. Only zero the encoder when the elevator is fully down.
 */
public class ElevatorSubsystem extends SubsystemBase {

  private final SparkMax leaderMotor;
  private final SparkMax followerMotor;
  private final SparkClosedLoopController closedLoopController;
  private final RelativeEncoder encoder;

  private double targetPosition = 0.0;
  private boolean holdingTarget = false;
  private boolean brakeEnabled = true;
  private boolean homed = false;

  // Dashboard tuning
  private double kP = ElevatorConstants.kP;
  private double kI = ElevatorConstants.kI;
  private double kD = ElevatorConstants.kD;
  private double kG = ElevatorConstants.kG;

  public ElevatorSubsystem() {
    leaderMotor = new SparkMax(
        Constants.MotorIDs.elevator,
        MotorType.kBrushless);

    followerMotor = new SparkMax(
        Constants.MotorIDs.elevatorFollow,
        MotorType.kBrushless);

    encoder = leaderMotor.getEncoder();
    closedLoopController = leaderMotor.getClosedLoopController();

    // Leader configuration
    SparkMaxConfig leaderConfig = new SparkMaxConfig();

    leaderConfig
        .inverted(false)
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(ElevatorConstants.currentLimit);

    leaderConfig.encoder
        .positionConversionFactor(1.0)
        .velocityConversionFactor(1.0);

    leaderConfig.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(kP, kI, kD)
        .outputRange(
            ElevatorConstants.maxDownOutput,
            ElevatorConstants.maxUpOutput);

    leaderConfig.softLimit
        .forwardSoftLimit(ElevatorConstants.maxPosition)
        .forwardSoftLimitEnabled(true)
        .reverseSoftLimit(ElevatorConstants.minPosition)
        .reverseSoftLimitEnabled(true);

    leaderMotor.configure(
        leaderConfig,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    // Follower runs opposite the leader.
    SparkMaxConfig followerConfig = new SparkMaxConfig();

    followerConfig
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(ElevatorConstants.currentLimit)
        .follow(leaderMotor, true);

    followerMotor.configure(
        followerConfig,
        ResetMode.kResetSafeParameters,
        PersistMode.kPersistParameters);

    // Assumes the elevator is physically at the bottom on startup.
    encoder.setPosition(0.0);
    targetPosition = 0.0;

    if (ElevatorConstants.tuning) {
      SmartDashboard.putNumber("Elevator/kP", kP);
      SmartDashboard.putNumber("Elevator/kI", kI);
      SmartDashboard.putNumber("Elevator/kD", kD);
      SmartDashboard.putNumber("Elevator/kG", kG);
    }
  }

  // ----------------------------------------------------------------
  // Commands
  // ----------------------------------------------------------------

  /** Move to a position and continue holding it after the command ends. */
  public Command goToPositionCommand(double position) {
    return runOnce(() -> setTargetPosition(position))
        .andThen(Commands.waitUntil(this::isAtTarget))
        .withName("Elevator to " + position);
  }

  /** Move to the floor, home gently, and zero the encoder. */
  public Command goToFloorCommand() {
    return goToPositionCommand(ElevatorConstants.floorPosition)
        .andThen(homeCommand())
        .withName("Elevator to floor");
  }

  /** Run manually while scheduled, then hold the current position. */
  public Command manualCommand(double speed) {
    return run(() -> setManualSpeed(speed))
        .finallyDo(interrupted -> holdPosition())
        .withName("Elevator manual");
  }

  /**
   * Sweeps the elevator slowly all the way up, then all the way down, over and over
   * at manual speed until the command is cancelled. Then holds the current position.
   * Meant to be started/stopped from a dashboard button (see RobotContainer).
   */
  public Command sweepCommand() {
    Command up = run(() -> setManualSpeed(ElevatorConstants.manualSpeed))
        .until(() -> getPosition()
            >= ElevatorConstants.maxPosition - ElevatorConstants.sweepEndMargin);

    Command down = run(() -> setManualSpeed(-ElevatorConstants.manualSpeed))
        .until(() -> getPosition() <= ElevatorConstants.bottomedPosition);

    return up.andThen(down)
        .repeatedly()
        .finallyDo(interrupted -> holdPosition())
        .withName("Elevator sweep");
  }

  /** Zero the encoder; only use when physically at the bottom. */
  public Command zeroEncoderCommand() {
    return runOnce(this::zeroEncoder)
        .ignoringDisable(true)
        .withName("Elevator zero");
  }

  private Command homeCommand() {
    return runOnce(this::startHoming)
        .andThen(run(this::runHoming).until(() -> homed))
        .finallyDo(interrupted -> {
          if (homed) {
            zeroEncoder();
          }
          holdPosition();
        })
        .withName("Elevator homing");
  }

  // ----------------------------------------------------------------
  // Position control
  // ----------------------------------------------------------------

  /** Set a target in motor rotations. */
  public void setTargetPosition(double position) {
    setBrake(true);
    targetPosition = clampToTravel(position);
    holdingTarget = true;
  }

  /** Adjust the target by a relative amount in motor rotations. */
  public void moveTarget(double delta) {
    setBrake(true);
    targetPosition = clampToTravel(targetPosition + delta);
    holdingTarget = true;
  }

  /** Stop at the current measured position and hold it. */
  public void holdPosition() {
    setBrake(true); // homing may have left the motors in coast
    targetPosition = clampToTravel(getPosition());
    holdingTarget = true;
  }

  public double getTargetPosition() {
    return targetPosition;
  }

  public double getPosition() {
    return encoder.getPosition();
  }

  public boolean isAtTarget() {
    return Math.abs(getPosition() - targetPosition)
        < ElevatorConstants.error;
  }

  private static double clampToTravel(double position) {
    return MathUtil.clamp(
        position,
        ElevatorConstants.minPosition,
        ElevatorConstants.maxPosition);
  }

  // ----------------------------------------------------------------
  // Manual control
  // ----------------------------------------------------------------

  /** Open-loop output from -1.0 to 1.0. */
  public void setManualSpeed(double speed) {
    setBrake(true);
    holdingTarget = false;
    leaderMotor.set(MathUtil.clamp(speed, -1.0, 1.0));
  }

  public void zeroEncoder() {
    encoder.setPosition(0.0);
    targetPosition = 0.0;
    holdingTarget = true;
  }

  // ----------------------------------------------------------------
  // Homing
  // ----------------------------------------------------------------

  private void startHoming() {
    homed = false;
    holdingTarget = false;
    setBrake(false);
  }

  /** Slowly move down until near the bottom or a stall is detected. */
  private void runHoming() {
    holdingTarget = false;

    boolean stillAboveBottom =
        getPosition() > ElevatorConstants.bottomedPosition;

    boolean stalled =
        getCurrent() >= ElevatorConstants.stallDetectCur;

    if (stillAboveBottom && !stalled) {
      leaderMotor.set(-Math.abs(ElevatorConstants.bottomingSpeed));
      SmartDashboard.putString("Elevator/state", "homing");
    } else {
      leaderMotor.set(0.0);
      setBrake(true);
      homed = true;
      SmartDashboard.putString("Elevator/state", "homed");
    }
  }

  // ----------------------------------------------------------------
  // Motor configuration and telemetry
  // ----------------------------------------------------------------

  public double getCurrent() {
    return leaderMotor.getOutputCurrent();
  }

  /** Change brake/coast mode without resetting other motor settings. */
  private void setBrake(boolean enabled) {
    if (enabled == brakeEnabled) {
      return;
    }

    brakeEnabled = enabled;

    SparkMaxConfig idleOnly = new SparkMaxConfig();
    idleOnly.idleMode(enabled ? IdleMode.kBrake : IdleMode.kCoast);

    leaderMotor.configure(
        idleOnly,
        ResetMode.kNoResetSafeParameters,
        PersistMode.kNoPersistParameters);

    followerMotor.configure(
        idleOnly,
        ResetMode.kNoResetSafeParameters,
        PersistMode.kNoPersistParameters);
  }

  private void updateTuningFromDashboard() {
    double newP = SmartDashboard.getNumber("Elevator/kP", kP);
    double newI = SmartDashboard.getNumber("Elevator/kI", kI);
    double newD = SmartDashboard.getNumber("Elevator/kD", kD);

    kG = SmartDashboard.getNumber("Elevator/kG", kG);

    if (newP != kP || newI != kI || newD != kD) {
      kP = newP;
      kI = newI;
      kD = newD;

      SparkMaxConfig gains = new SparkMaxConfig();
      gains.closedLoop.pid(kP, kI, kD);

      leaderMotor.configure(
          gains,
          ResetMode.kNoResetSafeParameters,
          PersistMode.kNoPersistParameters);
    }
  }

  @Override
  public void periodic() {
    if (ElevatorConstants.tuning) {
      updateTuningFromDashboard();
    }

    // Keep the elevator from returning to a stale target after disable.
    if (DriverStation.isDisabled()) {
      targetPosition = clampToTravel(getPosition());
      holdingTarget = true;
    }

    if (holdingTarget && !DriverStation.isDisabled()) {
      closedLoopController.setReference(
          targetPosition,
          ControlType.kPosition,
          ClosedLoopSlot.kSlot0,
          kG);
    }

    SmartDashboard.putNumber("Elevator/position", getPosition());
    SmartDashboard.putNumber("Elevator/target", targetPosition);
    SmartDashboard.putNumber(
        "Elevator/error",
        getPosition() - targetPosition);
    SmartDashboard.putNumber("Elevator/currentAmps", getCurrent());
    SmartDashboard.putBoolean("Elevator/atTarget", isAtTarget());
    SmartDashboard.putBoolean("Elevator/homed", homed);
  }
}