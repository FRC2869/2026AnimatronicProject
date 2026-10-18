// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.ClosedLoopSlot;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.FeedbackSensor;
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
 * Two-motor elevator (SPARK MAX + NEO, second motor follows inverted).
 *
 * Units: motor rotations, zeroed wherever the elevator sits at robot boot
 * (so ALWAYS power the robot on with the elevator fully down, or zero the
 * encoder with the elevator at the bottom).
 *
 * Modes:
 *  - holding / moving to a target: onboard SPARK PID + gravity feedforward
 *  - manual: open loop duty cycle (releasing manual control holds the current position)
 */
public class ElevatorSubsystem extends SubsystemBase {

  private final SparkMax leaderMotor;
  private final SparkMax followerMotor;
  private final SparkClosedLoopController closedLoopController;
  private final RelativeEncoder encoder;

  /** Where the closed loop is trying to go (rotations). */
  private double targetPosition;
  /** true = periodic() sends targetPosition to the SPARK; false = open-loop manual/homing. */
  private boolean holdingTarget = false;
  private boolean brakeEnabled = true;

  // homing (bottoming) state
  private boolean homed = false;

  // live-tuning copies of the gains (only used when ElevatorConstants.tuning is true)
  private double kP = ElevatorConstants.kP;
  private double kI = ElevatorConstants.kI;
  private double kD = ElevatorConstants.kD;
  private double kG = ElevatorConstants.kG;

  public ElevatorSubsystem() {
    leaderMotor = new SparkMax(Constants.MotorIDs.elevator, MotorType.kBrushless);
    followerMotor = new SparkMax(Constants.MotorIDs.elevatorFollow, MotorType.kBrushless);
    encoder = leaderMotor.getEncoder();
    closedLoopController = leaderMotor.getClosedLoopController();

    // Leader
    SparkMaxConfig leaderConfig = new SparkMaxConfig();
    leaderConfig.inverted(false)
        .idleMode(IdleMode.kBrake)
        .smartCurrentLimit(ElevatorConstants.currentLimit);
    leaderConfig.encoder
        .positionConversionFactor(1)
        .velocityConversionFactor(1);
    leaderConfig.closedLoop
        .feedbackSensor(FeedbackSensor.kPrimaryEncoder)
        .pid(kP, kI, kD)
        .outputRange(ElevatorConstants.maxDownOutput, ElevatorConstants.maxUpOutput);
    leaderConfig.softLimit
        .forwardSoftLimit(ElevatorConstants.maxPosition)
        .forwardSoftLimitEnabled(true)
        .reverseSoftLimit(ElevatorConstants.minPosition)
        .reverseSoftLimitEnabled(true);
    leaderMotor.configure(leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // Follower (opposite direction of the leader)
    SparkMaxConfig followerConfig = new SparkMaxConfig();
    followerConfig.idleMode(IdleMode.kBrake)
        .smartCurrentLimit(ElevatorConstants.currentLimit);
    followerConfig.follow(leaderMotor, true);
    followerMotor.configure(followerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

    // assume the elevator is at the bottom when the robot boots
    encoder.setPosition(0);
    holdPosition();

    if (ElevatorConstants.tuning) {
      SmartDashboard.putNumber("Elevator/kP", kP);
      SmartDashboard.putNumber("Elevator/kI", kI);
      SmartDashboard.putNumber("Elevator/kD", kD);
      SmartDashboard.putNumber("Elevator/kG", kG);
    }
  }

  // Commands

  /** Move to a height and finish when there. The elevator keeps holding that height afterwards. */
  public Command goToPositionCommand(double position) {
    return runOnce(() -> setTargetPosition(position))
        .andThen(Commands.waitUntil(this::isAtTarget))
        .withName("Elevator to " + position);
  }

  /** Move to the floor height, then gently settle onto the bottom and re-zero the encoder. */
  public Command goToFloorCommand() {
    return goToPositionCommand(ElevatorConstants.floorPosition)
        .andThen(homeCommand())
        .withName("Elevator to floor");
  }

  /** Open-loop drive while scheduled; holds the current position when it ends. */
  public Command manualCommand(double speed) {
    return run(() -> setManualSpeed(speed))
        .finallyDo(interrupted -> holdPosition())
        .withName("Elevator manual");
  }

  /** Re-zero the encoder at the current height (use only with the elevator fully down). */
  public Command zeroEncoderCommand() {
    return runOnce(() -> zeroEncoder()).ignoringDisable(true).withName("Elevator zero");
  }

  private Command homeCommand() {
    return runOnce(this::startHoming)
        .andThen(run(this::runHoming).until(() -> homed))
        .finallyDo(interrupted -> {
          if (homed) {
            zeroEncoder();
          }
          holdPosition();
        });
  }

  // Position control

  /** Go to (and hold) a height in motor rotations. Out-of-range values are clamped. */
  public void setTargetPosition(double position) {
    setBrake(true);
    holdingTarget = true;
    targetPosition = clampToTravel(position);
  }

  /** Nudge the current target by a delta (rotations). */
  public void moveTarget(double delta) {
    holdingTarget = true;
    targetPosition = clampToTravel(targetPosition + delta);
  }

  /** Stop wherever we are right now and hold that height. */
  public void holdPosition() {
    holdingTarget = true;
    targetPosition = clampToTravel(getPosition());
  }

  public double getTargetPosition() {
    return targetPosition;
  }

  public double getPosition() {
    return encoder.getPosition();
  }

  public boolean isAtTarget() {
    return Math.abs(getPosition() - targetPosition) < ElevatorConstants.error;
  }

  private static double clampToTravel(double position) {
    return MathUtil.clamp(position, ElevatorConstants.minPosition, ElevatorConstants.maxPosition);
  }

  // Manual control

  /** Open-loop speed (-1..1). Call holdPosition() when done to hold the current height. */
  public void setManualSpeed(double speed) {
    setBrake(true);
    holdingTarget = false;
    leaderMotor.set(speed);
  }

  public void zeroEncoder() {
    encoder.setPosition(0);
    holdPosition();
  }

  // Homing (settle onto the bottom)

  private void startHoming() {
    homed = false;
    targetPosition = 0;
    setBrake(false); // coast so the carriage can settle freely
  }

  /** Called every loop while homing: creep down until near zero or stalled on the hard stop. */
  private void runHoming() {
    holdingTarget = false;
    boolean stillAboveBottom = getPosition() > ElevatorConstants.bottomedPosition;
    boolean stalled = getCurrent() >= ElevatorConstants.stallDetectCur;

    if (stillAboveBottom && !stalled) {
      leaderMotor.set(-ElevatorConstants.bottomingSpeed);
      SmartDashboard.putString("Elevator/state", "homing");
    } else {
      leaderMotor.set(0);
      setBrake(true);
      homed = true;
      SmartDashboard.putString("Elevator/state", "homed");
    }
  }

  // Misc

  public double getCurrent() {
    return leaderMotor.getOutputCurrent();
  }

  /** Brake or coast both motors. Only talks to the SPARKs when the mode actually changes. */
  private void setBrake(boolean enabled) {
    if (enabled == brakeEnabled) {
      return;
    }
    brakeEnabled = enabled;
    SparkMaxConfig idleOnly = new SparkMaxConfig();
    idleOnly.idleMode(enabled ? IdleMode.kBrake : IdleMode.kCoast);
    // Only the idle mode changes: no reset, no flash write, follower stays a follower.
    leaderMotor.configure(idleOnly, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    followerMotor.configure(idleOnly, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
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
      leaderMotor.configure(gains, ResetMode.kNoResetSafeParameters, PersistMode.kNoPersistParameters);
    }
  }

  @Override
  public void periodic() {
    if (ElevatorConstants.tuning) {
      updateTuningFromDashboard();
    }

    // While disabled, keep the target glued to the real position so that if the
    // elevator is moved by hand it doesn't jump back to an old target on enable.
    if (DriverStation.isDisabled()) {
      holdPosition();
    }

    if (holdingTarget) {
      // kG is a constant-voltage feedforward that cancels gravity on the carriage
      closedLoopController.setSetpoint(targetPosition, ControlType.kPosition, ClosedLoopSlot.kSlot0, kG);
    }

    SmartDashboard.putNumber("Elevator/position", getPosition());
    SmartDashboard.putNumber("Elevator/target", targetPosition);
    SmartDashboard.putNumber("Elevator/error", getPosition() - targetPosition);
    SmartDashboard.putNumber("Elevator/currentAmps", getCurrent());
    SmartDashboard.putBoolean("Elevator/atTarget", isAtTarget());
  }
}