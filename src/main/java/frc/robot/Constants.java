// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

public final class Constants {

  public static class OperatorConstants {
    public static final int kDriverControllerPort = 0; // Xbox controller USB port
  }

  public static class MotorIDs {
    public static final int elevator = 6;        // leader SPARK MAX CAN ID
    public static final int elevatorFollow = 7;  // follower SPARK MAX CAN ID
  }

  public static class ElevatorConstants {
    // Positions (motor rotations, 0 = fully down at boot)
    public static final double floorPosition = 2;
    // hard travel limits, used for clamping targets and the SPARK soft limits.
    // maxPosition must be a little above the highest target (l4Position2 = 71.19).
    public static final double maxPosition = 73;
    public static final double minPosition = -1;

    // Motor / control tuning
    public static final int currentLimit = 60;       // amps, both motors
    public static final double kP = 0.2;
    public static final double kI = 0.0;
    public static final double kD = 0.5;
    // Gravity feedforward in VOLTS, added when holding/moving in position mode.
    // Start at 0. If the carriage sags at the top, raise it in small steps (0.1, 0.2, ...)
    public static final double kG = 0.0;
    public static final double maxUpOutput = 1.0;    // duty cycle limit going up
    public static final double maxDownOutput = -0.5; // duty cycle limit going down (gravity helps)
    // set true to edit kP/kI/kD/kG live from SmartDashboard under "Elevator/"
    public static final boolean tuning = false;

    // Manual control
    public static final double manualSpeed = 0.1;    // duty cycle while a bumper is held
    public static final double sweepEndMargin = 1.0; // stop this many rotations short of maxPosition

    // Bottoming routine
    public static final double bottomedPosition = 0.8; // below this = "at the bottom"
    public static final double bottomingSpeed = 0.1;
    public static final double stallDetectCur = 40.0;  // amps: stalled on the hard stop

    // Scoring heights
    public static final double basePosition = 0;
    public static final double l1Position = 0;
    public static final double l2Position = 17;
    public static final double l3Position = 35.83300018310547;
    public static final double l4Position = 70.19239807128906;
    public static final double algaePosition = 41.26148223876953;
    public static final double l4Position2 = l4Position + 1;
    public static final double sourcePosition = 0;

    public static final double error = 2;            // "at target" tolerance, rotations
  }
}