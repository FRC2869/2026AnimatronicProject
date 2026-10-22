// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import frc.robot.Constants.ElevatorConstants;
import frc.robot.Constants.OperatorConstants;
import frc.robot.subsystems.ElevatorSubsystem;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;

public class RobotContainer {
  private final ElevatorSubsystem elevator = new ElevatorSubsystem();

  private final CommandXboxController controller =
      new CommandXboxController(OperatorConstants.kDriverControllerPort);

  public RobotContainer() {
    configureBindings();
  }

  /**
   * Xbox controller layout:
   *   A            -> L2 height
   *   B            -> L3 height
   *   Y            -> L4 height
   *   X            -> down to the floor (+ bottoming routine)
   *   Right bumper -> manual up   (while held; holds position when released)
   *   Left bumper  -> manual down (while held; holds position when released)
   *   Back         -> zero the encoder (do this only with the elevator fully down)
   */
  private void configureBindings() {
    controller.a().onTrue(elevator.goToPositionCommand(ElevatorConstants.l2Position));
    controller.b().onTrue(elevator.goToPositionCommand(ElevatorConstants.l3Position));
    controller.y().onTrue(elevator.goToPositionCommand(ElevatorConstants.l4Position));
    controller.x().onTrue(elevator.goToFloorCommand());

    controller.rightBumper().whileTrue(elevator.manualCommand(ElevatorConstants.manualSpeed));
    controller.leftBumper().whileTrue(elevator.manualCommand(-ElevatorConstants.manualSpeed));

    controller.back().onTrue(elevator.zeroEncoderCommand());
    SmartDashboard.putData("Elevator Sweep", elevator.sweepCommand());
  }
}