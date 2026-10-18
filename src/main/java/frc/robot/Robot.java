// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj2.command.CommandScheduler;

public class Robot extends TimedRobot {
  public Robot() {
    new RobotContainer(); // creates the subsystem and button bindings
  }

  @Override
  public void robotPeriodic() {
    // Runs the scheduler: polls buttons, runs commands, calls subsystem periodic()
    CommandScheduler.getInstance().run();
  }
}