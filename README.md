# 2026 Animatronic Project

Robot code from FRC Team 2869 for an animatronic project: a two-motor elevator driven with an Xbox controller.

> **Status:** unpolished side project, shared as is. Check the CAN IDs, travel limits and motor directions against your own hardware before running it.

## Hardware

- roboRIO
- 2 NEO motors on SPARK MAX controllers
  - Leader: CAN ID 6
  - Follower: CAN ID 7 (runs inverted relative to the leader)
- Xbox controller on Driver Station USB port 0

## Controls

| Input | Action |
| --- | --- |
| A | Go to L2 height |
| B | Go to L3 height |
| Y | Go to L4 height |
| X | Go to the floor, then home and re-zero the encoder |
| Right bumper (hold) | Manual up, holds position on release |
| Left bumper (hold) | Manual down, holds position on release |
| Back | Zero the encoder (only with the elevator fully down) |

The dashboard also has an **Elevator Sweep** button, which moves the elevator slowly up and down until cancelled.

## Before you enable

**Start with the elevator fully down.** The code treats the position at boot as zero, and the travel limits are measured from there.

## Building and deploying

Requires the WPILib 2026 tools. REVLib is included as a vendor dependency.

```sh
./gradlew build    # compile
./gradlew deploy   # send to the roboRIO (team 2869)
```

To use a different team number, edit `.wpilib/wpilib_preferences.json`.

## Code layout

All source is in `src/main/java/frc/robot/`.

| File | Contents |
| --- | --- |
| `Constants.java` | CAN IDs, heights, limits and tuning values |
| `RobotContainer.java` | Button bindings |
| `subsystems/ElevatorSubsystem.java` | Motor setup, position control, homing and sweep |

## Tuning

Heights are in motor rotations. To edit kP, kI, kD and kG live from SmartDashboard (under `Elevator/`), set `ElevatorConstants.tuning` to `true`. Live values are not saved to the code, so copy the ones you want into `Constants.java`.

## License

Includes WPILib template code; see [WPILib-License.md](WPILib-License.md).
