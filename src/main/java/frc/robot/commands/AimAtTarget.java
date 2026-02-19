package frc.robot.commands;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj2.command.Command;
import frc.robot.subsystems.CANDriveSubsystem;
import frc.robot.LimelightHelpers; // adjust import if yours differs
import static frc.robot.Constants.VisionConstants.*;


public class AimAtTarget extends Command {
  private final CANDriveSubsystem drive;

  public AimAtTarget(CANDriveSubsystem drive) {
    this.drive = drive;
    addRequirements(drive);
  }

  @Override
  public void execute() {
    boolean hasTarget = LimelightHelpers.getTV(limelightName);

    double turn = 0.0;

    if (hasTarget) {
      double tx = LimelightHelpers.getTX(limelightName); // degrees

      // Deadband to prevent jitter
      if (Math.abs(tx) > deadbandDeg) {
        turn = tx * kP;

        // Limiting keeps it from snapping too hard when far away
        turn = MathUtil.clamp(turn, -maxTurnCmd, maxTurnCmd);

        // Convert to your drivetrain's expected angular scale if needed
        // If your drive method expects -1..1 rotation input, DO NOT multiply by kMaxAngularSpeed.
        // If it expects rad/s, then multiply by kMaxAngularSpeed.
        turn *= kMaxAngularSpeed; // implement getter OR use a constant
        turn *= -1.0; // invert so positive tx -> turn toward target
      }
    }

    // IMPORTANT: call the correct drive method for your robot.
    // Example: drive.arcadeDrive(fwd, rot); Here fwd is 0 because we only aim.
    drive.driveArcade(0.0, turn);
  }

  @Override
  public void end(boolean interrupted) {
    // Stop rotation when command ends
    drive.driveArcade(0.0, 0.0);
  }

  @Override
  public boolean isFinished() {
    return false; // run until cancelled (button released)
  }
}