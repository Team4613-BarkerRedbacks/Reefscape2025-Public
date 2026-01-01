package redbacks.robot.io;

import redbacks.robot.subsystems.drivetrain.DrivetrainIO;

public interface IOProvider {
    DrivetrainIO getDrivetrainIO();
}
