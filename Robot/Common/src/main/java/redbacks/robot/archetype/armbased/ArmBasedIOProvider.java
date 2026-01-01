package redbacks.robot.archetype.armbased;

import redbacks.robot.archetype.armbased.subsystems.arm.ArmIO;
import redbacks.robot.archetype.armbased.subsystems.arm.PoweredClimbIO;
import redbacks.robot.archetype.armbased.subsystems.intake.IntakeIO;
import redbacks.robot.archetype.dualcamera.DualCameraIOProvider;

public interface ArmBasedIOProvider extends DualCameraIOProvider {
    IntakeIO getIntakeIO();
    ArmIO getArmIO();
    PoweredClimbIO getPoweredClimbIO();
}
