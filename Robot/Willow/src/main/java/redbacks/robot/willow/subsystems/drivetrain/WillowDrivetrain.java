package redbacks.robot.willow.subsystems.drivetrain;

import redbacks.robot.Objective;
import redbacks.robot.Objective.ObjectiveType;
import redbacks.robot.archetype.dualcamera.DualCameraRobot;
import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.DualCameraDrivetrain;
import redbacks.robot.archetype.dualcamera.subsystems.drivetrain.DualCameraDrivetrainMappings;
import redbacks.robot.willow.io.WillowIOProvider;

public class WillowDrivetrain extends DualCameraDrivetrain {
    private final DualCameraDrivetrainMappings mappings = scheduler.getMappings(DualCameraDrivetrainMappings.class);

    public WillowDrivetrain(DualCameraRobot robot, WillowIOProvider io) {
        super(robot, io);
    }

    @Override
    protected void manageDrivingModes() {
        if (mappings.snapToReefLeft.get()) {
            behaviour.changeToModeIfNotAlreadyIn(aimAtLeftPolesBehaviour);
        }
        else if (mappings.snapToReefRight.get()) {
            behaviour.changeToModeIfNotAlreadyIn(aimAtRightPolesBehaviour);
        }
        else if (robot.hasGamePiece() && robot.getObjective() == Objective.SCORE_L1) {
            behaviour.changeToModeIfNotAlreadyIn(fieldRelativeDriveBehaviour);
        }
        else if (robot.hasGamePiece() && robot.getObjective().type == ObjectiveType.CORAL) {
            behaviour.changeToModeIfNotAlreadyIn(aimAtReefCenterBehaviour);
        }
        else if (robot.getObjective() == Objective.INTAKE_HP) {
            behaviour.changeToModeIfNotAlreadyIn(alignToHumanPlayerBehaviour);
        }
        else if (robot.getObjective() == Objective.ALGAE_FROM_REEF) {
            behaviour.changeToModeIfNotAlreadyIn(aimAtReefAlgae);
        }
        else {
            behaviour.changeToModeIfNotAlreadyIn(fieldRelativeDriveBehaviour);
        }
    }
}
