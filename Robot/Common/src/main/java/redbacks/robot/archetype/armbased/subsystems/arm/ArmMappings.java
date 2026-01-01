package redbacks.robot.archetype.armbased.subsystems.arm;

import arachne4.lib.scheduler.SchedulerProvider;
import arachne4.lib.scheduler.mappings.ButtonMapping;
import arachne4.lib.scheduler.mappings.MappingManager;
import redbacks.robot.Controllers;

public class ArmMappings extends MappingManager<Controllers> {
    public ArmMappings(SchedulerProvider schedulerProvider) {
        super(schedulerProvider, Controllers.getInstance());
    }

    // ----- Coral -----

    public final ButtonMapping coralIntake = mapping(
        () -> Controllers.isTriggerPressed(controllers.driver.getLeftTriggerAxis())
            || Controllers.isTriggerPressed(controllers.operator.getLeftTriggerAxis()));

    public final ButtonMapping goToLevel1 = mapping(
        () -> controllers.driver.getLeftBumperButton() || controllers.operator.getLeftBumperButton());

    public final ButtonMapping goToLevel3 = mapping(
        () -> controllers.driver.getRightBumperButton() || controllers.operator.getRightBumperButton());

    // ----- Algae -----

    public final ButtonMapping getAlgaeForProcessor = mapping(
        () -> controllers.driver.getPOV() == 180 || controllers.operator.getPOV() == 180 || controllers.driver.getAButton()),
            getAlgaeFromReef = mapping(() -> controllers.driver.getBackButton() || controllers.operator.getBackButton());

    public final ButtonMapping unbeach = mapping(
        () -> controllers.driver.getRightStickButtonPressed() || controllers.operator.getRightStickButtonPressed());

    public final ButtonMapping getAlgaeFromGround = mapping(() -> controllers.operator.getXButton());

    // ----- Climbing -----

    public final ButtonMapping preClimb = mapping(() -> controllers.driver.getYButton() || controllers.operator.getYButton());

    // ----- Backups -----

    public final ButtonMapping goToLevel2 = mapping(() -> controllers.operator.getBButton());

    public final ButtonMapping goToShootAlgae = mapping(() -> Controllers.isTriggerPressed(controllers.operator.getRightTriggerAxis())),
            getAlgaeFromReefLevel2Only = mapping(() -> controllers.operator.getPOV() == 90 || controllers.operator.getPOV() == 270),
            getAlgaeFromReefLevel3Only = mapping(() -> controllers.operator.getPOV() == 0);

    // ----- Manual -----

    public final ButtonMapping resetOffEncoders = mapping(() -> controllers.operator.getLeftStickButtonPressed());

    public final ButtonMapping manualUpperArmUp = mapping(() -> controllers.operator.getLeftY() < -0.8);
    public final ButtonMapping manualUpperArmDown = mapping(() -> controllers.operator.getLeftY() > 0.8);
    public final ButtonMapping manualLowerArmUp = mapping(() -> controllers.operator.getRightY() < -0.8);
    public final ButtonMapping manualLowerArmDown = mapping(() -> controllers.operator.getRightY() > 0.8);
}
