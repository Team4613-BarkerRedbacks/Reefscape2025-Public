package redbacks.robot.archetype.armbased.subsystems.intake;

import arachne4.lib.scheduler.SchedulerProvider;
import arachne4.lib.scheduler.mappings.ButtonMapping;
import arachne4.lib.scheduler.mappings.MappingManager;
import redbacks.robot.Controllers;

public class IntakeMappings extends MappingManager<Controllers> {
    public IntakeMappings(SchedulerProvider schedulerProvider) {
        super(schedulerProvider, Controllers.getInstance());
    }

    public final ButtonMapping holdBall = mapping(() -> controllers.algae.getYButton());
    public final ButtonMapping intakeBall = mapping(() -> controllers.algae.getPOV() == 180);
    public final ButtonMapping unjamOverride = mapping(() -> controllers.algae.getBButton());
}
