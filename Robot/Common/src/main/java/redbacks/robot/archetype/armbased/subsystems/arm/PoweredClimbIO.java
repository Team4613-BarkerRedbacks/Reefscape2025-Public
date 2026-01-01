package redbacks.robot.archetype.armbased.subsystems.arm;

import org.littletonrobotics.junction.AutoLog;
import arachne4.lib.scheduler.Scheduler;
import redbacks.lib.io.InputsProvider;

public abstract class PoweredClimbIO extends InputsProvider<PoweredClimbInputsAutoLogged> {
    public abstract void setClimbPower(double power);

    @AutoLog
    public static class PoweredClimbInputs {
        public boolean isClimberEngaged = false;
    }

    public PoweredClimbIO(Scheduler scheduler) {
        super(scheduler, "Climber", new PoweredClimbInputsAutoLogged());
    }

    public static class Empty extends PoweredClimbIO {
        public Empty(Scheduler scheduler) {
            super(scheduler);
        }

        @Override
        public void updateInputs() {}

        @Override
        public void setClimbPower(double power) {}
    }
}
