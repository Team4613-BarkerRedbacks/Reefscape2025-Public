package redbacks.robot.archetype.armbased.subsystems.intake;

import org.littletonrobotics.junction.AutoLog;
import arachne4.lib.Constants;
import arachne4.lib.scheduler.Scheduler;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Current;
import redbacks.lib.io.InputsProvider;

public abstract class IntakeIO extends InputsProvider<ArmBasedIntakeInputsAutoLogged> {
    private static final CoralIntakeConstants CONSTANTS = Constants.get(CoralIntakeConstants.class);

    @AutoLog
    public static class ArmBasedIntakeInputs {
        public boolean isObjectInIntake = false;
        public Current coralIntakeStatorCurrent = Units.Amps.zero();
    }

    public IntakeIO(Scheduler scheduler) {
        super(scheduler, CONSTANTS.inputsLoggingKey(), new ArmBasedIntakeInputsAutoLogged());
    }

    public abstract void setCoralIntakePercentageOutput(double power);
    public abstract void setAlgaeShooterPercentageOutput(double power);

    public static class Empty extends IntakeIO {
        public Empty(Scheduler scheduler) {
            super(scheduler);
        }

        @Override
        public void updateInputs() {}

        @Override
        public void setCoralIntakePercentageOutput(double power) {}

        @Override
        public void setAlgaeShooterPercentageOutput(double power) {}
    }
}
