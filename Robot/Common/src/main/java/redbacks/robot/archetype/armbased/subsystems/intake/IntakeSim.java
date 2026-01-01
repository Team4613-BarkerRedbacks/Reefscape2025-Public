package redbacks.robot.archetype.armbased.subsystems.intake;

import org.littletonrobotics.junction.Logger;
import arachne4.lib.scheduler.Scheduler;

public class IntakeSim extends IntakeIO {
    private double coralIntakePower = 0;

    public IntakeSim(Scheduler scheduler) {
        super(scheduler);
    }

    @Override
    public void updateInputs() {
        Logger.recordOutput("Intake/Coral Intake Power", coralIntakePower);
    }

    @Override
    public void setCoralIntakePercentageOutput(double power) {
        coralIntakePower = power;
    }

    @Override
    public void setAlgaeShooterPercentageOutput(double power) {}
}
