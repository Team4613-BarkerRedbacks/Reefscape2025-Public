package redbacks.lib.subsystems.positionbased;

import arachne4.lib.scheduler.SchedulerProvider;
import edu.wpi.first.units.measure.Angle;
import redbacks.lib.hardware.motor.SmartRotationalMotor;
import redbacks.lib.io.InputsProvider;

public class AngleBasedMotorHardware extends InputsProvider<AngleBasedInputsAutoLogged> implements AngleBasedIO {
    protected final SmartRotationalMotor positionalMotor;

    public AngleBasedMotorHardware(SchedulerProvider schedulerProvider, String key, SmartRotationalMotor positionalMotor) {
        super(schedulerProvider.getScheduler(), key, new AngleBasedInputsAutoLogged());

        this.positionalMotor = positionalMotor;
    }

    @Override
    public AngleBasedInputsAutoLogged inputs() {
        return inputs;
    }

    @Override
    public void updateInputs() {
        inputs.currentPosition = positionalMotor.getAngle();
        inputs.targetPosition = positionalMotor.getTargetAngle().orElse(null);
    }

    @Override
    public void setCurrentPosition(Angle angle) {
        positionalMotor.setSensorAngle(angle);
    }

    @Override
    public void setTargetPosition(Angle angle) {
        positionalMotor.setTargetAngle(angle);
    }

    @Override
    public void setPercentageOutput(double power) {
        positionalMotor.setPercentageOutput(power);
    }
}
