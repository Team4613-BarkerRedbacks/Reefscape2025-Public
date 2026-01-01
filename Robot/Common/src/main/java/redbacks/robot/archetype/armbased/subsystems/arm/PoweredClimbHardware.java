package redbacks.robot.archetype.armbased.subsystems.arm;

import com.ctre.phoenix.motorcontrol.can.WPI_VictorSPX;
import arachne4.lib.scheduler.SchedulerProvider;
import edu.wpi.first.wpilibj.DigitalInput;

public class PoweredClimbHardware extends PoweredClimbIO {
    public PoweredClimbHardware(SchedulerProvider schedulerProvider) {
        super(schedulerProvider.getScheduler());
    }

    private final WPI_VictorSPX climbMotor = new WPI_VictorSPX(8);

    private final DigitalInput isClimberEngagedInverted = new DigitalInput(2);

    @Override
    public void setClimbPower(double power) {
        climbMotor.set(power);
    }

    @Override
    protected void updateInputs() {
        inputs.isClimberEngaged = !isClimberEngagedInverted.get();
    }
}
