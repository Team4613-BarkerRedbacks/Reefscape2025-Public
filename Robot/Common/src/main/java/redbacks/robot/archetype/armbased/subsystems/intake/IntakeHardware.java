package redbacks.robot.archetype.armbased.subsystems.intake;

import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.signals.NeutralModeValue;
import arachne4.lib.Constants;
import arachne4.lib.scheduler.SchedulerProvider;
import edu.wpi.first.wpilibj.DigitalInput;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import redbacks.lib.hardware.motor.ctre.SmartTalonFx;
import redbacks.lib.hardware.motor.ctre.SmartTalonFxBuilder;

public class IntakeHardware extends IntakeIO {
    private static final CoralIntakeConstants CORAL_CONSTANTS = Constants.get(CoralIntakeConstants.class);
    private static final AlgaeShooterConstants ALGAE_CONSTANTS = Constants.get(AlgaeShooterConstants.class);

    public IntakeHardware(SchedulerProvider schedulerProvider) {
        super(schedulerProvider.getScheduler());
    }

    private final DigitalInput objectInIntakeInverted = new DigitalInput(0);

    final SmartTalonFx coralIntake = SmartTalonFxBuilder
        .fromId(7, NeutralModeValue.Brake)
        .withConfig(CORAL_CONSTANTS.motorConfig())
        .buildUsingIndividualControl();

    final SmartTalonFx algaeShooter = SmartTalonFxBuilder
        .fromId(14, NeutralModeValue.Brake)
        .addMotor(new TalonFX(15), true)
        .withConfig(ALGAE_CONSTANTS.motorConfig())
        .disableFieldOrientedControl()
        .buildUsingFollowers();

    @Override
    public void updateInputs() {
        inputs.isObjectInIntake = !objectInIntakeInverted.get();
        inputs.coralIntakeStatorCurrent = coralIntake.getStatorCurrent();

        SmartDashboard.putBoolean("Has Coral or Algae", inputs.isObjectInIntake);
    }

    @Override
    public void setCoralIntakePercentageOutput(double power) {
        coralIntake.setPercentageOutput(power);
    }

    @Override
    public void setAlgaeShooterPercentageOutput(double power) {
        algaeShooter.setPercentageOutput(power);
    }
}
