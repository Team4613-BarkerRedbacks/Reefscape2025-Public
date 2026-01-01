package redbacks.robot.willow.subsystems.intake;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import arachne4.lib.Constants.RobotConstants;
import redbacks.robot.archetype.armbased.subsystems.intake.AlgaeShooterConstants;
import redbacks.robot.willow.Willow;

@RobotConstants(Willow.class)
public class WillowAlgaeShooterConstants implements AlgaeShooterConstants {
    @Override
    public double intakePower() {
        return INTAKE_POWER;
    }
    static final double INTAKE_POWER = -0.2;

    @Override
    public double shootPower() {
        return SHOOT_POWER;
    }
    static final double SHOOT_POWER = 1;

    @Override
    public double outtakePower() {
        return OUTTAKE_POWER;
    }
    static final double OUTTAKE_POWER = 0.3;

    @Override
    public TalonFXConfiguration motorConfig() {
        return MOTOR_CONFIG;
    }
    final TalonFXConfiguration MOTOR_CONFIG = new TalonFXConfiguration()
        .withMotorOutput(
            new MotorOutputConfigs()
                .withInverted(InvertedValue.CounterClockwise_Positive));
}
