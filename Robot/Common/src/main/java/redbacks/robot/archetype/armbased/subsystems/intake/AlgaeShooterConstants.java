package redbacks.robot.archetype.armbased.subsystems.intake;

import com.ctre.phoenix6.configs.TalonFXConfiguration;

public interface AlgaeShooterConstants {
    TalonFXConfiguration motorConfig();

    double intakePower();
    double shootPower();
    double outtakePower();
}
