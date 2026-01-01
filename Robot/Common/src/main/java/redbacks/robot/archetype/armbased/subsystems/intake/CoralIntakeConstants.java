package redbacks.robot.archetype.armbased.subsystems.intake;

import com.ctre.phoenix6.configs.TalonFXConfiguration;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.units.measure.Distance;

public interface CoralIntakeConstants {
    String inputsLoggingKey();
    TalonFXConfiguration motorConfig();

    double outtakePower();
    double outtakePowerL1();
    double outtakePreloadPower();
    InterpolatingTreeMap<Distance, Double> outtakePowerL2();
    double ballOuttakePower();
    double intakeBallPower();
    double unjamPower();
    double intakePower();
    double floorIntakePower();

    double timeUntilJammedSeconds();
    double timeToUnjamSeconds();

    double holdingAlgaeCurrentThreshold();
}
