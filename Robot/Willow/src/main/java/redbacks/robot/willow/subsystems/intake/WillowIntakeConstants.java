package redbacks.robot.willow.subsystems.intake;

import com.ctre.phoenix6.configs.MotorOutputConfigs;
import com.ctre.phoenix6.configs.TalonFXConfiguration;
import com.ctre.phoenix6.signals.InvertedValue;
import arachne4.lib.Constants.RobotConstants;
import arachne4.lib.math.Interpolators;
import edu.wpi.first.math.interpolation.InterpolatingTreeMap;
import edu.wpi.first.math.interpolation.Interpolator;
import edu.wpi.first.units.measure.Distance;
import redbacks.field.GameConstants;
import redbacks.robot.archetype.armbased.subsystems.intake.CoralIntakeConstants;
import redbacks.robot.willow.Willow;

@RobotConstants(Willow.class)
public class WillowIntakeConstants implements CoralIntakeConstants {
    public static final String INPUTS_LOGGING_KEY = "intake";

    @Override
    public String inputsLoggingKey() {
        return INPUTS_LOGGING_KEY;
    }

    public static final double INTAKE_POWER = 0.4;

    @Override
    public double intakePower() {
        return INTAKE_POWER;
    }

    public static final double OUTTAKE_POWER = 0.55;

    @Override
    public double outtakePower() {
        return OUTTAKE_POWER;
    }

    public static final double OUTTAKE_POWER_L1 = -0.24613;

    @Override
    public double outtakePowerL1() {
        return OUTTAKE_POWER_L1;
    }

    public static final double OUTTAKE_PRELOAD_POWER = 1;

    @Override
    public double outtakePreloadPower() {
        return OUTTAKE_PRELOAD_POWER;
    }

    public InterpolatingTreeMap<Distance, Double> outtakePowerL2() {
        return OUTTAKE_POWER_L2;
    }
    static final InterpolatingTreeMap<Distance, Double> OUTTAKE_POWER_L2 = new InterpolatingTreeMap<>(
        Interpolators.forMeasure(),
        Interpolator.forDouble()) {
        {
            put(GameConstants.FLAT_AGAINST_REEF_DISTANCE, 0.18);
            put(GameConstants.ONE_CORAL_DISTANCE, 0.26);
            put(GameConstants.TWO_CORAL_DISTANCE, 0.42);
        }
    };

    public static final double INTAKE_BALL_POWER = -0.5;

    @Override
    public double intakeBallPower() {
        return INTAKE_BALL_POWER;
    }

    public static final double UNJAM = -0.2;

    @Override
    public double unjamPower() {
        return UNJAM;
    }

    public static final double BALL_OUTTAKE = 0.8;

    @Override
    public double ballOuttakePower() {
        return BALL_OUTTAKE;
    }

    static final TalonFXConfiguration MOTOR_CONFIG = new TalonFXConfiguration()
        .withMotorOutput(
            new MotorOutputConfigs()
                .withInverted(InvertedValue.Clockwise_Positive));

    @Override
    public TalonFXConfiguration motorConfig() {
        return MOTOR_CONFIG;
    }

    @Override
    public double timeUntilJammedSeconds() {
        return TIME_UNTIL_JAMMED_SECONDS;
    }

    public static final double TIME_UNTIL_JAMMED_SECONDS = 0.3;

    @Override
    public double timeToUnjamSeconds() {
        return TIME_TO_UNJAM_SECONDS;
    }

    private static final double TIME_TO_UNJAM_SECONDS = 0.1;

    @Override
    public double floorIntakePower() {
        return INTAKE_FROM_FLOOR;
    }

    private static final double INTAKE_FROM_FLOOR = 0.5;

    @Override
    public double holdingAlgaeCurrentThreshold() {
        return HOLDING_ALGAE_CURRENT_THRESHOLD;
    }

    final double HOLDING_ALGAE_CURRENT_THRESHOLD = 80;
}
