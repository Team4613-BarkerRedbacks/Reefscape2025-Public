package redbacks.robot.willow;

import static arachne4.lib.sequences.Actionable.*;
import java.util.function.Function;
import arachne4.lib.sequences.Actionable;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.Timer;

public enum Auto implements Function<Willow, Actionable> {
    DO_NOTHING((robot) -> DO_NOTHING()),

    RED_CENTRE_CORAL(WillowCoralFirstAuto.createForAlliance(Alliance.Red)),
    BLUE_CENTRE_CORAL(WillowCoralFirstAuto.createForAlliance(Alliance.Blue)),

    RED_CENTRE_PUSH(WillowCoralFirstAutoPush.createForAlliance(Alliance.Red)),
    BLUE_CENTRE_PUSH(WillowCoralFirstAutoPush.createForAlliance(Alliance.Blue));

    private static double autoStartTime;

    private final Function<Willow, Actionable> actionableGenerator;

    private Auto(Function<Willow, Actionable> actionableGenerator) {
        this.actionableGenerator = actionableGenerator;
    }

    @Override
    public Actionable apply(Willow robot) {
        return SPLIT(
            actionableGenerator.apply(robot)).AND(
                DO(() -> autoStartTime = Timer.getFPGATimestamp()));
    }

    static boolean doesTimeSinceAutoStartExceed(Time time) {
        return Timer.getFPGATimestamp() - autoStartTime >= time.in(Units.Seconds);
    }
}
