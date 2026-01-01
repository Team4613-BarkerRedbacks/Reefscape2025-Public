package redbacks.robot;

import static arachne4.lib.ArachneRobotWithAdvantageKit.startArachneRobotWithAdvantageKit;
import arachne4.lib.ArachneRobotWithAdvantageKit.Mode;
import edu.wpi.first.wpilibj.RobotBase;
import redbacks.robot.willow.Willow;

public class RobotSelector {
    public static void main(String[] args) {
        startWillow(RobotBase.isSimulation() ? Mode.SIMULATED : Mode.REAL);
    }

    private static void startWillow(Mode mode) {
        startArachneRobotWithAdvantageKit(Willow::new, Willow.class, CommonConstants.LOOP_PERIOD, mode);
    }
}
