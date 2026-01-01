package redbacks.lib.simulation.mechanism;

import java.util.Optional;
import java.util.function.DoubleSupplier;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.controller.ProfiledPIDController;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.AngularVelocity;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.Time;
import edu.wpi.first.wpilibj.simulation.SingleJointedArmSim;
import redbacks.lib.math.characteristics.MotionConstraints.AngularMotionConstraints;
import redbacks.lib.math.characteristics.ProfiledPidConfig;
import redbacks.lib.simulation.MotorSimConfig;

public class SmartSingleJointedArmSim {
    public static record Characteristics(
            MotorSimConfig motorConfig,
            ProfiledPidConfig pidConfig,
            ArmDimensions dimensions,
            DoubleSupplier usableVoltage,
            boolean simulateGravity) {}

    public static record ArmDimensions(Distance armLength, Angle minimumAngle, Angle maximumAngle) {}

    private final SingleJointedArmSim sim;

    private final ProfiledPIDController pidController;
    private boolean pidControllerEnabled = false;

    private final Time loopPeriod;
    private final DoubleSupplier usableVoltage;

    public SmartSingleJointedArmSim(Time loopPeriod, Characteristics characteristics, Angle initialAngle) {
        this.sim = new SingleJointedArmSim(
            characteristics.motorConfig.motor(),
            characteristics.motorConfig.gearRatio().getReduction(),
            characteristics.motorConfig.momentOfInertiaJoulesKgMetersSquared(),
            characteristics.dimensions.armLength.in(Units.Meters),
            characteristics.dimensions.minimumAngle.in(Units.Radians),
            characteristics.dimensions.maximumAngle.in(Units.Radians),
            characteristics.simulateGravity,
            initialAngle.in(Units.Radians));

        this.pidController = characteristics.pidConfig.createController(loopPeriod);
        this.loopPeriod = loopPeriod;
        this.usableVoltage = characteristics.usableVoltage;
    }

    public void update() {
        if (pidControllerEnabled) sim.setInputVoltage(clampToUsableVoltage(pidController.calculate(sim.getAngleRads())));

        sim.update(loopPeriod.in(Units.Seconds));
    }

    public void setCurrentAngle(Angle angle) {
        pidController.reset(angle.in(Units.Radians), sim.getVelocityRadPerSec());
        sim.setState(angle.in(Units.Radians), sim.getVelocityRadPerSec());
    }

    public Angle getCurrentAngle() {
        return Units.Radians.of(sim.getAngleRads());
    }

    public AngularVelocity getCurrentVelocity() {
        return Units.RadiansPerSecond.of(sim.getVelocityRadPerSec());
    }

    public void setTargetAngle(Angle target) {
        if (!pidControllerEnabled) {
            pidController.reset(sim.getAngleRads(), sim.getVelocityRadPerSec());
            pidControllerEnabled = true;
        }

        pidController.setGoal(target.in(Units.Radians));
    }

    public void configureMotionConstraints(AngularMotionConstraints motionConstraints) {
        pidController.setConstraints(motionConstraints.createTrapezoidConstraints(Units.Radians));
        setPercentageOutput(0);
    }

    public Optional<Angle> getTargetAngle() {
        return pidControllerEnabled ? Optional.of(Units.Radians.of(pidController.getGoal().position)) : Optional.empty();
    }

    public void setPercentageOutput(double power) {
        pidControllerEnabled = false;
        sim.setInputVoltage(MathUtil.clamp(power, -1, 1) * usableVoltage.getAsDouble());
    }

    private double clampToUsableVoltage(double input) {
        double usableVoltage = this.usableVoltage.getAsDouble();
        return MathUtil.clamp(input, -usableVoltage, usableVoltage);
    }
}
