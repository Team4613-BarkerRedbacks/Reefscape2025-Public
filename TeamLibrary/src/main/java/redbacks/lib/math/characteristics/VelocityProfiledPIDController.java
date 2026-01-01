package redbacks.lib.math.characteristics;

import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

public class VelocityProfiledPIDController {
    private PIDController controller;
    private TrapezoidProfile profile;
    private double period;
    private double kPVelocity;

    private TrapezoidProfile.State goal = new TrapezoidProfile.State();
    private TrapezoidProfile.State setpoint = new TrapezoidProfile.State();

    public VelocityProfiledPIDController(
            double kPPosition,
            double kPVelocity,
            double kD,
            TrapezoidProfile.Constraints constraints,
            double period) {
        this.kPVelocity = kPVelocity;
        this.controller = new PIDController(kPPosition, 0, kD, period);
        this.profile = new TrapezoidProfile(constraints);
        this.period = period;
    }

    public void setGoal(double goal) {
        this.goal = new TrapezoidProfile.State(goal, 0);
    }

    public void reset(TrapezoidProfile.State measurement) {
        controller.reset();
        setpoint = measurement;
    }

    public void reset(double measuredPosition, double measuredVelocity) {
        reset(new TrapezoidProfile.State(measuredPosition, measuredVelocity));
    }

    public double calculate(double currentPosition, double currentVelocity) {
        setpoint = profile.calculate(period, setpoint, goal);

        double velocityError = setpoint.velocity - currentVelocity;

        return controller.calculate(currentPosition, setpoint.position) + kPVelocity * velocityError;
    }
}
