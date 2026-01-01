package redbacks.robot.willow.subsystems.candle;

import com.ctre.phoenix.led.Animation;
import com.ctre.phoenix.led.FireAnimation;
import com.ctre.phoenix.led.StrobeAnimation;
import arachne4.lib.behaviours.Behaviour;
import arachne4.lib.behaviours.BehaviourManager;
import arachne4.lib.scheduler.Scheduler;
import arachne4.lib.subsystems.Subsystem;
import edu.wpi.first.units.Units;
import edu.wpi.first.wpilibj.DriverStation;
import redbacks.field.GameConstants;
import redbacks.robot.Objective;
import redbacks.robot.Objective.ObjectiveType;
import redbacks.robot.willow.Willow;
import redbacks.robot.willow.io.WillowIOProvider;

public class Candle extends Subsystem {
    private final CandleIO io;

    private final Willow robot;

    private final BehaviourManager<Behaviour> animationBehaviours;

    public Candle(Willow robot, WillowIOProvider io) {
        super(robot);
        this.io = io.getCandleIO();
        this.robot = robot;
        this.animationBehaviours = new BehaviourManager<Behaviour>(this, stop);
        registerHandler(Scheduler.EXECUTE, animationBehaviours);
    }

    private final Behaviour stop = Behaviour.thatRunsOnce(
        () -> setAnimations(
            new Animation[] {
                null,
                null
            }));

    private final Behaviour humanPlayerStrobe = Behaviour.thatRunsOnce(
        () -> setAnimations(
            new Animation[] {
                new StrobeAnimation(255, 255, 255, 255, 1, 40, 8),
                null
            }));

    private final Behaviour timeWarning30Seconds = Behaviour.thatRunsOnce(
        () -> setAnimations(
            new Animation[] {
                new StrobeAnimation(255, 0, 255, 0, 0.05, 10, 8),
                new StrobeAnimation(255, 0, 255, 0, 0.05, 10, 8 + 20)
            }));

    private final Behaviour timeWarning20Seconds = Behaviour.thatRunsOnce(
        () -> setAnimations(
            new Animation[] {
                new StrobeAnimation(255, 0, 255, 0, 0.2, 10, 8),
                new StrobeAnimation(255, 0, 255, 0, 0.2, 10, 8 + 20)
            }));

    private final Behaviour FIRE = Behaviour.thatRunsOnce(
        () -> setAnimations(
            new Animation[] {
                new FireAnimation(1, 0.5, 20, 0.6, 0.3, false, 8),
                new FireAnimation(1, 0.5, 20, 0.6, 0.3, false, 8 + 20)
            }));

    private void setAnimations(Animation[] animations) {
        io.setAnimations(animations);
    }

    {
        registerHandler(Scheduler.EXECUTE, this::manageCandleState);
    }
    public void manageCandleState() {
        double timeLeft = DriverStation.getMatchTime();

        int red = 0;
        int blue = 0;

        if (DriverStation.isDisabled()) {
            animationBehaviours.changeToModeIfNotAlreadyIn(FIRE);
        }
        else if (robot.getDistanceToTarget().plus(GameConstants.CORAL_COMPENSATION_OFFSET).lte(GameConstants.TWO_CORAL_DISTANCE)
            && robot.getObjective().type == ObjectiveType.CORAL) {
                int ledsFromReef = (int) Math.ceil(
                    Math.abs(
                        (robot.getDistanceToTarget().in(Units.Meters) + GameConstants.CORAL_COMPENSATION_OFFSET.in(Units.Meters))
                            / GameConstants.TWO_CORAL_DISTANCE.in(Units.Meters)) * 20);
                io.setLeds(0, 255, 0, 8, ledsFromReef);
                io.setLeds(0, 255, 0, 28, ledsFromReef);
                io.setLeds(255, 255, 255, 8 + ledsFromReef, 20 - ledsFromReef);
                io.setLeds(255, 255, 255, 28 + ledsFromReef, 20 - ledsFromReef);
                animationBehaviours.changeToModeIfNotAlreadyIn(stop);
            }
        else {
            if (robot.hasGamePiece()) blue = 255;
            else red = 255;

            if (robot.getObjective() == Objective.INTAKE_HP && !robot.hasGamePiece()) {
                animationBehaviours.changeToModeIfNotAlreadyIn(humanPlayerStrobe);
            }
            else if (timeLeft <= 30 && timeLeft >= 28) {
                io.setLeds(red, 0, blue, 8 + 10, 10);
                io.setLeds(red, 0, blue, 28 + 10, 10);
                animationBehaviours.changeToModeIfNotAlreadyIn(timeWarning30Seconds);
            }
            else if (timeLeft <= 20 && timeLeft >= 18) {
                io.setLeds(red, 0, blue, 8 + 10, 10);
                io.setLeds(red, 0, blue, 28 + 10, 10);
                animationBehaviours.changeToModeIfNotAlreadyIn(timeWarning20Seconds);
            }
            else if (timeLeft <= 10 && timeLeft >= 0) {
                int intTimeLeft = (int) Math.ceil(timeLeft);
                io.setLeds(red, 0, blue, 8 + 10, 10);
                io.setLeds(red, 0, blue, 28 + 10, 10);
                if (robot.isClimberEngaged()) {
                    io.setLeds(0, 255, 0, 8 + intTimeLeft, 10 - intTimeLeft);
                    io.setLeds(0, 255, 0, 28 + intTimeLeft, 10 - intTimeLeft);
                }
                else {
                    io.setLeds(0, 0, 0, 8 + intTimeLeft, 10 - intTimeLeft);
                    io.setLeds(0, 0, 0, 28 + intTimeLeft, 10 - intTimeLeft);
                }
                io.setLeds(255, 0, 255, 8, (intTimeLeft));
                io.setLeds(255, 0, 255, 28, (intTimeLeft));
                animationBehaviours.changeToModeIfNotAlreadyIn(stop);
            }
            else {
                animationBehaviours.changeToModeIfNotAlreadyIn(stop);
                io.setLeds(red, 0, blue, 8, 40);
            }
        }
    }
}
