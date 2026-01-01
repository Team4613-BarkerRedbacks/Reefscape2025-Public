package arachne4.lib.behaviours;

import java.util.Objects;
import arachne4.lib.scheduler.EventTypeSystem.DataEvent;
import arachne4.lib.scheduler.SchedulerProvider;
import arachne4.lib.scheduler.SchedulerProviderBase;

public class BehaviourManager<BehaviourT extends Behaviour> extends SchedulerProviderBase implements Runnable {
    protected BehaviourT currentMode;

    public DataEvent<BehaviourT> onEnter = new DataEvent<>(),
            run = new DataEvent<>(),
            onLeave = new DataEvent<>();

    public BehaviourManager(SchedulerProvider schedulerProvider, BehaviourT initialMode) {
        super(schedulerProvider.getScheduler());

        currentMode = initialMode;
        enterCurrentMode();
    }

    public void run() {
        currentMode.run();

        getScheduler().fire(run, currentMode);
    }

    public void changeToMode(BehaviourT mode) {
        leaveCurrentMode();

        currentMode = mode;
        enterCurrentMode();
    }

    public void changeToModeIfNotAlreadyIn(BehaviourT mode) {
        if (!Objects.equals(currentMode, mode)) {
            changeToMode(mode);
        }
    }

    protected void enterCurrentMode() {
        currentMode.onEnterMode();

        getScheduler().fire(onEnter, currentMode);
    }

    protected void leaveCurrentMode() {
        currentMode.onLeaveMode();

        getScheduler().fire(onLeave, currentMode);
    }

    public BehaviourT getCurrentMode() {
        return currentMode;
    }
}
