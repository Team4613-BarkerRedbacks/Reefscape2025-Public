package arachne4.lib.sequences.actions;

import arachne4.lib.function.BooleanPredicate;
import arachne4.lib.sequences.context.ActionContext;

public abstract class HostAction extends Action {
    public HostAction(HostAction host, ActionContext context) {
        super(host, context);
    }

    public HostAction(HostAction host, ActionContext context, BooleanPredicate conditionModifier) {
        super(host, context, conditionModifier);
    }

    @Override
    public void interrupt() {
        interruptChildren();
        super.interrupt();
    }

    @Override
    protected void handleInterruptFromHost() {
        interruptChildren();
        super.handleInterruptFromHost();
    }

    protected abstract void interruptChildren();
    protected abstract void handleInterruptFromChild(Action interruptSource);
}
