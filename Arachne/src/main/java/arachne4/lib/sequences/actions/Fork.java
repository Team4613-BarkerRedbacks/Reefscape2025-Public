package arachne4.lib.sequences.actions;

import java.util.Arrays;
import java.util.Collection;
import java.util.LinkedHashSet;
import java.util.Set;
import arachne4.lib.function.BooleanPredicate;
import arachne4.lib.sequences.ActionConductor;
import arachne4.lib.sequences.Actionable;
import arachne4.lib.sequences.Untilable;
import arachne4.lib.sequences.context.ActionContext;

public class Fork implements Untilable {
    protected final Set<Actionable> actionables;

    public Fork(Actionable... actionables) {
        this.actionables = new LinkedHashSet<Actionable>(Arrays.asList(actionables));
    }

    public void add(Actionable actionable) {
        actionables.add(actionable);
    }

    public void clear() {
        actionables.clear();
    }

    @Override
    public Action asAction(HostAction host, ActionContext context, BooleanPredicate conditionModifier) {
        return new ForkAction(host, context, conditionModifier, actionables);
    }

    protected class ForkAction extends HostAction {
        protected final ActionConductor scheduler;

        protected ForkAction(
                HostAction host,
                ActionContext context,
                BooleanPredicate conditionModifier,
                Collection<Actionable> actionables) {
            super(host, context, conditionModifier);

            this.scheduler = new ActionConductor();
            for (Actionable actionable : actionables) scheduler.add(actionable, this, context);
        }

        @Override
        protected void execute() {
            scheduler.run();
        }

        @Override
        protected boolean isFinished() {
            return !scheduler.hasActions();
        }

        @Override
        protected void interruptChildren() {
            scheduler.interrupt();
        }

        @Override
        protected void handleInterruptFromChild(Action interruptSource) { /* Do nothing */ }
    }
}
