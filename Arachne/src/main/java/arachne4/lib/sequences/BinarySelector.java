package arachne4.lib.sequences;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.function.Predicate;
import arachne4.lib.sequences.actions.Action;
import arachne4.lib.sequences.actions.ActionWrapper;
import arachne4.lib.sequences.actions.HostAction;
import arachne4.lib.sequences.context.ActionContext;

public class BinarySelector implements Actionable {
    protected final List<BinaryOption> options;
    protected Actionable actionableAsElse;

    public BinarySelector() {
        this(null);
    }

    public BinarySelector(Actionable actionableAsElse, BinaryOption... options) {
        this.actionableAsElse = actionableAsElse;
        this.options = new ArrayList<BinaryOption>(Arrays.asList(options));
    }

    public BinarySelector addOption(Predicate<ActionContext> condition, Actionable actionable) {
        options.add(new BinaryOption(condition, actionable));
        return this;
    }

    public BinarySelector setElse(Actionable actionable) {
        this.actionableAsElse = actionable;
        return this;
    }

    @Override
    public Action asAction(HostAction host, ActionContext context) {
        return new ActionWrapper(host, context) {
            @Override
            protected Action getNextAction(boolean isFirst) {
                if (!isFirst) return null;

                for (BinaryOption option : options) {
                    if (option.test(context)) return option.asAction(this, context);
                }

                return actionableAsElse != null ? actionableAsElse.asAction(this, context) : null;
            }
        };
    }

    public static class BinaryOption implements Actionable, Predicate<ActionContext> {
        protected final Predicate<ActionContext> condition;
        protected final Actionable actionable;

        public BinaryOption(Predicate<ActionContext> condition, Actionable actionable) {
            this.condition = condition;
            this.actionable = actionable;
        }

        @Override
        public boolean test(ActionContext context) {
            return condition.test(context);
        }

        @Override
        public Action asAction(HostAction host, ActionContext context) {
            return actionable.asAction(host, context);
        }
    }
}
