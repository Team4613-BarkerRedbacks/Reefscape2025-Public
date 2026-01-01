package arachne4.lib.sequences;

import java.util.function.BooleanSupplier;
import java.util.function.Predicate;
import java.util.function.Supplier;
import arachne4.lib.function.BooleanPredicate;
import arachne4.lib.sequences.actions.Action;
import arachne4.lib.sequences.actions.HostAction;
import arachne4.lib.sequences.context.ActionContext;
import arachne4.lib.sequences.context.ContextualCondition;

@FunctionalInterface
public interface Untilable extends Actionable {
    Action asAction(HostAction host, ActionContext context, BooleanPredicate conditionModifier);

    @Override
    default Action asAction(HostAction host, ActionContext context) {
        return asAction(host, context, BooleanPredicate.identity());
    }

    default Actionable UNSAFE_UNTIL(BooleanSupplier condition) {
        return UNSAFE_UNTIL((value) -> condition.getAsBoolean());
    }

    default Actionable UNSAFE_UNTIL(BooleanPredicate conditionModifier) {
        return UNTIL(() -> conditionModifier);
    }

    default Actionable UNTIL(Supplier<BooleanPredicate> conditionModifierSupplier) {
        return (host, context) -> asAction(host, context, conditionModifierSupplier.get());
    }

    default Actionable UNSAFE_UNTIL_WITH_CONTEXT(Predicate<ActionContext> condition) {
        return (host, context) -> asAction(host, context, (value) -> condition.test(context));
    }

    default Actionable UNSAFE_UNTIL_WITH_CONTEXT(ContextualCondition conditionModifier) {
        return (host, context) -> asAction(host, context, (value) -> conditionModifier.test(value, context));
    }

    default Actionable UNTIL_WITH_CONTEXT(Supplier<ContextualCondition> conditionModifierSupplier) {
        return (host, context) -> {
            ContextualCondition predicate = conditionModifierSupplier.get();
            return asAction(host, context, (value) -> predicate.test(value, context));
        };
    }
}
