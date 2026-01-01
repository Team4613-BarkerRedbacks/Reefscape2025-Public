package arachne4.lib.sequences.context;

@FunctionalInterface
public interface ContextualCondition {
    boolean test(boolean value, ActionContext context);
}
