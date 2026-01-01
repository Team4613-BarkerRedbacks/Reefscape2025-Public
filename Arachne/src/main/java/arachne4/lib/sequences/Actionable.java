package arachne4.lib.sequences;

import java.util.ArrayList;
import java.util.function.BiConsumer;
import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Function;
import java.util.function.Predicate;
import java.util.function.Supplier;
import arachne4.lib.function.BooleanPredicate;
import arachne4.lib.sequences.BinarySelector.BinaryOption;
import arachne4.lib.sequences.actions.Action;
import arachne4.lib.sequences.actions.ActionWrapper;
import arachne4.lib.sequences.actions.AsyncAction;
import arachne4.lib.sequences.actions.Fork;
import arachne4.lib.sequences.actions.HostAction;
import arachne4.lib.sequences.conditions.Clock;
import arachne4.lib.sequences.context.ActionContext;
import arachne4.lib.sequences.context.ContextKey;
import edu.wpi.first.units.measure.Time;

@FunctionalInterface
public interface Actionable {
    Action asAction(HostAction host, ActionContext context);

    // --------------------
    // Basic actionables
    // --------------------

    public static Actionable DO_NOTHING() {
        return Action::new;
    }

    public static Actionable DO(Runnable task) {
        return DO((context) -> task.run());
    }

    public static Actionable DO(Consumer<ActionContext> task) {
        return (host, context) -> new Action(host, context) {
            @Override
            protected void initialize() {
                task.accept(context);
            };
        };
    }

    public static Untilable SEQUENCE(Actionable... actionables) {
        return new Sequence(actionables);
    }

    // --------------------
    // Waiting
    // --------------------

    public static Untilable WAIT() {
        return (host, context, conditionModifier) -> new Action(host, context, conditionModifier) {
            @Override
            protected boolean isFinished() {
                return false;
            };
        };
    }

    public static Untilable WAIT(Time delay) {
        return (host, context, conditionModifier) -> new Action(host, context, conditionModifier) {
            BooleanSupplier condition = Clock.delay(delay);

            @Override
            protected boolean isFinished() {
                return condition.getAsBoolean();
            };
        };
    }

    public static Actionable YIELD() {
        return (host, context) -> new Action(host, context) {
            boolean isFirstExecution = true;

            @Override
            protected boolean isFinished() {
                if (isFirstExecution) {
                    isFirstExecution = false;
                    return false;
                }

                return true;
            }
        };
    }

    // --------------------
    // Multithreading
    // --------------------

    public static Actionable ASYNC(Runnable task) {
        return ASYNC(() -> {
            task.run();
            return null;
        }, (unusedContext, unusedResult) -> {});
    }

    public static Actionable ASYNC(Function<ActionContext, Runnable> taskSupplier) {
        return (host, context) -> {
            var task = taskSupplier.apply(context);
            return new AsyncAction<>(host, context, () -> {
                task.run();
                return null;
            }, (unusedContext, unusedResult) -> {});
        };
    }

    public static <T> Actionable ASYNC(Supplier<T> task, ContextKey<T> keyToStoreInContext) {
        return ASYNC(task, (context, result) -> context.put(keyToStoreInContext, result));
    }

    public static <T> Actionable ASYNC(Function<ActionContext, Supplier<T>> taskSupplier, ContextKey<T> keyToStoreInContext) {
        return ASYNC(taskSupplier, (context, result) -> context.put(keyToStoreInContext, result));
    }

    public static <T> Actionable ASYNC(Supplier<T> task, Consumer<T> resultConsumer) {
        return ASYNC(task, (unusedContext, result) -> resultConsumer.accept(result));
    }

    public static <T> Actionable ASYNC(Function<ActionContext, Supplier<T>> taskSupplier, Consumer<T> resultConsumer) {
        return ASYNC(taskSupplier, (unusedContext, result) -> resultConsumer.accept(result));
    }

    public static <T> Actionable ASYNC(Supplier<T> task, BiConsumer<ActionContext, T> resultConsumer) {
        return (host, context) -> new AsyncAction<>(host, context, task, resultConsumer);
    }

    public static <T> Actionable ASYNC(Function<ActionContext, Supplier<T>> taskSupplier, BiConsumer<ActionContext, T> resultConsumer) {
        return (host, context) -> new AsyncAction<>(host, context, taskSupplier.apply(context), resultConsumer);
    }

    // --------------------
    // Multi-actions
    // --------------------

    public static Split SPLIT(Actionable actionable) {
        return new Split(actionable);
    }

    public static Split SPLIT(Actionable... sequence) {
        return SPLIT(SEQUENCE(sequence));
    }

    public static final class Split implements Untilable {
        protected final Fork fork;

        protected Split(Actionable actionable) {
            this.fork = new Fork(actionable);
        }

        public final Split AND(Actionable actionable) {
            fork.add(actionable);
            return this;
        }

        public final Split AND(Actionable... sequence) {
            return AND(Actionable.SEQUENCE(sequence));
        }

        @Override
        public final Action asAction(HostAction host, ActionContext context, BooleanPredicate conditionModifier) {
            return fork.asAction(host, context, conditionModifier);
        }
    }

    // --------------------
    // Repetition
    // --------------------

    public static Repeat REPEAT(Runnable task) {
        return REPEAT((context) -> task.run());
    }

    public static Repeat REPEAT(Consumer<ActionContext> task) {
        return new Repeat(task);
    }

    public static RepeatActionable REPEAT(Actionable actionable) {
        return new RepeatActionable(actionable);
    }

    public static RepeatActionable REPEAT(Actionable... sequence) {
        return REPEAT(SEQUENCE(sequence));
    }

    public static final class Repeat implements Untilable {
        protected final Consumer<ActionContext> task;

        protected Repeat(Consumer<ActionContext> task) {
            this.task = task;
        }

        @Override
        public Action asAction(HostAction host, ActionContext context, BooleanPredicate conditionModifier) {
            return new Action(host, context, conditionModifier) {
                @Override
                protected void execute() {
                    Repeat.this.task.accept(context);
                }

                @Override
                protected boolean isFinished() {
                    return false;
                }
            };
        }
    }

    public static final class RepeatActionable implements Untilable {
        private static final Actionable YIELD_AFTER_LOOP = Actionable.YIELD();

        protected final Actionable actionable;

        protected RepeatActionable(Actionable actionable) {
            this.actionable = actionable;
        }

        @Override
        public Action asAction(HostAction host, ActionContext context, BooleanPredicate conditionModifier) {
            return new ActionWrapper(host, context, conditionModifier) {
                boolean isNextYield;

                @Override
                protected Action getNextAction(boolean isFirst) {
                    if (isFirst) isNextYield = false;

                    if (isNextYield) {
                        isNextYield = false;
                        return YIELD_AFTER_LOOP.asAction(this, context);
                    }
                    else {
                        isNextYield = true;
                        return RepeatActionable.this.actionable.asAction(this, context);
                    }
                }
            };
        }
    }

    // --------------------
    // Selection
    // --------------------

    public static If IF(BooleanSupplier condition) {
        return new If((context) -> condition.getAsBoolean());
    }

    public static If IF(Predicate<ActionContext> condition) {
        return new If(condition);
    }

    public static final class If {
        protected final BinarySelector selector;
        protected final Predicate<ActionContext> condition;

        protected If(Predicate<ActionContext> condition) {
            this(new BinarySelector(), condition);
        }

        protected If(BinarySelector selector, Predicate<ActionContext> condition) {
            this.selector = selector;
            this.condition = condition;
        }

        public final IfThen THEN(Actionable actionable) {
            return new IfThen(selector.addOption(condition, actionable));
        }

        public final IfThen THEN(Actionable... sequence) {
            return THEN(Actionable.SEQUENCE(sequence));
        }
    }

    public static final class IfThen implements Actionable {
        protected final BinarySelector selector;

        protected IfThen(BinarySelector selector) {
            this.selector = selector;
        }

        @Override
        public final Action asAction(HostAction host, ActionContext context) {
            return selector.asAction(host, context);
        }

        public final If ELSE_IF(BooleanSupplier condition) {
            return new If(selector, (context) -> condition.getAsBoolean());
        }

        public final If ELSE_IF(Predicate<ActionContext> condition) {
            return new If(selector, condition);
        }

        public final Actionable ELSE(Actionable actionable) {
            return selector.setElse(actionable);
        }

        public final Actionable ELSE(Actionable... sequence) {
            return ELSE(Actionable.SEQUENCE(sequence));
        }
    }

    public static Try TRY(Actionable mainPath) {
        return new Try(mainPath, new ArrayList<>());
    }

    public static class Try {
        protected final Actionable mainPath;
        protected final ArrayList<BinaryOption> catches;

        protected Try(Actionable mainPath, ArrayList<BinaryOption> catches) {
            this.mainPath = mainPath;
            this.catches = catches;
        }

        public final TryCatch IF(BooleanSupplier condition) {
            return IF((context) -> condition.getAsBoolean());
        }

        public final TryCatch IF(Predicate<ActionContext> condition) {
            return new TryCatch(mainPath, catches, condition);
        }

        public final TryCatchThen STOP_IF(BooleanSupplier condition) {
            return STOP_IF((context) -> condition.getAsBoolean());
        }

        public final TryCatchThen STOP_IF(Predicate<ActionContext> condition) {
            return IF(condition).STOP_THEN(Actionable.DO_NOTHING());
        }
    }

    public static final class TryCatch {
        protected final Actionable mainPath;
        protected final ArrayList<BinaryOption> catches;
        protected final Predicate<ActionContext> condition;

        protected TryCatch(Actionable mainPath, ArrayList<BinaryOption> catches, Predicate<ActionContext> condition) {
            this.mainPath = mainPath;
            this.catches = catches;
            this.condition = condition;
        }

        public final TryCatchThen STOP_THEN(Actionable actionable) {
            catches.add(new BinaryOption(condition, actionable));

            return new TryCatchThen(mainPath, catches);
        }

        public final TryCatchThen STOP_THEN(Actionable... sequence) {
            return STOP_THEN(Actionable.SEQUENCE(sequence));
        }
    }

    public static final class TryCatchThen extends Try implements Actionable {
        protected TryCatchThen(Actionable mainPath, ArrayList<BinaryOption> catches) {
            super(mainPath, catches);
        }

        public final Actionable IF_NOT_STOPPED(Actionable ifCompletesActionable) {
            return (host, context) -> new ActionWrapper(host, context) {
                Action mainPathAction;

                @Override
                protected void initialize() {
                    super.initialize();
                    this.mainPathAction = currentAction;
                }

                @Override
                protected void execute() {
                    if (currentAction == mainPathAction) {
                        for (BinaryOption catchOption : catches) {
                            if (catchOption.condition.test(context)) {
                                mainPathAction.interrupt();
                                currentAction = catchOption.asAction(this, context);
                                break;
                            }
                        }
                    }

                    super.execute();
                }

                @Override
                protected Action getNextAction(boolean isFirst) {
                    return isFirst ? mainPath.asAction(this, context)
                        : currentAction == mainPathAction ? ifCompletesActionable.asAction(this, context)
                        : null;
                }
            };
        }

        public final Actionable IF_NOT_STOPPED(Actionable... ifCompletesSequence) {
            return IF_NOT_STOPPED(Actionable.SEQUENCE(ifCompletesSequence));
        }

        @Override
        public Action asAction(HostAction host, ActionContext context) {
            return IF_NOT_STOPPED(Actionable.DO_NOTHING()).asAction(host, context);
        }
    }

    // --------------------
    // Context manipulation
    // --------------------

    public static Actionable ISOLATED_CONTEXT(Actionable actionableWithIsolatedContext) {
        return (host, context) -> new ActionWrapper(host, new ActionContext()) {
            @Override
            protected Action getNextAction(boolean isFirst) {
                return isFirst ? actionableWithIsolatedContext.asAction(this, context) : null;
            }
        };
    }

    public static Actionable ISOLATED_CONTEXT(Actionable... sequenceWithIsolatedContext) {
        return ISOLATED_CONTEXT(SEQUENCE(sequenceWithIsolatedContext));
    }
}
