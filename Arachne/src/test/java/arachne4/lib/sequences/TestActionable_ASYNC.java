package arachne4.lib.sequences;

import static arachne4.lib.sequences.Actionable.ASYNC;
import static org.assertj.core.api.Assertions.assertThat;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.*;
import java.util.function.Consumer;
import java.util.function.Supplier;
import org.junit.jupiter.api.Test;
import arachne4.lib.sequences.actions.AsyncAction;
import arachne4.lib.sequences.context.ActionContext;
import arachne4.lib.sequences.context.ContextKey;

public class TestActionable_ASYNC extends ActionableTestBase {
    private class TestTask implements Runnable {
        boolean shouldTaskEnd = false;

        @Override
        public void run() {
            while (!shouldTaskEnd) loop();
            end();
        }

        void loop() {}

        void end() {}
    }

    private class TestTaskWithResult implements Supplier<Integer> {
        boolean shouldTaskEnd = false;

        @Override
        public Integer get() {
            while (!shouldTaskEnd) loop();
            return end();
        }

        void loop() {}

        Integer end() {
            return 4613;
        }
    }

    @Test
    void ASYNC_runsFunctionInSeparateThread() throws InterruptedException {
        TestTask task = spy(new TestTask());

        conductor.add(ASYNC(task));
        conductor.run();
        AsyncAction<?> action = getFirstActionInConductor();

        // The thread is running but not ending
        verify(task, timeout(1000).atLeast(2)).loop();
        verify(task, never()).end();

        conductor.run();
        assertThat(conductor.hasActions()).isTrue();

        // As soon as the thread ends, the action does on the next robot loop
        task.shouldTaskEnd = true;
        action.waitForAsyncCompletion(1000);
        verify(task).end();

        assertThat(conductor.hasActions()).isTrue();
        conductor.run();
        assertThat(conductor.hasActions()).isFalse();
    }

    @Test
    void ASYNC_runsCallbackWithAsyncResult() throws InterruptedException {
        TestTaskWithResult supplier = spy(new TestTaskWithResult());

        @SuppressWarnings("unchecked")
        Consumer<Integer> consumer = mock(Consumer.class);

        conductor.add(ASYNC(supplier, consumer));
        conductor.run();
        AsyncAction<?> action = getFirstActionInConductor();

        // The supplier should run in a separate thread
        verify(supplier, never()).end();
        supplier.shouldTaskEnd = true;
        action.waitForAsyncCompletion(1000);
        verify(supplier).end();

        // The consumer should only be called on the next robot loop
        verify(consumer, never()).accept(any());
        conductor.run();
        verify(consumer).accept(4613);
    }

    @Test
    void ASYNC_storesAsyncResultInContext() throws InterruptedException {
        ActionContext context = new ActionContext();
        ContextKey<Integer> key = new ContextKey<>();

        TestTaskWithResult supplier = spy(new TestTaskWithResult());

        conductor.add(ASYNC(supplier, key).asAction(null, context));
        conductor.run();
        AsyncAction<?> action = getFirstActionInConductor();

        // The supplier should run in a separate thread
        verify(supplier, never()).end();
        supplier.shouldTaskEnd = true;
        action.waitForAsyncCompletion(1000);
        verify(supplier).end();

        // The values should be stored in the context on the next robot loop
        assertThat(context.get(key)).isNull();
        conductor.run();
        assertThat(context.get(key)).isEqualTo(4613);
    }

    private AsyncAction<?> getFirstActionInConductor() {
        return (AsyncAction<?>) conductor.actions.stream().findFirst().get();
    }

    /**
     * This function isn't run as a test, but will fail to compile if any
     * lambda parameters can't be disambiguated.
     */
    void disambiguation() {
        ASYNC(() -> {});
        ASYNC(() -> 4613, (x) -> {});
        ASYNC(() -> 4613, (context, x) -> {});
        ASYNC(() -> 4613, new ContextKey<>());
        ASYNC((context) -> () -> {});
        ASYNC((context) -> () -> 4613, (x) -> {});
        ASYNC((context) -> () -> 4613, (context, x) -> {});
        ASYNC((context) -> () -> 4613, new ContextKey<>());
    }
}
