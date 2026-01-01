package arachne4.lib.sequences.context;

import static arachne4.lib.sequences.Actionable.*;
import static org.assertj.core.api.Assertions.assertThat;
import static org.mockito.ArgumentMatchers.*;
import static org.mockito.Mockito.*;
import java.util.function.Consumer;
import org.junit.jupiter.api.Test;
import arachne4.lib.sequences.Actionable;
import arachne4.lib.sequences.ActionableTestBase;
import arachne4.lib.sequences.context.ContextKey.BooleanContextKey;
import arachne4.lib.sequences.context.ContextKey.DoubleContextKey;

public class TestActionContext extends ActionableTestBase {
    @Test
    void contextCanBeModifiedByActions() {
        ActionContext context = new ActionContext();
        ContextKey<String> key = new ContextKey<>();

        conductor.add(DO((contextInternal) -> contextInternal.put(key, "test")), null, context);
        conductor.run();

        assertThat(context.get(key)).isEqualTo("test");
    }

    @Test
    void contextCanBeReadByActions() {
        ContextKey<String> key = new ContextKey<>();

        @SuppressWarnings("unchecked")
        Consumer<ActionContext> reader = (Consumer<ActionContext>) mock(Consumer.class);

        conductor.add(
            SEQUENCE(
                DO((context) -> context.put(key, "test")),
                DO(reader)));

        conductor.run();

        verify(reader).accept(argThat((context) -> context.get(key).equals("test")));
    }

    @Test
    void contextDoubleValuesCanBeReadByActions() {
        DoubleContextKey key = new DoubleContextKey();

        @SuppressWarnings("unchecked")
        Consumer<ActionContext> reader = (Consumer<ActionContext>) mock(Consumer.class);

        conductor.add(
            SEQUENCE(
                DO((context) -> context.put(key, 46.13)),
                DO(reader)));

        conductor.run();

        verify(reader).accept(argThat((context) -> context.get(key) == 46.13));
    }

    @Test
    void contextBooleanValuesCanBeReadByActions() {
        BooleanContextKey key = new BooleanContextKey();

        @SuppressWarnings("unchecked")
        Consumer<ActionContext> reader = (Consumer<ActionContext>) mock(Consumer.class);

        conductor.add(
            SEQUENCE(
                DO((context) -> context.put(key, true)),
                DO(reader)));

        conductor.run();

        verify(reader).accept(argThat((context) -> context.get(key)));
    }

    @Test
    void contextIsSeparateBetweenUnrelatedConcurrentActions() {
        ContextKey<String> key = new ContextKey<>();

        @SuppressWarnings("unchecked")
        Consumer<ActionContext> reader = (Consumer<ActionContext>) mock(Consumer.class);
        doAnswer(invocation -> {
            assertThat(((ActionContext) invocation.getArgument(0)).get(key)).isNull();
            return null;
        }).when(reader).accept(any());

        Actionable actionable = SEQUENCE(
            DO(reader),
            DO((context) -> context.put(key, "test")));

        conductor.add(actionable);
        conductor.add(actionable);
        conductor.run();

        verify(reader, times(2)).accept(any());
    }

    @Test
    void contextIsSeparateBetweenUnrelatedSubsequentActions() {
        ContextKey<String> key = new ContextKey<>();

        @SuppressWarnings("unchecked")
        Consumer<ActionContext> reader = (Consumer<ActionContext>) mock(Consumer.class);
        doAnswer(invocation -> {
            assertThat(((ActionContext) invocation.getArgument(0)).get(key)).isNull();
            return null;
        }).when(reader).accept(any());

        Actionable actionable = SEQUENCE(
            DO(reader),
            DO((context) -> context.put(key, "test")));

        conductor.add(actionable);
        conductor.run();

        assertThat(conductor.hasActions()).isFalse();

        conductor.add(actionable);
        conductor.run();

        verify(reader, times(2)).accept(any());
    }
}
