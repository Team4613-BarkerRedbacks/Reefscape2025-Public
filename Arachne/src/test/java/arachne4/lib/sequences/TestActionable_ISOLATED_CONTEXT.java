package arachne4.lib.sequences;

import static arachne4.lib.sequences.Actionable.*;
import static org.mockito.ArgumentMatchers.argThat;
import static org.mockito.Mockito.*;
import java.util.function.Consumer;
import org.junit.jupiter.api.Test;
import arachne4.lib.sequences.context.ActionContext;
import arachne4.lib.sequences.context.ContextKey;

public class TestActionable_ISOLATED_CONTEXT extends ActionableTestBase {
    @Test
    void ISOLATED_CONTEXT_runsContentsWithSeparateContext() {
        ContextKey<String> key = new ContextKey<>();

        @SuppressWarnings("unchecked")
        Consumer<ActionContext> reader = mock(Consumer.class);

        conductor.add(
            SEQUENCE(
                DO((context) -> context.put(key, "test")),
                ISOLATED_CONTEXT(DO(reader))));

        conductor.run();

        verify(reader).accept(argThat((context) -> context.get(key) == null));
    }

    @Test
    void ISOLATED_CONTEXT_preservesOriginalContext() {
        ContextKey<String> key = new ContextKey<>();

        @SuppressWarnings("unchecked")
        Consumer<ActionContext> reader = mock(Consumer.class);

        conductor.add(
            SEQUENCE(
                DO((context) -> context.put(key, "test")),
                ISOLATED_CONTEXT(DO((context) -> context.put(key, "other value"))),
                DO(reader)));

        conductor.run();

        verify(reader).accept(argThat((context) -> context.get(key).equals("test")));
    }
}
