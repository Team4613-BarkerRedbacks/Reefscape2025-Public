package arachne4.lib.sequences;

import static arachne4.lib.sequences.Actionable.REPEAT;
import static org.junit.jupiter.api.Assertions.assertTimeoutPreemptively;
import static org.mockito.ArgumentMatchers.any;
import static org.mockito.Mockito.*;
import java.time.Duration;
import org.junit.jupiter.api.Test;
import arachne4.lib.sequences.actions.Action;
import arachne4.lib.sequences.actions.Action.ActionState;

public class TestActionable_REPEAT extends ActionableTestBase {
    @Test
    void REPEAT_runsFunctionOncePerFrame() {
        Runnable runnable = mock(Runnable.class);

        conductor.add(REPEAT(runnable));

        assertTimeoutPreemptively(Duration.ofSeconds(1), conductor::run);
        verify(runnable, times(1)).run();

        assertTimeoutPreemptively(Duration.ofSeconds(1), conductor::run);
        verify(runnable, times(2)).run();
    }

    @Test
    void REPEAT_runsOngoingActionableOncePerFrame() {
        Action action = mock(Action.class);
        when(action.act()).thenReturn(ActionState.RUNNING);

        Actionable actionable = mock(Actionable.class);
        when(actionable.asAction(any(), any())).thenReturn(action);

        conductor.add(REPEAT(actionable));

        assertTimeoutPreemptively(Duration.ofSeconds(1), conductor::run);
        verify(actionable, times(1)).asAction(any(), any());
        verify(action, times(1)).act();

        assertTimeoutPreemptively(Duration.ofSeconds(1), conductor::run);
        verify(actionable, times(1)).asAction(any(), any());
        verify(action, times(2)).act();
    }

    @Test
    void REPEAT_runsConcludingActionableOncePerFrame() {
        Action action = mock(Action.class);
        when(action.act()).thenReturn(ActionState.FINISHED);

        Actionable actionable = mock(Actionable.class);
        when(actionable.asAction(any(), any())).thenReturn(action);

        conductor.add(REPEAT(actionable));

        assertTimeoutPreemptively(Duration.ofSeconds(1), conductor::run);
        verify(actionable, times(1)).asAction(any(), any());
        verify(action, times(1)).act();

        assertTimeoutPreemptively(Duration.ofSeconds(1), conductor::run);
        verify(actionable, times(2)).asAction(any(), any());
        verify(action, times(2)).act();
    }
}
