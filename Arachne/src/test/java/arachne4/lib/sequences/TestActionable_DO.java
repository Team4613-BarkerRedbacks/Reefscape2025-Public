package arachne4.lib.sequences;

import static arachne4.lib.sequences.Actionable.DO;
import static org.assertj.core.api.Assertions.assertThat;
import static org.mockito.Mockito.*;
import org.junit.jupiter.api.Test;

public class TestActionable_DO extends ActionableTestBase {
    @Test
    void DO_runsFunction() {
        Runnable runnable = mock(Runnable.class);

        conductor.add(DO(runnable));

        conductor.run();
        verify(runnable, times(1)).run();
    }

    @Test
    void DO_runsFunctionOnlyOnce() {
        Runnable runnable = mock(Runnable.class);

        conductor.add(DO(runnable));

        conductor.run();
        conductor.run();
        verify(runnable, times(1)).run();

        assertThat(conductor.hasActions()).isFalse();
    }
}
