package arachne4.lib.sequences;

import static arachne4.lib.sequences.Actionable.*;
import static org.assertj.core.api.Assertions.assertThat;
import static org.mockito.Mockito.*;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

public class TestActionable_TRY extends ActionableTestBase {
    boolean completeMainPath;
    Actionable mainPath = WAIT().UNSAFE_UNTIL(() -> completeMainPath);

    @BeforeEach
    void setupForTry() {
        completeMainPath = false;
    }

    @Test
    void TRY_runsMainPath() {
        Runnable runnable = mock(Runnable.class);

        conductor.add(TRY(DO(runnable)).STOP_IF(() -> false));
        conductor.run();

        verify(runnable).run();
        assertThat(conductor.hasActions()).isFalse();
    }

    @Test
    void TRY_checksAllConditionsUntilMet() {
        BooleanSupplier condition1 = mock(BooleanSupplier.class);
        when(condition1.getAsBoolean()).thenReturn(false);

        BooleanSupplier condition2 = mock(BooleanSupplier.class);
        when(condition2.getAsBoolean()).thenReturn(true);

        BooleanSupplier condition3 = mock(BooleanSupplier.class);

        conductor.add(
            TRY(mainPath)
                .STOP_IF(condition1)
                .STOP_IF(condition2)
                .STOP_IF(condition3));

        conductor.run();

        verify(condition1).getAsBoolean();
        verify(condition2).getAsBoolean();
        verify(condition3, never()).getAsBoolean();

        assertThat(conductor.hasActions()).isFalse();
    }

    @Test
    void TRY_checksConditionsEachLoopUntilMet() {
        BooleanSupplier condition = mock(BooleanSupplier.class);
        when(condition.getAsBoolean()).thenReturn(false);

        conductor.add(TRY(mainPath).STOP_IF(condition));
        conductor.run();

        verify(condition, times(1)).getAsBoolean();

        conductor.run();

        verify(condition, times(2)).getAsBoolean();

        when(condition.getAsBoolean()).thenReturn(true);
        conductor.run();

        verify(condition, times(3)).getAsBoolean();
        assertThat(conductor.hasActions()).isFalse();
    }

    @Test
    void TRY_runsCompletionPathIfNoConditionsMet() {
        Runnable runnable = mock(Runnable.class);

        conductor.add(
            TRY(mainPath)
                .STOP_IF(() -> false)
                .IF_NOT_STOPPED(DO(runnable)));

        completeMainPath = true;
        conductor.run();

        verify(runnable).run();
        assertThat(conductor.hasActions()).isFalse();
    }

    @Test
    void TRY_doesNotRunCompletionPathIfConditionMet() {
        Runnable runnable = mock(Runnable.class);

        conductor.add(
            TRY(mainPath)
                .STOP_IF(() -> true)
                .IF_NOT_STOPPED(DO(runnable)));

        conductor.run();

        verify(runnable, never()).run();
        assertThat(conductor.hasActions()).isFalse();
    }

    @Test
    void TRY_doesNotRunMainPathIfConditionMet() {
        Runnable runnable = mock(Runnable.class);

        conductor.add(TRY(DO(runnable)).STOP_IF(() -> true));
        conductor.run();

        verify(runnable, never()).run();
        assertThat(conductor.hasActions()).isFalse();
    }

    @Test
    void TRY_runsCatchPathIfConditionMet() {
        Runnable runnable = mock(Runnable.class);

        conductor.add(TRY(mainPath).IF(() -> true).STOP_THEN(DO(runnable)));
        conductor.run();

        verify(runnable).run();
        assertThat(conductor.hasActions()).isFalse();
    }
}
