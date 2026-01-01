package arachne4.lib.sequences.actions;

import java.util.function.BiConsumer;
import java.util.function.Supplier;
import arachne4.lib.sequences.context.ActionContext;

public class AsyncAction<ResultT> extends Action {
    private final Thread thread;
    private final BiConsumer<ActionContext, ResultT> resultConsumer;

    private boolean hasResult = false;
    private ResultT result;

    private boolean hasConsumedResult = false;

    public AsyncAction(HostAction host, ActionContext context, Supplier<ResultT> task, BiConsumer<ActionContext, ResultT> resultConsumer) {
        super(host, context);

        this.thread = new Thread(() -> markResult(task.get()));
        this.resultConsumer = resultConsumer;
    }

    @Override
    protected void initialize() {
        thread.start();
    }

    @Override
    protected void execute() {
        checkAndConsumeResult();
    }

    @Override
    protected boolean isFinished() {
        return hasConsumedResult;
    }

    @Override
    protected void interrupted() {
        thread.interrupt();
    }

    public void waitForAsyncCompletion(long timeoutMillis) throws InterruptedException {
        thread.join(timeoutMillis);
    }

    private synchronized void markResult(ResultT result) {
        this.result = result;
        hasResult = true;
    }

    private synchronized void checkAndConsumeResult() {
        if (hasResult) {
            resultConsumer.accept(context, result);
            hasConsumedResult = true;
        }
    }
}
