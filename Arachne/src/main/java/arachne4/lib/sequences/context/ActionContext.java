package arachne4.lib.sequences.context;

import java.util.IdentityHashMap;
import java.util.Map;
import arachne4.lib.sequences.context.ContextKey.BooleanContextKey;
import arachne4.lib.sequences.context.ContextKey.DoubleContextKey;

public class ActionContext {
    private final Map<Object, Object> context = new IdentityHashMap<>();

    public <T> ActionContext put(ContextKey<T> key, T value) {
        context.put(key, value);
        return this;
    }

    public ActionContext put(BooleanContextKey key, boolean value) {
        context.put(key, value);
        return this;
    }

    public ActionContext put(DoubleContextKey key, double value) {
        context.put(key, value);
        return this;
    }

    public <T> ActionContext remove(ContextKey<T> key) {
        context.remove(key);
        return this;
    }

    public ActionContext remove(BooleanContextKey key) {
        context.remove(key);
        return this;
    }

    public ActionContext remove(DoubleContextKey key) {
        context.remove(key);
        return this;
    }

    public ActionContext clear() {
        context.clear();
        return this;
    }

    @SuppressWarnings("unchecked")
    public <T> T get(ContextKey<T> key) {
        return (T) context.get(key);
    }

    public boolean get(BooleanContextKey key) {
        return (boolean) context.get(key);
    }

    public double get(DoubleContextKey key) {
        return (double) context.get(key);
    }
}
