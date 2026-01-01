package arachne4.lib.sequences;

import org.junit.jupiter.api.BeforeEach;

public class ActionableTestBase {
    protected ActionConductor conductor;

    @BeforeEach
    void setup() {
        conductor = new ActionConductor();
    }
}
