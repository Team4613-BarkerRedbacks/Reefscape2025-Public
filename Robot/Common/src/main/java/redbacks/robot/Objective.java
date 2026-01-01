package redbacks.robot;

public enum Objective {
    CLIMB(ObjectiveType.CLIMB),
    PRE_CLIMB(ObjectiveType.CLIMB),

    INTAKE_HP(ObjectiveType.CORAL),
    INTAKE_GROUND(ObjectiveType.CORAL),
    SCORE_L1(ObjectiveType.CORAL),
    SCORE_L2(ObjectiveType.CORAL),
    SCORE_L3(ObjectiveType.CORAL),

    ALGAE_INTAKE_FOR_PROCESSOR(ObjectiveType.PROCESSOR),

    ALGAE_FROM_GROUND(ObjectiveType.ALGAE_IN_NET),
    ALGAE_FROM_REEF(ObjectiveType.ALGAE_IN_NET),
    ALGAE_LOLLIPOP(ObjectiveType.ALGAE_IN_NET),
    ALGAE_SHOOT(ObjectiveType.ALGAE_IN_NET);

    public final ObjectiveType type;

    Objective(ObjectiveType type) {
        this.type = type;
    }

    public static enum ObjectiveType {
        CORAL,
        ALGAE_IN_NET,
        PROCESSOR,
        CLIMB;
    }
}
