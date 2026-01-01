package redbacks.lib.hardware.vision.limelight;

import edu.wpi.first.math.geometry.Pose2d;

public record MegatagData(
        Pose2d fieldRelativePose,
        double timestampSeconds,
        double latency,
        double averageDistanceFromTag,
        int nVisibleTags) {}
