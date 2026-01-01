package redbacks.lib.hardware.vision.limelight;

public record RawFiducialData(int tagId, double distanceToTag, double txnc, double timestampSeconds) {}
