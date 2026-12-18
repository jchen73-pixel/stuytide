package org.firstinspires.ftc.teamcode.vision;

import com.qualcomm.hardware.dfrobot.HuskyLens;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.RobotConfig;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;

public final class TagVision {
    private final HuskyLens camera;
    private final boolean connected;
    private final List<Tag> detectedTags = new ArrayList<>();

    private long lastPollNanos;
    private long observationNanos;
    private long alignedSinceNanos;
    private int requestedTargetId = -1;
    private int requestedTagColor = -1;
    private int selectedGroupStart = -1;
    private int targetId = -1;
    private double targetX = Double.NaN;
    private double turnPower;
    private String status;

    public TagVision(HardwareMap hardwareMap) {
        camera = hardwareMap.tryGet(HuskyLens.class, "cam");
        if (camera != null) {
            camera.selectAlgorithm(HuskyLens.Algorithm.TAG_RECOGNITION);
            connected = camera.knock();
        } else {
            connected = false;
        }
        status = getConnectionStatus();
    }

    public void updateAlignment(boolean active, int desiredTargetId) {
        if (!active) {
            reset();
            return;
        }

        if (desiredTargetId < 1 || desiredTargetId > 16) {
            reset();
            requestedTargetId = desiredTargetId;
            status = "Target ID not configured (set 1-16 in Dashboard)";
            return;
        }
        if (!cameraAvailable()) {
            reset();
            requestedTargetId = desiredTargetId;
            status = getConnectionStatus();
            return;
        }

        if (requestedTargetId != desiredTargetId || requestedTagColor != -1) {
            clearTracking();
            lastPollNanos = 0;
            requestedTargetId = desiredTargetId;
            requestedTagColor = -1;
        }

        long now = System.nanoTime();
        if (shouldPoll(now)) {
            pollTags(now, -1);
        } else if (isObservationStale(now)) {
            clearObservation();
            status = "Target observation stale";
        }

        selectExactTarget(now, desiredTargetId);
        updateTurn(now);
    }

    public void updateGroupAlignment(boolean active, int tagColor) {
        if (!active) {
            reset();
            return;
        }
        if (tagColor < 0 || tagColor > 1) {
            reset();
            requestedTagColor = tagColor;
            status = "Camera tag color must be 0 (red) or 1 (blue)";
            return;
        }
        if (!cameraAvailable()) {
            reset();
            requestedTagColor = tagColor;
            status = getConnectionStatus();
            return;
        }

        boolean newScan = requestedTagColor != tagColor || requestedTargetId != -1;
        if (newScan) {
            clearTracking();
            lastPollNanos = 0;
            requestedTagColor = tagColor;
            requestedTargetId = -1;
        }

        long now = System.nanoTime();
        if (newScan || shouldPoll(now)) {
            pollTags(now, tagColor);
            if (newScan) {
                selectGroupFromTopTag();
            }
        } else if (isObservationStale(now)) {
            clearObservation();
            status = "Target observation stale";
        }

        if (selectedGroupStart < 0) {
            clearObservation();
            if (detectedTags.isEmpty()) {
                status = tagColor == 0
                        ? "No red tags detected" : "No blue tags detected";
            }
            return;
        }

        averageSelectedGroup(now);
        updateTurn(now);
    }

    public boolean isConnected() {
        return connected;
    }

    public String getConnectionStatus() {
        if (camera == null) {
            return "Not configured";
        }
        return connected ? "Connected" : "Not connected";
    }

    public String getStatus() {
        return status;
    }

    public int getTargetId() {
        return targetId;
    }

    public double getTargetX() {
        return targetX;
    }

    public int getSelectedGroupStart() {
        return selectedGroupStart;
    }

    public String getDetectedTags() {
        if (detectedTags.isEmpty()) {
            return "None";
        }
        StringBuilder result = new StringBuilder();
        for (Tag tag : detectedTags) {
            if (result.length() > 0) {
                result.append(", ");
            }
            result.append(tag.id).append("(y=").append(tag.y).append(", x=")
                    .append(tag.x).append(')');
        }
        return result.toString();
    }

    public double getTurnPower() {
        return turnPower;
    }

    public double getObservationAgeMs() {
        return observationNanos == 0
                ? -1 : (System.nanoTime() - observationNanos) / 1_000_000.0;
    }

    public boolean isAligned() {
        return alignedSinceNanos != 0;
    }

    public boolean isAlignedFor(long durationMs) {
        if (durationMs < 0) {
            throw new IllegalArgumentException("durationMs must not be negative");
        }
        return isAligned()
                && System.nanoTime() - alignedSinceNanos >= durationMs * 1_000_000L;
    }

    public boolean hasFreshObservation() {
        return targetId > 0
                && observationNanos != 0
                && System.nanoTime() - observationNanos
                <= RobotConfig.CAMERA_OBSERVATION_MAX_AGE_MS * 1_000_000L;
    }

    public void reset() {
        clearTracking();
        requestedTargetId = -1;
        requestedTagColor = -1;
        lastPollNanos = 0;
        status = getConnectionStatus();
    }

    private boolean cameraAvailable() {
        return camera != null && connected;
    }

    private boolean shouldPoll(long now) {
        return lastPollNanos == 0
                || now - lastPollNanos
                >= RobotConfig.CAMERA_POLL_INTERVAL_MS * 1_000_000L;
    }

    private boolean isObservationStale(long now) {
        return observationNanos == 0
                || now - observationNanos
                > RobotConfig.CAMERA_OBSERVATION_MAX_AGE_MS * 1_000_000L;
    }

    private void pollTags(long now, int tagColor) {
        lastPollNanos = now;
        detectedTags.clear();
        for (HuskyLens.Block block : camera.blocks()) {
            if (tagColor < 0 || belongsToColor(block.id, tagColor)) {
                detectedTags.add(new Tag(block.id, block.x, block.y));
            }
        }
        Collections.sort(detectedTags, new Comparator<Tag>() {
            @Override
            public int compare(Tag left, Tag right) {
                return Integer.compare(right.y, left.y);
            }
        });
        observationNanos = now;
    }

    private void selectExactTarget(long now, int desiredTargetId) {
        Tag selected = null;
        int selectedDistance = Integer.MAX_VALUE;
        for (Tag tag : detectedTags) {
            if (tag.id == desiredTargetId) {
                int distance = Math.abs(tag.x - RobotConfig.CAMERA_CENTER_X);
                if (distance < selectedDistance) {
                    selected = tag;
                    selectedDistance = distance;
                }
            }
        }
        if (selected == null) {
            clearObservation();
            status = "No matching target";
            return;
        }
        targetId = selected.id;
        targetX = selected.x;
        observationNanos = now;
        status = "Target " + targetId;
    }

    private void selectGroupFromTopTag() {
        if (detectedTags.isEmpty()) {
            selectedGroupStart = -1;
            return;
        }
        int topTagId = detectedTags.get(0).id;
        selectedGroupStart = (topTagId - 1) / 4 * 4 + 1;
    }

    private void averageSelectedGroup(long now) {
        int totalX = 0;
        int count = 0;
        int firstGroupTagId = -1;
        for (Tag tag : detectedTags) {
            if (tag.id >= selectedGroupStart && tag.id < selectedGroupStart + 4) {
                if (firstGroupTagId < 0) {
                    firstGroupTagId = tag.id;
                }
                totalX += tag.x;
                count++;
            }
        }
        if (count == 0) {
            clearObservation();
            status = "No tags in selected group";
            return;
        }
        targetId = firstGroupTagId;
        targetX = (double) totalX / count;
        observationNanos = now;
        status = "Group " + selectedGroupStart + "-" + (selectedGroupStart + 3);
    }

    private void updateTurn(long now) {
        if (!hasFreshObservation()) {
            alignedSinceNanos = 0;
            turnPower = 0;
            return;
        }

        double errorX = targetX - RobotConfig.CAMERA_WANTED_X;
        if (Math.abs(errorX) <= RobotConfig.CAMERA_CENTER_TOLERANCE) {
            turnPower = 0;
            if (alignedSinceNanos == 0) {
                alignedSinceNanos = now;
            }
            status = "Aligned to target group";
            return;
        }

        alignedSinceNanos = 0;
        double turn = errorX * RobotConfig.CAMERA_TURN_GAIN;
        if (Math.abs(turn) > 0 && Math.abs(turn) < RobotConfig.CAMERA_MIN_TURN_POWER) {
            turn = Math.copySign(RobotConfig.CAMERA_MIN_TURN_POWER, turn);
        }
        turnPower = Math.max(-RobotConfig.CAMERA_MAX_TURN_POWER,
                Math.min(RobotConfig.CAMERA_MAX_TURN_POWER, turn));
        status = "Aligning to target group";
    }

    private void clearObservation() {
        observationNanos = 0;
        alignedSinceNanos = 0;
        targetId = -1;
        targetX = Double.NaN;
        turnPower = 0;
    }

    private void clearTracking() {
        clearObservation();
        detectedTags.clear();
        selectedGroupStart = -1;
    }

    private static boolean belongsToColor(int id, int tagColor) {
        return tagColor == 0 ? id >= 1 && id <= 8 : id >= 9 && id <= 16;
    }

    private static final class Tag {
        private final int id;
        private final int x;
        private final int y;

        private Tag(int id, int x, int y) {
            this.id = id;
            this.x = x;
            this.y = y;
        }
    }
}
