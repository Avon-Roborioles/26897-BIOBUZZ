
package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Locale;

@Autonomous(
        name = "Auto Intake Please Work Wallahi",
        group = "Autonomous"
)
public class ClusterAutoIntake extends LinearOpMode {

    private Follower follower;
    private Limelight3A limelight;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // =========================================
    // CAMERA CONFIGURATION
    // =========================================

    private static final double CAMERA_HEIGHT = 9.8;
    private static final double CAMERA_FORWARD_OFFSET = 7.7;
    private static final double CAMERA_LEFT_OFFSET = 0.0;

    // Positive means the camera is angled downward.
    private static final double CAMERA_PITCH_DOWN_DEG = 0.0;

    // Height of the point detected by the neural network above the floor.
    private static final double TARGET_POINT_HEIGHT = 0.0;

    // =========================================
    // ROBOT CONFIGURATION
    // =========================================

    // Distance from the robot center to the intake/collection point.
    // Leave at zero for initial coordinate testing, then measure and tune.
    private static final double ROBOT_FRONT_OFFSET = 0.0;

    // =========================================
    // VISION CONFIGURATION
    // =========================================

    private static final double MIN_CONFIDENCE_PERCENT = 45.0;
    private static final double MAX_TARGET_DISTANCE = 60.0;
    private static final double DUPLICATE_DISTANCE = 3.0;

    // =========================================
    // ROW-DETECTION CONFIGURATION
    // =========================================

    // A valid row must have at least two elements.
    private static final int MIN_ROW_TARGETS = 2;

    // Rows with four or more elements are collected without adding a cluster.
    private static final int ROW_ONLY_TARGET_COUNT = 4;

    // Consecutive elements in a row must be 2.5 to 6 inches apart.
    private static final double MIN_ROW_SPACING = 2.5;
    private static final double MAX_ROW_SPACING = 6.0;

    // The total spread perpendicular to the row may not exceed 2.5 inches.
    private static final double MAX_ROW_CROSS_TRACK_SPREAD = 2.5;

    // =========================================
    // CLUSTER CONFIGURATION
    // =========================================

    // All elements assigned to one cluster must be within this pairwise
    // distance of one another. This retains the original 14-inch setting.
    private static final double CLUSTER_MAX_PAIR_DISTANCE = 14.0;

    // If no multi-element cluster exists, the robot can still approach the
    // nearest remaining element instead of doing nothing.
    private static final boolean USE_NEAREST_TARGET_FALLBACK = true;

    // =========================================
    // TARGET DATA
    // =========================================

    public static class BallTarget {

        public double fieldX;
        public double fieldY;
        public String color;
        public double confidence;

        public BallTarget(
                double fieldX,
                double fieldY,
                String color,
                double confidence) {

            this.fieldX = fieldX;
            this.fieldY = fieldY;
            this.color = color;
            this.confidence = confidence;
        }
    }

    private static class RowPoint {

        BallTarget target;
        double projection;

        RowPoint(BallTarget target, double projection) {
            this.target = target;
            this.projection = projection;
        }
    }

    private static class RowCandidate {

        List<BallTarget> targets;
        double routeCost;

        RowCandidate(List<BallTarget> targets, double routeCost) {
            this.targets = targets;
            this.routeCost = routeCost;
        }
    }

    // =========================================
    // INITIALIZATION
    // =========================================

    @Override
    public void runOpMode() {

        follower = Constants.create(hardwareMap);

        // CHANGE THIS TO YOUR ACTUAL FIELD STARTING POSE.
        Pose startPose = poseFactory.of(0, 0, 0);
        follower.setPose(startPose);

        limelight = hardwareMap.get(
                Limelight3A.class,
                "limelight"
        );

        limelight.pipelineSwitch(0);
        limelight.start();

        telemetry.addLine("FTC BioBuzz Vision Autonomous");
        telemetry.addLine("Pedro Pathing v3");
        telemetry.addLine("Limelight 3A Initialized");
        telemetry.addLine("Waiting for Start");
        telemetry.update();

        waitForStart();

        if (!opModeIsActive()) {
            limelight.stop();
            return;
        }

        try {
            executeBioBuzzRoutine();
        } finally {
            follower.stop();
            limelight.stop();
        }
    }

    // =========================================
    // MAIN AUTONOMOUS ROUTINE
    // =========================================

    private void executeBioBuzzRoutine() {

        telemetry.addLine("Scanning for BioBuzz elements...");
        telemetry.update();

        List<BallTarget> detectedTargets = scanForTargets();

        if (detectedTargets.isEmpty()) {
            telemetry.addLine("No valid BioBuzz targets detected.");
            telemetry.update();
            return;
        }

        displayDetectedTargets(detectedTargets);

        // Find the longest valid row. A row must contain at least two targets.
        RowCandidate bestRow = findBestRow(detectedTargets);

        List<BallTarget> selectedRow = new ArrayList<>();
        List<BallTarget> targetsNotInRow = new ArrayList<>(detectedTargets);
        BallTarget secondaryDestination = null;
        String routeDescription;

        if (bestRow != null && bestRow.targets.size() >= MIN_ROW_TARGETS) {

            selectedRow.addAll(bestRow.targets);
            targetsNotInRow.removeAll(selectedRow);

            telemetry.addData("Best Row", "%d elements", selectedRow.size());

            if (selectedRow.size() >= ROW_ONLY_TARGET_COUNT) {
                // Four or more in the row means collect that row only.
                routeDescription = "Row only: 4 or more elements";
            } else {
                // For a row of 2 or 3, collect the row and then the best
                // remaining cluster, if one exists.
                List<BallTarget> cluster = findLargestCluster(targetsNotInRow);

                if (cluster.size() >= 2) {
                    secondaryDestination = calculateClusterCenter(cluster);
                    routeDescription = "Short row, then cluster";
                    telemetry.addData("Cluster Elements", cluster.size());
                } else if (USE_NEAREST_TARGET_FALLBACK && !targetsNotInRow.isEmpty()) {
                    // There is no multi-element cluster, so approach the
                    // nearest remaining target as a practical fallback.
                    secondaryDestination = findNearestTarget(
                            targetsNotInRow,
                            selectedRow.get(selectedRow.size() - 1).fieldX,
                            selectedRow.get(selectedRow.size() - 1).fieldY
                    );
                    routeDescription = "Short row, then nearest remaining target";
                } else {
                    routeDescription = "Short row only: no remaining cluster";
                }
            }

        } else {
            // No valid row: approach the largest cluster in the detections.
            List<BallTarget> cluster = findLargestCluster(detectedTargets);

            if (cluster.size() >= 2) {
                secondaryDestination = calculateClusterCenter(cluster);
                routeDescription = "No row: approach cluster";
                telemetry.addData("Cluster Elements", cluster.size());
            } else if (USE_NEAREST_TARGET_FALLBACK && !detectedTargets.isEmpty()) {
                secondaryDestination = findNearestTarget(
                        detectedTargets,
                        follower.pose().x(),
                        follower.pose().y()
                );
                routeDescription = "No row or multi-element cluster: nearest target fallback";
            } else {
                telemetry.addLine("No valid row or cluster found.");
                telemetry.update();
                return;
            }
        }

        telemetry.addData("Route Strategy", routeDescription);
        telemetry.addData("Row Target Count", selectedRow.size());
        telemetry.addData(
                "Cluster Destination",
                secondaryDestination == null ? "None" : "Included"
        );
        telemetry.update();

        // Build one smooth path through every selected row target and then,
        // when applicable, the cluster center / fallback target.
        Path route = buildSmoothCollectionPath(selectedRow, secondaryDestination);

        if (route == null) {
            telemetry.addLine("Could not create a non-zero-length path.");
            telemetry.update();
            return;
        }

        follower.follow(route);

        // Update Pedro until the complete path has finished.
        while (opModeIsActive() && follower.isBusy()) {

            follower.update();

            Pose current = follower.pose();

            telemetry.addData("Route Strategy", routeDescription);
            telemetry.addData("Robot X", "%.2f", current.x());
            telemetry.addData("Robot Y", "%.2f", current.y());
            telemetry.addData(
                    "Robot Heading",
                    "%.1f degrees",
                    Math.toDegrees(current.heading())
            );
            telemetry.addData(
                    "Path Completion",
                    "%.1f%%",
                    follower.completion() * 100.0
            );
            telemetry.addData(
                    "Distance to Endpoint",
                    "%.2f inches",
                    follower.distanceToEndpoint()
            );

            telemetry.update();
            idle();
        }

        telemetry.addLine("BioBuzz autonomous route complete.");
        telemetry.update();
    }

    // =========================================
    // LIMELIGHT DETECTION
    // =========================================

    private List<BallTarget> scanForTargets() {

        List<BallTarget> detectedTargets = new ArrayList<>();
        Pose robotPose = follower.pose();

        LLResult result = limelight.getLatestResult();

        if (result == null || !result.isValid()) {
            return detectedTargets;
        }

        List<LLResultTypes.DetectorResult> detections = result.getDetectorResults();

        if (detections == null) {
            return detectedTargets;
        }

        for (LLResultTypes.DetectorResult det : detections) {

            String className = det.getClassName()
                    .toLowerCase(Locale.US)
                    .replace(" ", "")
                    .replace("_", "");

            // Accept only the BioBuzz neural-network classes.
            if (!className.equals("pollen")
                    && !className.equals("rednectar")
                    && !className.equals("bluenectar")) {
                continue;
            }

            // Normalize confidence to a 0-100 percentage.
            double confidence = det.getConfidence();
            if (confidence <= 1.0) {
                confidence *= 100.0;
            }

            if (confidence < MIN_CONFIDENCE_PERCENT) {
                continue;
            }

            double tx = det.getTargetXDegrees();
            double ty = det.getTargetYDegrees();

            // Positive depression means the target is below the camera horizon.
            double depressionDeg = CAMERA_PITCH_DOWN_DEG - ty;

            if (depressionDeg <= 1.0) {
                continue;
            }

            double depressionRad = Math.toRadians(depressionDeg);
            double horizontalRad = Math.toRadians(tx);

            double effectiveHeight = CAMERA_HEIGHT - TARGET_POINT_HEIGHT;
            if (effectiveHeight <= 0.0) {
                continue;
            }

            // Estimate horizontal ground distance from camera to target.
            double groundDistance = effectiveHeight / Math.tan(depressionRad);

            if (groundDistance <= 0.0 || groundDistance > MAX_TARGET_DISTANCE) {
                continue;
            }

            // Camera-relative coordinates. Positive lateral is robot-left.
            double relativeForward = groundDistance * Math.cos(horizontalRad);
            double relativeLeft = -groundDistance * Math.sin(horizontalRad);

            // Account for camera position relative to robot center.
            relativeForward += CAMERA_FORWARD_OFFSET;
            relativeLeft += CAMERA_LEFT_OFFSET;

            // Convert camera-relative coordinates to field coordinates.
            double heading = robotPose.heading();

            double fieldX = robotPose.x()
                    + relativeForward * Math.cos(heading)
                    - relativeLeft * Math.sin(heading);

            double fieldY = robotPose.y()
                    + relativeForward * Math.sin(heading)
                    + relativeLeft * Math.cos(heading);

            BallTarget newTarget = new BallTarget(
                    fieldX,
                    fieldY,
                    className,
                    confidence
            );

            addTargetIfUnique(detectedTargets, newTarget);
        }

        return detectedTargets;
    }

    // =========================================
    // DUPLICATE-DETECTION FILTER
    // =========================================

    private void addTargetIfUnique(
            List<BallTarget> targets,
            BallTarget newTarget) {

        for (BallTarget existing : targets) {

            double distance = distanceBetween(
                    existing.fieldX,
                    existing.fieldY,
                    newTarget.fieldX,
                    newTarget.fieldY
            );

            if (distance < DUPLICATE_DISTANCE) {

                if (newTarget.confidence > existing.confidence) {
                    existing.fieldX = newTarget.fieldX;
                    existing.fieldY = newTarget.fieldY;
                    existing.color = newTarget.color;
                    existing.confidence = newTarget.confidence;
                }

                return;
            }
        }

        targets.add(newTarget);
    }

    // =========================================
    // LONGEST-ROW DETECTION
    // =========================================

    private RowCandidate findBestRow(List<BallTarget> targets) {

        if (targets.size() < MIN_ROW_TARGETS) {
            return null;
        }

        Pose robotPose = follower.pose();
        RowCandidate best = null;

        // Every pair within valid consecutive spacing can define a candidate
        // row direction. This allows horizontal, vertical, and diagonal rows.
        for (int first = 0; first < targets.size(); first++) {
            for (int second = first + 1; second < targets.size(); second++) {

                BallTarget a = targets.get(first);
                BallTarget b = targets.get(second);

                double dx = b.fieldX - a.fieldX;
                double dy = b.fieldY - a.fieldY;
                double pairDistance = Math.hypot(dx, dy);

                if (pairDistance < MIN_ROW_SPACING
                        || pairDistance > MAX_ROW_SPACING) {
                    continue;
                }

                // Unit vector along the candidate row and its perpendicular.
                double unitX = dx / pairDistance;
                double unitY = dy / pairDistance;
                double perpendicularX = -unitY;
                double perpendicularY = unitX;

                // Each target can anchor the lower edge of a 2.5-inch-wide
                // cross-track band. This checks rows with small lateral drift.
                for (BallTarget bandAnchor : targets) {

                    double anchorPerpendicular =
                            bandAnchor.fieldX * perpendicularX
                                    + bandAnchor.fieldY * perpendicularY;

                    List<RowPoint> bandPoints = new ArrayList<>();

                    for (BallTarget candidate : targets) {

                        double perpendicular =
                                candidate.fieldX * perpendicularX
                                        + candidate.fieldY * perpendicularY;

                        double crossTrack = perpendicular - anchorPerpendicular;

                        if (crossTrack >= -0.0001
                                && crossTrack <= MAX_ROW_CROSS_TRACK_SPREAD + 0.0001) {

                            double projection =
                                    candidate.fieldX * unitX
                                            + candidate.fieldY * unitY;

                            bandPoints.add(new RowPoint(candidate, projection));
                        }
                    }

                    if (bandPoints.size() < MIN_ROW_TARGETS) {
                        continue;
                    }

                    Collections.sort(
                            bandPoints,
                            Comparator.comparingDouble(point -> point.projection)
                    );

                    RowCandidate candidateRow =
                            findLongestValidSequence(bandPoints, robotPose);

                    if (candidateRow != null
                            && isBetterRow(candidateRow, best)) {
                        best = candidateRow;
                    }
                }
            }
        }

        return best;
    }

    private RowCandidate findLongestValidSequence(
            List<RowPoint> points,
            Pose robotPose) {

        int count = points.size();
        int[] longestEndingHere = new int[count];
        int[] previousIndex = new int[count];
        int bestLength = 0;

        for (int end = 0; end < count; end++) {

            longestEndingHere[end] = 1;
            previousIndex[end] = -1;

            for (int previous = 0; previous < end; previous++) {

                double projectedGap =
                        points.get(end).projection - points.get(previous).projection;

                // Since points are sorted along the row, larger gaps cannot
                // be consecutive elements in a valid row.
                if (projectedGap > MAX_ROW_SPACING) {
                    continue;
                }

                if (projectedGap <= 0.0) {
                    continue;
                }

                BallTarget from = points.get(previous).target;
                BallTarget to = points.get(end).target;

                double actualGap = distanceBetween(
                        from.fieldX,
                        from.fieldY,
                        to.fieldX,
                        to.fieldY
                );

                if (actualGap >= MIN_ROW_SPACING
                        && actualGap <= MAX_ROW_SPACING) {

                    if (longestEndingHere[previous] + 1
                            > longestEndingHere[end]) {

                        longestEndingHere[end] =
                                longestEndingHere[previous] + 1;

                        previousIndex[end] = previous;
                    }
                }
            }

            if (longestEndingHere[end] > bestLength) {
                bestLength = longestEndingHere[end];
            }
        }

        if (bestLength < MIN_ROW_TARGETS) {
            return null;
        }

        // There can be several equally long sequences in the same band.
        // Among those, select the direction/sequence with the lowest route cost.
        RowCandidate bestSequence = null;

        for (int end = 0; end < count; end++) {

            if (longestEndingHere[end] != bestLength) {
                continue;
            }

            List<BallTarget> sequence = new ArrayList<>();
            int current = end;

            while (current >= 0) {
                sequence.add(points.get(current).target);
                current = previousIndex[current];
            }

            Collections.reverse(sequence);

            double forwardCost = calculateRowRouteCost(sequence, robotPose);

            List<BallTarget> reverseSequence = new ArrayList<>(sequence);
            Collections.reverse(reverseSequence);

            double reverseCost = calculateRowRouteCost(reverseSequence, robotPose);

            if (reverseCost < forwardCost) {
                sequence = reverseSequence;
                forwardCost = reverseCost;
            }

            if (bestSequence == null || forwardCost < bestSequence.routeCost) {
                bestSequence = new RowCandidate(sequence, forwardCost);
            }
        }

        return bestSequence;
    }

    private double calculateRowRouteCost(
            List<BallTarget> row,
            Pose robotPose) {

        if (row.isEmpty()) {
            return Double.MAX_VALUE;
        }

        double cost = distanceBetween(
                robotPose.x(),
                robotPose.y(),
                row.get(0).fieldX,
                row.get(0).fieldY
        );

        for (int i = 1; i < row.size(); i++) {
            cost += distanceBetween(
                    row.get(i - 1).fieldX,
                    row.get(i - 1).fieldY,
                    row.get(i).fieldX,
                    row.get(i).fieldY
            );
        }

        return cost;
    }

    private boolean isBetterRow(
            RowCandidate candidate,
            RowCandidate currentBest) {

        if (currentBest == null) {
            return true;
        }

        if (candidate.targets.size() > currentBest.targets.size()) {
            return true;
        }

        if (candidate.targets.size() < currentBest.targets.size()) {
            return false;
        }

        // For equally long rows, prefer the shorter route from the robot.
        return candidate.routeCost < currentBest.routeCost;
    }

    // =========================================
    // CLUSTER DETECTION
    // =========================================

    private List<BallTarget> findLargestCluster(List<BallTarget> targets) {

        List<BallTarget> bestCluster = new ArrayList<>();

        if (targets.size() < 2) {
            return bestCluster;
        }

        Pose robotPose = follower.pose();
        double bestCenterDistance = Double.MAX_VALUE;

        // Try every target as a cluster seed. Each resulting group must have
        // pairwise distances no greater than CLUSTER_MAX_PAIR_DISTANCE.
        for (BallTarget seed : targets) {

            List<BallTarget> nearby = new ArrayList<>();

            for (BallTarget candidate : targets) {
                if (distanceBetween(
                        seed.fieldX,
                        seed.fieldY,
                        candidate.fieldX,
                        candidate.fieldY
                ) <= CLUSTER_MAX_PAIR_DISTANCE) {
                    nearby.add(candidate);
                }
            }

            Collections.sort(
                    nearby,
                    Comparator.comparingDouble(candidate ->
                            distanceBetween(
                                    seed.fieldX,
                                    seed.fieldY,
                                    candidate.fieldX,
                                    candidate.fieldY
                            )
                    )
            );

            List<BallTarget> cluster = new ArrayList<>();
            cluster.add(seed);

            for (BallTarget candidate : nearby) {

                if (candidate == seed) {
                    continue;
                }

                boolean fitsEntireCluster = true;

                for (BallTarget member : cluster) {
                    if (distanceBetween(
                            member.fieldX,
                            member.fieldY,
                            candidate.fieldX,
                            candidate.fieldY
                    ) > CLUSTER_MAX_PAIR_DISTANCE) {
                        fitsEntireCluster = false;
                        break;
                    }
                }

                if (fitsEntireCluster) {
                    cluster.add(candidate);
                }
            }

            if (cluster.size() < 2) {
                continue;
            }

            BallTarget center = calculateClusterCenter(cluster);
            double centerDistance = distanceBetween(
                    robotPose.x(),
                    robotPose.y(),
                    center.fieldX,
                    center.fieldY
            );

            if (cluster.size() > bestCluster.size()
                    || (cluster.size() == bestCluster.size()
                    && centerDistance < bestCenterDistance)) {

                bestCluster = cluster;
                bestCenterDistance = centerDistance;
            }
        }

        return bestCluster;
    }

    private BallTarget calculateClusterCenter(List<BallTarget> targets) {

        double totalX = 0.0;
        double totalY = 0.0;

        for (BallTarget target : targets) {
            totalX += target.fieldX;
            totalY += target.fieldY;
        }

        return new BallTarget(
                totalX / targets.size(),
                totalY / targets.size(),
                "cluster",
                100.0
        );
    }

    private BallTarget findNearestTarget(
            List<BallTarget> targets,
            double referenceX,
            double referenceY) {

        BallTarget nearest = null;
        double nearestDistance = Double.MAX_VALUE;

        for (BallTarget target : targets) {

            double distance = distanceBetween(
                    referenceX,
                    referenceY,
                    target.fieldX,
                    target.fieldY
            );

            if (distance < nearestDistance) {
                nearestDistance = distance;
                nearest = target;
            }
        }

        return nearest;
    }

    // =========================================
    // SMOOTH ROUTE GENERATION
    // =========================================

    private Path buildSmoothCollectionPath(
            List<BallTarget> rowTargets,
            BallTarget secondaryDestination) {

        Pose currentPose = follower.pose();

        List<BallTarget> collectionDestinations = new ArrayList<>(rowTargets);

        if (secondaryDestination != null) {
            collectionDestinations.add(secondaryDestination);
        }

        // The first pose is the robot's current estimated position.
        List<Pose> routePoses = new ArrayList<>();
        routePoses.add(poseFactory.of(
                currentPose.x(),
                currentPose.y(),
                Math.toDegrees(currentPose.heading())
        ));

        double previousTargetX = currentPose.x();
        double previousTargetY = currentPose.y();

        for (BallTarget target : collectionDestinations) {

            double dx = target.fieldX - previousTargetX;
            double dy = target.fieldY - previousTargetY;
            double distance = Math.hypot(dx, dy);

            if (distance < 0.01) {
                previousTargetX = target.fieldX;
                previousTargetY = target.fieldY;
                continue;
            }

            // Face the direction of travel. Tangent interpolation below
            // continuously adjusts heading as the curve changes direction.
            double desiredHeading = Math.atan2(dy, dx);

            // Move the robot center back from the detected target so the
            // robot's front collection point reaches the target coordinate.
            double routeX = target.fieldX
                    - ROBOT_FRONT_OFFSET * Math.cos(desiredHeading);

            double routeY = target.fieldY
                    - ROBOT_FRONT_OFFSET * Math.sin(desiredHeading);

            Pose waypoint = poseFactory.of(
                    routeX,
                    routeY,
                    Math.toDegrees(desiredHeading)
            );

            Pose lastPose = routePoses.get(routePoses.size() - 1);
            double distanceFromLastWaypoint = distanceBetween(
                    lastPose.x(),
                    lastPose.y(),
                    waypoint.x(),
                    waypoint.y()
            );

            // Avoid adding effectively duplicate route points.
            if (distanceFromLastWaypoint >= 0.5) {
                routePoses.add(waypoint);
            }

            previousTargetX = target.fieldX;
            previousTargetY = target.fieldY;
        }

        if (routePoses.size() < 2) {
            return null;
        }

        Pose[] poses = routePoses.toArray(new Pose[0]);

        if (poses.length == 2) {
            // A single destination uses a straight path with tangent heading.
            return Paths.line(poses[0], poses[1]).tangent();
        }

        // Paths.through passes through every waypoint, unlike Paths.curve,
        // where intermediate Poses are control points and are not visited.
        // Tangent interpolation turns the robot smoothly with the route.
        return Paths.through(poses).tangent();
    }

    // =========================================
    // DISTANCE HELPER
    // =========================================

    private double distanceBetween(
            double x1,
            double y1,
            double x2,
            double y2) {

        return Math.hypot(x2 - x1, y2 - y1);
    }

    // =========================================
    // TELEMETRY
    // =========================================

    private void displayDetectedTargets(List<BallTarget> targets) {

        telemetry.addData("Detected BioBuzz Elements", targets.size());

        for (int i = 0; i < targets.size(); i++) {

            BallTarget target = targets.get(i);

            telemetry.addData(
                    "Detection " + (i + 1),
                    "%s | X: %.2f | Y: %.2f | Confidence: %.1f%%",
                    target.color,
                    target.fieldX,
                    target.fieldY,
                    target.confidence
            );
        }

        telemetry.update();
    }
}