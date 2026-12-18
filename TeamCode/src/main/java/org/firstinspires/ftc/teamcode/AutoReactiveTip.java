package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;

/*
 * HOW THIS AUTO DECIDES WHEN TO SHOOT
 *
 *  1. DETECT (during INIT and the first DETECT_SECONDS after PLAY)
 *     The robot sits in front of its OWN collector, so the only tags it can
 *     normally see are the OPPONENT's. Seeing at least one tag from:
 *        - Red  Audience (34-37)  -> opponent is RED,  we are BLUE
 *        - Blue Scoring  (42-45)  -> opponent is BLUE, we are RED
 *     tells it who we are, and which tags to wait for:
 *        - we are BLUE -> wait for Blue Audience (38-41)
 *        - we are RED  -> wait for Red  Scoring  (30-33)
 *
 *  2. WAIT (up to WAIT_FOR_TIP_TIMEOUT seconds after PLAY)
 *     Shoot once MIN_TAGS_IN_GROUP of the 4 expected tags are visible.
 *
 *  3. If the window expires, it reports that and parks.
 *
 *  FIELD-SETUP SAFEGUARDS (all stop the shot and park instead):
 *     - Tags from BOTH opposing groups seen   -> conflict, alliance unknown.
 *     - Expected tags already visible before the tip -> field set up wrong or
 *       already tipped.
 *     - Nothing from Red Audience / Blue Scoring seen -> alliance unknown.
 */
@Autonomous(name = "Auto: Reactive Tip (auto-detect + shoot + park)", group = "Competition")
public class AutoReactiveTip extends LinearOpMode {

    private final RobotHardware robot = new RobotHardware();
    private final ElapsedTime timer = new ElapsedTime();
    private final ElapsedTime clock = new ElapsedTime();
    private ShooterSequence shooter;
    private Limelight3A limelight;

    // ----- Tune these -----
    private static final double SHOOT_SECONDS = 5.0;
    private static final double SPINUP_TIMEOUT_SECONDS = 10.0;
    private static final double AUTO_DURATION = 30.0;
    private static final double MIN_TIME_FOR_SHOOT_AND_PARK = 12.0;
    private static final double TIP_CONFIRM_SECONDS = 0.4;
    private static final double WAIT_FOR_TIP_TIMEOUT = 18.0;
    private static final int APRILTAG_PIPELINE = 0;

    // Tags seen in this window (INIT, plus the first seconds after PLAY) decide
    // which alliance we are on.
    private static final double DETECT_SECONDS = 2.0;
    // How many tags from an OPPONENT group count as "that's the opponent".
    private static final int OPPONENT_MIN_TAGS = 1;
    // How many tags of the expected group must be visible to shoot.
    private static final int MIN_TAGS_IN_GROUP = 3;
    // Ignore Limelight results older than this (ms).
    private static final long MAX_RESULT_AGE_MS = 200;
    // If a field-setup warning is raised, shoot anyway? Leave false to be safe.
    private static final boolean SHOOT_ON_SETUP_WARNING = false;

    // ----- Driving (inches) -----
    // Pull-away after detection, before waiting for the tip.
    private static final double PULL_AWAY_INCHES = 2.0;
    // Total backward distance to clear the wall. The park route drives this
    // minus PULL_AWAY_INCHES, because the pull-away already covered that part.
    private static final double PARK_BACKWARD_TOTAL_INCHES = 12.0;
    private static final double PARK_STRAFE_LEFT_INCHES = 48.0;

    // ----- Tag groups (one group per collector) -----
    private static final int RED_SCORING   = 0;   // 30-33
    private static final int RED_AUDIENCE  = 1;   // 34-37
    private static final int BLUE_AUDIENCE = 2;   // 38-41
    private static final int BLUE_SCORING  = 3;   // 42-45
    private static final int[][] TAG_GROUPS = {
            {30, 31, 32, 33},   // Red  - Scoring (far)
            {34, 35, 36, 37},   // Red  - Audience
            {38, 39, 40, 41},   // Blue - Audience
            {42, 43, 44, 45},   // Blue - Scoring (far)
    };

    private static final double DRIVE_POWER = 0.4;
    private static final double TURN_POWER = 0.4;
    private static final double HEADING_TOLERANCE_DEG = 2.0;
    private static final double MOVE_TIMEOUT_SECONDS = 5.0;

    private double targetHeading = 0.0;
    private String shotReport = "not run yet";
    private String outcome = "In progress";
    private String ourAlliance = "Unknown";

    // Last time (clock seconds) each tag ID was seen.
    private final Map<Integer, Double> lastSeen = new HashMap<>();

    /** Result of looking at the tags seen during the detection window. */
    private static class Detection {
        String tagsSeen = "Nothing detected";
        String opposingAlliance = "Unknown";
        String ourAlliance = "Unknown";
        int expectedGroup = -1;                       // group we wait for, -1 = none
        final List<String> warnings = new ArrayList<>();
        boolean shootAllowed = false;
        Set<Integer> ids = new TreeSet<>();
    }

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        shooter = new ShooterSequence(robot);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();
        clock.reset();

        // =====================================================================
        // 1a. DETECT before PLAY (live view; tags seen in the last DETECT_SECONDS)
        // =====================================================================
        while (!isStarted() && !isStopRequested()) {
            sampleTags();
            Detection live = classify(recentIds(DETECT_SECONDS));
            showDetection(live, "INIT - detecting (press PLAY when ready)");
            sleep(20);
        }
        if (!opModeIsActive()) return;

        robot.resetHeading();
        targetHeading = 0.0;
        ElapsedTime autoTimer = new ElapsedTime();

        // =====================================================================
        // 1b. DETECT for the first DETECT_SECONDS after PLAY, then lock in
        // =====================================================================
        Set<Integer> detectIds = new HashSet<>(recentIds(DETECT_SECONDS));
        while (opModeIsActive() && autoTimer.seconds() < DETECT_SECONDS) {
            detectIds.addAll(sampleTags());
            showDetection(classify(detectIds),
                    String.format("Detecting %.1f s", DETECT_SECONDS - autoTimer.seconds()));
            idle();
        }
        Detection d = classify(detectIds);
        ourAlliance = d.ourAlliance;
        showDetection(d, "Detection locked");

        // Pull away from the wall now that detection is done (about 2 s after
        // PLAY), then wait for the tip. The park route below subtracts this.
        driveBackward(PULL_AWAY_INCHES);

        // =====================================================================
        // 2. Wait for our expected tags (shoot/launch window)
        // =====================================================================
        boolean tipConfirmed = false;
        boolean candidate = false;
        ElapsedTime confirmTimer = new ElapsedTime();

        if (d.shootAllowed) {
            while (opModeIsActive()
                    && autoTimer.seconds() < WAIT_FOR_TIP_TIMEOUT
                    && autoTimer.seconds() < AUTO_DURATION - 4) {

                Set<Integer> now = sampleTags();
                int seenExpected = countIn(now, d.expectedGroup);

                if (seenExpected >= MIN_TAGS_IN_GROUP) {
                    if (!candidate) {
                        candidate = true;
                        confirmTimer.reset();
                    } else if (confirmTimer.seconds() >= TIP_CONFIRM_SECONDS) {
                        tipConfirmed = true;
                        double remaining = AUTO_DURATION - autoTimer.seconds();
                        telemetry.addLine("--- Tip Confirmed ---");
                        telemetry.addData("We are", d.ourAlliance);
                        telemetry.addData("Tags seen", "%d of %d (%s)", seenExpected,
                                TAG_GROUPS[d.expectedGroup].length, describeGroup(d.expectedGroup));
                        telemetry.addData("Time remaining", "%.1f s", remaining);
                        if (remaining >= MIN_TIME_FOR_SHOOT_AND_PARK) {
                            telemetry.addData("Action", "Shooting");
                            telemetry.update();
                            shootPreloads(SHOOT_SECONDS);
                            outcome = "Shot fired - returning to base (parking)";
                        } else {
                            telemetry.addData("Action", "Not enough time - skipping shot");
                            telemetry.update();
                            outcome = "Tip confirmed but not enough time to shoot - returning to base (parking)";
                        }
                        break;
                    }
                } else {
                    candidate = false;
                }

                double windowLeft = Math.max(0, WAIT_FOR_TIP_TIMEOUT - autoTimer.seconds());
                telemetry.addLine("--- Waiting for our tip ---");
                telemetry.addData("Launch window", "%.1f s remaining (of %.0f s)",
                        windowLeft, WAIT_FOR_TIP_TIMEOUT);
                telemetry.addData("We are", d.ourAlliance + " (opponent " + d.opposingAlliance + ")");
                telemetry.addData("Waiting for tags", tagList(d.expectedGroup));
                telemetry.addData("Expected tags seen", "%d / %d (need %d)", seenExpected,
                        TAG_GROUPS[d.expectedGroup].length, MIN_TAGS_IN_GROUP);
                telemetry.addData("Confirm timer", "%.2f s", candidate ? confirmTimer.seconds() : 0);
                telemetry.addData("Time left in auto", "%.1f s", AUTO_DURATION - autoTimer.seconds());
                telemetry.update();
                idle();
            }

            if (!tipConfirmed && opModeIsActive()) {
                outcome = "Shoot/Launch window EXPIRED - returning to base (parking)";
                telemetry.addLine("*** SHOOT / LAUNCH WINDOW EXPIRED ***");
                telemetry.addData("Action", "Returning to base (parking)");
                telemetry.update();
            }
        } else {
            outcome = "Not shooting: "
                    + (d.warnings.isEmpty() ? "alliance unknown" : d.warnings.get(0))
                    + " - returning to base (parking)";
            telemetry.addLine("*** NOT SHOOTING ***");
            telemetry.addData("Reason", outcome);
            telemetry.update();
        }

        // =====================================================================
        // 3. Park
        // =====================================================================
        telemetry.addLine("*** RETURNING TO BASE ***");
        telemetry.addData("Outcome", outcome);
        telemetry.update();
        sleep(1000);   // let the driver read the outcome before moving
        driveBackward(PARK_BACKWARD_TOTAL_INCHES - PULL_AWAY_INCHES);
        strafeLeft(PARK_STRAFE_LEFT_INCHES);

        robot.stop();
        limelight.stop();

        telemetry.addLine("--- Finished ---");
        telemetry.addData("Outcome", outcome);
        telemetry.addData("Shot", shotReport);
        telemetry.addData("We are", ourAlliance);
        telemetry.addData("Opponent", d.opposingAlliance);
        telemetry.update();
        while (opModeIsActive()) idle();
    }

    // -------------------- Detection --------------------

    /** Turn a set of seen tag IDs into the alliance decision. */
    private Detection classify(Set<Integer> ids) {
        Detection d = new Detection();
        d.ids = new TreeSet<>(ids);

        boolean oppRed  = countIn(ids, RED_AUDIENCE) >= OPPONENT_MIN_TAGS;
        boolean oppBlue = countIn(ids, BLUE_SCORING) >= OPPONENT_MIN_TAGS;

        if (oppRed && oppBlue) {
            d.tagsSeen = "Red Audience AND Blue Scoring";
            d.warnings.add("CONFLICT: saw both Red Audience and Blue Scoring tags");
        } else if (oppRed) {
            d.tagsSeen = "Red Audience";
            d.opposingAlliance = "Red";
            d.ourAlliance = "Blue";
            d.expectedGroup = BLUE_AUDIENCE;
        } else if (oppBlue) {
            d.tagsSeen = "Blue Scoring";
            d.opposingAlliance = "Blue";
            d.ourAlliance = "Red";
            d.expectedGroup = RED_SCORING;
        } else if (!ids.isEmpty()) {
            d.tagsSeen = "Nothing from Red Audience / Blue Scoring";
            d.warnings.add("Only saw tags from groups that should not be visible "
                    + "(field may be set up wrong)");
        }

        // Our expected tags should NOT be visible before the tip.
        if (d.expectedGroup >= 0
                && countIn(ids, d.expectedGroup) >= MIN_TAGS_IN_GROUP) {
            d.warnings.add("Expected tags already visible before the tip "
                    + "(field set up wrong or already tipped)");
        }

        d.shootAllowed = d.expectedGroup >= 0
                && (d.warnings.isEmpty() || SHOOT_ON_SETUP_WARNING);
        return d;
    }

    private void showDetection(Detection d, String phase) {
        telemetry.addLine("=== TAG DETECTION ===");
        telemetry.addData("Phase", phase);
        telemetry.addData("1. Tags seen", d.tagsSeen + (d.ids.isEmpty() ? "" : " " + d.ids));
        telemetry.addData("2. Opposing alliance", d.opposingAlliance);
        telemetry.addData("3. Our alliance", d.ourAlliance);
        telemetry.addData("4. Expecting tags",
                d.expectedGroup >= 0 ? describeGroup(d.expectedGroup) + " " + tagList(d.expectedGroup)
                        : "none");
        if (d.warnings.isEmpty()) {
            telemetry.addData("Field setup", d.expectedGroup >= 0 ? "OK" : "waiting for tags");
        } else {
            for (String w : d.warnings) telemetry.addData("WARNING", w);
        }
        telemetry.addData("Will shoot", d.shootAllowed ? "YES" : "NO");
        telemetry.update();
    }

    /** Sample the camera, remember what was seen, and return IDs seen right now. */
    private Set<Integer> sampleTags() {
        Set<Integer> now = visibleIds();
        double t = clock.seconds();
        for (int id : now) lastSeen.put(id, t);
        return now;
    }

    /** IDs seen within the last windowSeconds. */
    private Set<Integer> recentIds(double windowSeconds) {
        Set<Integer> out = new HashSet<>();
        double t = clock.seconds();
        for (Map.Entry<Integer, Double> e : lastSeen.entrySet()) {
            if (t - e.getValue() <= windowSeconds) out.add(e.getKey());
        }
        return out;
    }

    /** Fresh tag IDs (30-45) visible in the latest Limelight result. */
    private Set<Integer> visibleIds() {
        Set<Integer> seen = new HashSet<>();
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()
                || result.getStaleness() > MAX_RESULT_AGE_MS) {
            return seen;
        }
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id >= 30 && id <= 45) seen.add(id);
        }
        return seen;
    }

    /** How many tags from the given group are in the set. */
    private int countIn(Set<Integer> ids, int group) {
        int n = 0;
        for (int id : TAG_GROUPS[group]) {
            if (ids.contains(id)) n++;
        }
        return n;
    }

    // -------------------- Tag group helpers --------------------

    /** "Red" for tag IDs 30-37, "Blue" for 38-45. */
    private String allianceOfGroup(int group) {
        return TAG_GROUPS[group][0] <= 37 ? "Red" : "Blue";
    }

    private String describeGroup(int group) {
        String cell = (group == RED_SCORING || group == BLUE_SCORING) ? "Scoring (far)" : "Audience";
        return allianceOfGroup(group) + " " + cell;
    }

    private String tagList(int group) {
        StringBuilder sb = new StringBuilder("[");
        for (int i = 0; i < TAG_GROUPS[group].length; i++) {
            if (i > 0) sb.append(", ");
            sb.append(TAG_GROUPS[group][i]);
        }
        return sb.append("]").toString();
    }

    // -------------------- Shooter + maneuvers --------------------

    public void shootPreloads(double shootSeconds) {
        if (!opModeIsActive()) return;
        shooter.toggle();
        double peakRpm = 0.0;
        timer.reset();
        while (opModeIsActive() && !shooter.isGateOpen() && timer.seconds() < SPINUP_TIMEOUT_SECONDS) {
            shooter.update();
            peakRpm = Math.max(peakRpm, robot.getShooterRpm());
            showShooterTelemetry("Spinning up");
        }
        if (shooter.isGateOpen()) {
            shotReport = String.format("RPM verified in %.1f s (peak %.0f)", timer.seconds(), peakRpm);
        } else {
            shooter.forceFeed();
            shotReport = String.format("RPM NOT verified (peak %.0f) - fired anyway", peakRpm);
        }
        while (opModeIsActive() && shooter.getState() == ShooterSequence.State.OPENING) {
            shooter.update();
            showShooterTelemetry("Gate opening");
        }
        if (opModeIsActive()) {
            timer.reset();
            while (opModeIsActive() && timer.seconds() < shootSeconds) {
                shooter.update();
                showShooterTelemetry(String.format("Shooting (%.1f s left)", shootSeconds - timer.seconds()));
            }
        }
        shooter.forceStop();
    }

    private void showShooterTelemetry(String phase) {
        telemetry.addData("Phase", phase);
        telemetry.addData("Shot", shotReport);
        telemetry.addData("RPM", "%.0f / %.0f", robot.getShooterRpm(), ShooterSequence.TARGET_RPM);
        telemetry.addData("We are", ourAlliance);
        telemetry.update();
    }

    public void driveForward(double inches)  { straightDrive(DRIVE_POWER, 0.0, inches, "Forward " + inches); }
    public void driveBackward(double inches) { straightDrive(-DRIVE_POWER, 0.0, inches, "Backward " + inches); }
    public void strafeLeft(double inches)    { straightDrive(0.0, -DRIVE_POWER, inches, "Strafe left " + inches); }
    public void strafeRight(double inches)   { straightDrive(0.0, DRIVE_POWER, inches, "Strafe right " + inches); }
    public void turnLeft(double degrees)  { targetHeading += degrees; turnToTarget("Turn left " + degrees); }
    public void turnRight(double degrees) { targetHeading -= degrees; turnToTarget("Turn right " + degrees); }

    private void straightDrive(double axial, double lateral, double inches, String label) {
        if (!opModeIsActive()) return;
        int targetTicks = (int) Math.round(Math.abs(inches) * RobotHardware.TICKS_PER_INCH);
        robot.setDriveMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        robot.setDriveMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        timer.reset();
        while (opModeIsActive() && robot.getAverageDriveTicks() < targetTicks && timer.seconds() < MOVE_TIMEOUT_SECONDS) {
            robot.drive(axial, lateral, 0.0);
            telemetry.addData("Status", outcome);
            telemetry.addData("Maneuver", label);
            telemetry.update();
        }
        robot.stop();
        sleep(150);
    }

    private void turnToTarget(String label) {
        if (!opModeIsActive()) return;
        robot.setDriveMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        timer.reset();
        double error = angleWrap(targetHeading - robot.getHeading());
        while (opModeIsActive() && Math.abs(error) > HEADING_TOLERANCE_DEG && timer.seconds() < MOVE_TIMEOUT_SECONDS) {
            double power = Math.max(-TURN_POWER, Math.min(TURN_POWER, TURN_POWER * (error / 45.0)));
            if (Math.abs(power) < 0.12) power = Math.copySign(0.12, power);
            robot.drive(0.0, 0.0, power);
            telemetry.addData("Maneuver", label);
            telemetry.update();
            error = angleWrap(targetHeading - robot.getHeading());
        }
        robot.stop();
        sleep(150);
    }

    private double angleWrap(double degrees) {
        while (degrees > 180) degrees -= 360;
        while (degrees <= -180) degrees += 360;
        return degrees;
    }
}
