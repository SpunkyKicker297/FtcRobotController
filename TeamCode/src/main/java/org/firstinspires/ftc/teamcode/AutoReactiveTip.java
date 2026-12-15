package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.Arrays;

@Autonomous(name = "Auto: Reactive Tip (auto-detect + shoot + park)", group = "Competition")
public class AutoReactiveTip extends LinearOpMode {

    private final RobotHardware robot = new RobotHardware();
    private final ElapsedTime timer = new ElapsedTime();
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

    private static final double DRIVE_POWER = 0.4;
    private static final double TURN_POWER = 0.4;
    private static final double HEADING_TOLERANCE_DEG = 2.0;
    private static final double MOVE_TIMEOUT_SECONDS = 5.0;

    private double targetHeading = 0.0;
    private String shotReport = "not run yet";
    private int[] expectedOurTags = new int[0];
    private int opponentTagSeen = -1;
    private String opponentAlliance = "Unknown";
    private String ourAlliance = "Unknown";
    private String opponentCell = "Unknown";
    private String ourCell = "Unknown";

    @Override
    public void runOpMode() {
        robot.init(hardwareMap);
        shooter = new ShooterSequence(robot);

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(APRILTAG_PIPELINE);
        limelight.start();

        telemetry.addData("Status", "Initialized - waiting for PLAY");
        telemetry.update();

        waitForStart();
        if (!opModeIsActive()) return;

        robot.resetHeading();
        targetHeading = 0.0;
        ElapsedTime autoTimer = new ElapsedTime();

        // =====================================================================
        // 1. Detect opponent tag ID
        // =====================================================================
        opponentTagSeen = waitForAnyTag(2.5);
        if (opponentTagSeen < 0) {
            telemetry.addData("Detection", "No hive tag seen in 2.5 s");
            telemetry.addData("Result", "Skipping tip wait - will park only");
            telemetry.update();
        } else {
            // =================================================================
            // 2. Determine alliances and expected tags
            // =================================================================
            TagInfo info = describeTag(opponentTagSeen);
            opponentAlliance = info.alliance;
            opponentCell = info.cell;
            ourAlliance = info.alliance.equals("Red") ? "Blue" : "Red";
            expectedOurTags = mapOpponentTagToOurTags(opponentTagSeen);
            ourCell = describeExpectedCell(expectedOurTags);

            telemetry.addLine("--- Tag Detection ---");
            telemetry.addData("Detected Tag ID", opponentTagSeen);
            telemetry.addData("That tag is", opponentAlliance + " " + opponentCell);
            telemetry.addData("Robot is on", ourAlliance + " alliance");
            telemetry.addData("Watching for", ourAlliance + " " + ourCell);
            telemetry.addData("Expected IDs", Arrays.toString(expectedOurTags));
            telemetry.update();
            sleep(800); // brief pause so driver can read the decision
        }

        // =====================================================================
        // 3-4. Wait for assumed tag
        // =====================================================================
        boolean tipConfirmed = false;
        ElapsedTime confirmTimer = new ElapsedTime();

        while (opModeIsActive()
                && autoTimer.seconds() < WAIT_FOR_TIP_TIMEOUT
                && autoTimer.seconds() < AUTO_DURATION - 4) {

            boolean seeingExpected = isAnyExpectedTagVisible();
            int currentlyVisible = getAnyVisibleTagId();

            if (seeingExpected) {
                if (!tipConfirmed) {
                    tipConfirmed = true;
                    confirmTimer.reset();
                } else if (confirmTimer.seconds() >= TIP_CONFIRM_SECONDS) {
                    double remaining = AUTO_DURATION - autoTimer.seconds();
                    telemetry.addLine("--- Tip Confirmed ---");
                    telemetry.addData("Saw expected tag", "yes");
                    telemetry.addData("Time remaining", "%.1f s", remaining);
                    if (remaining >= MIN_TIME_FOR_SHOOT_AND_PARK) {
                        telemetry.addData("Action", "Shooting");
                        telemetry.update();
                        shootPreloads(SHOOT_SECONDS);
                    } else {
                        telemetry.addData("Action", "Not enough time - skipping shot");
                        telemetry.update();
                    }
                    break;
                }
            } else {
                tipConfirmed = false;
            }

            telemetry.addLine("--- Waiting for our tip ---");
            telemetry.addData("Elapsed", "%.1f / %.0f s", autoTimer.seconds(), WAIT_FOR_TIP_TIMEOUT);
            telemetry.addData("Currently seeing ID", currentlyVisible >= 0 ? currentlyVisible : "none");
            telemetry.addData("Seeing our expected", seeingExpected);
            telemetry.addData("Confirm timer", "%.2f s", tipConfirmed ? confirmTimer.seconds() : 0);
            telemetry.addData("Time left in auto", "%.1f s", AUTO_DURATION - autoTimer.seconds());
            telemetry.update();
            idle();
        }

        if (!tipConfirmed && opponentTagSeen >= 0) {
            telemetry.addData("Result", "Timeout - no tip detected, parking");
            telemetry.update();
        }

        // =====================================================================
        // 5. Park
        // =====================================================================
        // driveBackward(12);
        // strafeLeft(42);   // or strafeRight
        // driveBackward(60);

        robot.stop();
        limelight.stop();

        telemetry.addLine("--- Finished ---");
        telemetry.addData("Status", "Done");
        telemetry.addData("Shot", shotReport);
        telemetry.addData("Opponent tag", opponentTagSeen);
        telemetry.addData("We are", ourAlliance);
        telemetry.update();
        while (opModeIsActive()) idle();
    }

    // -------------------- Tag description helpers --------------------

    private static class TagInfo {
        String alliance;
        String cell;
        TagInfo(String a, String c) { alliance = a; cell = c; }
    }

    private TagInfo describeTag(int id) {
        if (id >= 30 && id <= 33) return new TagInfo("Red", "Scoring (far)");
        if (id >= 34 && id <= 37) return new TagInfo("Red", "Audience");
        if (id >= 38 && id <= 41) return new TagInfo("Blue", "Audience");
        if (id >= 42 && id <= 45) return new TagInfo("Blue", "Scoring (far)");
        return new TagInfo("Unknown", "Unknown");
    }

    private String describeExpectedCell(int[] tags) {
        if (tags.length == 0) return "Unknown";
        int id = tags[0];
        if (id >= 30 && id <= 33) return "Scoring (far)";
        if (id >= 34 && id <= 37) return "Audience";
        if (id >= 38 && id <= 41) return "Audience";
        if (id >= 42 && id <= 45) return "Scoring (far)";
        return "Unknown";
    }

    private int[] mapOpponentTagToOurTags(int opponentId) {
        if (opponentId >= 30 && opponentId <= 33) return new int[]{42, 43, 44, 45};
        if (opponentId >= 34 && opponentId <= 37) return new int[]{38, 39, 40, 41};
        if (opponentId >= 38 && opponentId <= 41) return new int[]{34, 35, 36, 37};
        if (opponentId >= 42 && opponentId <= 45) return new int[]{30, 31, 32, 33};
        return new int[]{};
    }

    // -------------------- Detection helpers --------------------

    private int waitForAnyTag(double timeoutSeconds) {
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.seconds() < timeoutSeconds) {
            int id = getAnyVisibleTagId();
            if (id >= 30 && id <= 45) return id;
            telemetry.addData("Looking for tag...", "%.1f s", t.seconds());
            telemetry.update();
            idle();
        }
        return -1;
    }

    private int getAnyVisibleTagId() {
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return -1;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            if (id >= 30 && id <= 45) return id;
        }
        return -1;
    }

    private boolean isAnyExpectedTagVisible() {
        if (expectedOurTags.length == 0) return false;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return false;
        for (LLResultTypes.FiducialResult tag : result.getFiducialResults()) {
            int id = tag.getFiducialId();
            for (int expected : expectedOurTags) {
                if (id == expected) return true;
            }
        }
        return false;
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
