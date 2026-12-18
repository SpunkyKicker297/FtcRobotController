/*
 * FlowerArmServoTuner.java
 *
 * A dedicated test OpMode for finding and checking the UP (stowed) and DOWN
 * (reaching into the flower) positions of the flower arm servo (flower_arm).
 * No motors run, so you can safely watch the arm while you adjust it.
 *
 * Button names match the REV USB PS4-style gamepad (REV-31-2983).
 *
 * -----------------------------------------------------------------------------
 * CONTROLS (gamepad1)
 * -----------------------------------------------------------------------------
 *   COMPETITION POSITIONS (the values currently in RobotHardware.java)
 *     Triangle (press) ...... full move to competition UP   (FLOWER_ARM_UP_POSITION)
 *     Cross    (press) ...... full move to competition DOWN (FLOWER_ARM_DOWN_POSITION)
 *
 *   FINE ADJUSTMENT
 *     D-pad up   (press) .... move the arm UP one small step
 *     D-pad down (press) .... move the arm DOWN one small step
 *     Hold R1 ............... use BIG steps instead
 *
 *   SAVING NEW VALUES WHILE TUNING
 *     Square (press) ........ save current position as the new UP value
 *     Circle (press) ........ save current position as the new DOWN value
 *     D-pad left  (press) ... jump to the saved UP value
 *     D-pad right (press) ... jump to the saved DOWN value
 *
 * -----------------------------------------------------------------------------
 * HOW TO USE IT
 * -----------------------------------------------------------------------------
 *   1. Press Triangle and Cross to see how the CURRENT competition values behave.
 *      The arm should swing about 90 degrees between them.
 *   2. If they need changing, nudge with the D-pad to the right "up" spot and
 *      press Square, then to the right "down" spot and press Circle.
 *   3. Copy the two numbers shown on the Driver Station into RobotHardware.java:
 *        FLOWER_ARM_UP_POSITION   = <UP value>
 *        FLOWER_ARM_DOWN_POSITION = <DOWN value>
 *      (Replace the FLOWER_ARM_DOWN_POSITION formula with the plain number.)
 *   4. Redeploy, and press Triangle / Cross again to confirm.
 *
 * Saved values are NOT stored on the robot -- write them down before you stop.
 *
 * SAFETY: The arm starts at the competition UP position when you press PLAY.
 * If the arm hits something and the servo buzzes or strains, move it back
 * immediately. A stalled servo can overheat. If the arm moves the WRONG way
 * (D-pad up moves it down), change UP_SIGN below to +1.0 and swap the UP and
 * DOWN values in RobotHardware.java.
 */
package org.firstinspires.ftc.teamcode;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
@TeleOp(name = "Test: Flower Arm Tuner", group = "Test")
public class FlowerArmServoTuner extends LinearOpMode {
    // Step sizes in servo units (0.0 - 1.0). On a 300-degree servo,
    // 0.005 is about 1.5 degrees and 0.025 is about 7.5 degrees.
    private static final double SMALL_STEP = 0.005;
    private static final double BIG_STEP   = 0.025;
    // UP is a HIGHER servo value than DOWN (confirmed on the robot), so "up" adds.
    // If D-pad up moves the arm down, change this to -1.0.
    private static final double UP_SIGN = 1.0;
    @Override
    public void runOpMode() {
        // Only the servo is used here, so we don't call RobotHardware.init().
        // That keeps all motors untouched while tuning.
        Servo arm = hardwareMap.get(Servo.class, "flower_arm");
        double position   = RobotHardware.FLOWER_ARM_UP_POSITION;
        double savedUp    = RobotHardware.FLOWER_ARM_UP_POSITION;
        double savedDown  = RobotHardware.FLOWER_ARM_DOWN_POSITION;
        String lastAction = "Start (competition UP)";
        boolean prevUp = false, prevDown = false, prevLeft = false, prevRight = false;
        boolean prevTriangle = false, prevCross = false, prevSquare = false, prevCircle = false;
        telemetry.addLine("Flower Arm Tuner ready. Hands clear of the arm.");
        telemetry.addLine("Press PLAY - the arm moves to competition UP.");
        telemetry.update();
        waitForStart();
        arm.setPosition(position);
        while (opModeIsActive()) {
            double step = gamepad1.right_bumper ? BIG_STEP : SMALL_STEP;  // R1
            // Competition positions: full move in a single press.
            if (gamepad1.triangle && !prevTriangle) {
                position = RobotHardware.FLOWER_ARM_UP_POSITION;
                lastAction = "Competition UP";
            }
            if (gamepad1.cross && !prevCross) {
                position = RobotHardware.FLOWER_ARM_DOWN_POSITION;
                lastAction = "Competition DOWN";
            }
            // Fine adjustment.
            if (gamepad1.dpad_up && !prevUp) {
                position += UP_SIGN * step;
                lastAction = "Nudge up";
            }
            if (gamepad1.dpad_down && !prevDown) {
                position -= UP_SIGN * step;
                lastAction = "Nudge down";
            }
            // Save and recall tuning values.
            if (gamepad1.square && !prevSquare) {
                savedUp = position;
                lastAction = "Saved UP";
            }
            if (gamepad1.circle && !prevCircle) {
                savedDown = position;
                lastAction = "Saved DOWN";
            }
            if (gamepad1.dpad_left && !prevLeft) {
                position = savedUp;
                lastAction = "Jump to saved UP";
            }
            if (gamepad1.dpad_right && !prevRight) {
                position = savedDown;
                lastAction = "Jump to saved DOWN";
            }
            prevTriangle = gamepad1.triangle;
            prevCross    = gamepad1.cross;
            prevSquare   = gamepad1.square;
            prevCircle   = gamepad1.circle;
            prevUp       = gamepad1.dpad_up;
            prevDown     = gamepad1.dpad_down;
            prevLeft     = gamepad1.dpad_left;
            prevRight    = gamepad1.dpad_right;
            // Keep within the servo's legal range and send it.
            position = Math.max(0.0, Math.min(1.0, position));
            arm.setPosition(position);
            double travelDeg = Math.abs(savedDown - savedUp)
                    * RobotHardware.SERVO_RANGE_DEGREES;
            telemetry.addLine("=== FLOWER ARM TUNER ===");
            telemetry.addData("Current position", "%.3f", position);
            telemetry.addData("Approx. angle", "%.1f deg",
                    position * RobotHardware.SERVO_RANGE_DEGREES);
            telemetry.addData("Last action", lastAction);
            telemetry.addData("Step size", step == BIG_STEP ? "BIG (R1 held)" : "small");
            telemetry.addLine();
            telemetry.addData("Competition UP / DOWN", "%.3f / %.3f",
                    RobotHardware.FLOWER_ARM_UP_POSITION,
                    RobotHardware.FLOWER_ARM_DOWN_POSITION);
            telemetry.addData("Saved UP   (Square)", "%.3f", savedUp);
            telemetry.addData("Saved DOWN (Circle)", "%.3f", savedDown);
            telemetry.addData("Saved travel", "%.1f deg (goal: %.0f)", travelDeg,
                    RobotHardware.FLOWER_ARM_TRAVEL_DEGREES);
            telemetry.addLine();
            telemetry.addLine("Copy into RobotHardware.java:");
            telemetry.addLine(String.format("  FLOWER_ARM_UP_POSITION   = %.3f", savedUp));
            telemetry.addLine(String.format("  FLOWER_ARM_DOWN_POSITION = %.3f", savedDown));
            telemetry.addLine();
            telemetry.addLine("Triangle=UP  Cross=DOWN  Dpad up/down=nudge  R1=big");
            telemetry.addLine("Square/Circle=save UP/DOWN  Dpad L/R=go to saved");
            telemetry.update();
        }
    }
}
