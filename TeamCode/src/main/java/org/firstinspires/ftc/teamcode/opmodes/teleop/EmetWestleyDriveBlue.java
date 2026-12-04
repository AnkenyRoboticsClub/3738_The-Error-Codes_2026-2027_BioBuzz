package org.firstinspires.ftc.teamcode.opmodes.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.AngularVelocity;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;
import org.firstinspires.ftc.teamcode.subsystems.PollenManipulator;
import org.firstinspires.ftc.teamcode.subsystems.TankDriveTrain;
import org.firstinspires.ftc.teamcode.subsystems.VisionCalibration;

@TeleOp
public class EmetWestleyDriveBlue extends LinearOpMode {
    // Starter bot OpMode for 2026-2027 season

    // Devices and systems
    private TankDriveTrain driveTrain;
    private PollenManipulator pollenManipulator;
    private VisionCalibration vision;

    // Declare pollenPusher in OpMode class to properly initialize at start
    private Servo pollenPusher;

    // Statuses
    private boolean xPressed = false;
    private boolean yPressed = false;
    private boolean pusherToggle = false;
    private boolean isVisionAligned = false;
    private double manualIntakeInput = 0.0;
    private double manualFeederInput = 0.0;
    private double manualFlywheelTarget = 0.0;


    @Override
    public void runOpMode() {
        // Create instances of systems
        driveTrain = new TankDriveTrain(hardwareMap);
        pollenManipulator = new PollenManipulator(hardwareMap);
        vision = new VisionCalibration(hardwareMap);
        pollenPusher = hardwareMap.get(Servo.class, RobotConstants.SERVO_PUSHER);

        telemetry.addData("Status", "Running");
        telemetry.update();

        waitForStart();

        if (opModeIsActive()) {
            // Code that runs once on start
            pollenPusher.setPosition(RobotConstants.PUSHER_POS_UP);
            driveTrain.setDriveInputCurve(0.5);

            while (opModeIsActive()) {
                // Set drive inputs
                double driveY = gamepad1.left_stick_y;
                double turn = gamepad1.right_stick_x;

                // Update launch button status
                boolean newLaunchPress = gamepad1.x && !xPressed;
                xPressed = gamepad1.x;

                // ---------- Manual controls ----------
                // Set inputs to zero, so when input is released movement stops
                manualIntakeInput = 0.0;
                manualFeederInput = 0.0;
                manualFlywheelTarget = 0.0;

                /* Old:
                 * Right/left bumper: intake/outtake
                 * Right/left trigger (squish): feeder/flywheel
                 *
                 * New:
                 * Right/left bumper: intake/outtake
                 * Right/left trigger (squish): feeder/flywheel
                 * YES THEY ARE SAME this is just documenting changes
                 */

                if (gamepad1.right_bumper) {
                    manualIntakeInput = RobotConstants.INTAKE_SPEED; // Forward intake
                } else if (gamepad1.left_bumper) {
                    manualIntakeInput = -RobotConstants.INTAKE_SPEED; // Outtake
                }

                if (gamepad1.right_trigger > 0.5) {
                    manualFeederInput = RobotConstants.FEEDER_SPEED; // Forward feeder
                }

                if (gamepad1.left_trigger > 0.5) {
                    manualFlywheelTarget = RobotConstants.FLYWHEEL_TARGET_VELOCITY; // Run manual flywheel
                } else if (gamepad1.b) {
                    manualFlywheelTarget = -RobotConstants.FLYWHEEL_TARGET_VELOCITY; // Backwards!
                }

                // Check if manual controls are active
                boolean isManualInputActive = (Math.abs(manualIntakeInput) > 0.05) ||
                        (Math.abs(manualFeederInput) > 0.05) ||
                        (Math.abs(manualFlywheelTarget) > 0.05);

                // If active, set motor powers
                if (isManualInputActive) {
                    pollenManipulator.setManualControls(manualIntakeInput, manualFeederInput, manualFlywheelTarget);
                } else if (pollenManipulator.getCurrentState() == PollenManipulator.State.MANUAL_CONTROL) {
                    // If no manual controls are being given, stop overriding to allow for regular pollen manipulation
                    pollenManipulator.disableOverride();
                }

                // ---------- Switch pollen manipulator modes ----------
                if (newLaunchPress) {
                    // Spin up and launch if hold or intaking
                    if (pollenManipulator.getCurrentState() == PollenManipulator.State.HOLD) {
                        pollenManipulator.setState(PollenManipulator.State.FLY_SPINUP);
                    }
                }

                // Reset imu direction on button press
                if (gamepad1.options) {
                    driveTrain.imuResetYaw();
                }

                // Start system loops
                if (gamepad1.a) {
                    // Disable drive joysticks, instead align to hive
                    isVisionAligned = vision.rotateAndDistanceAlign(driveTrain, 39, 43);
                } else {
                    driveTrain.drive(driveY, turn);
                }

                pollenManipulator.run();

                // Servo control for poking out pollen
                if (gamepad1.y && !yPressed) {
                    // Do on press and if not previously pressed (if new press, NOT hold):
                    pusherToggle = !pusherToggle; // Flip pusher toggle
                }
                yPressed = gamepad1.y; // Track previous press (held or not held)

                if (pusherToggle) {
                    pollenPusher.setPosition(RobotConstants.PUSHER_POS_DOWN);
                } else {
                    pollenPusher.setPosition(RobotConstants.PUSHER_POS_UP);
                }

                // Telemetry
                updateDriveTelemetry();
            }
        }
    }

    // Telemetry
    private void updateDriveTelemetry() {
        // Retrieve rotational angles and velocities
        YawPitchRollAngles orientation = driveTrain.getRobotYawPitchRollAngles();
        AngularVelocity angularVelocity = driveTrain.getRobotAngularVelocity();

        telemetry.addLine("Tap x for launch sequence");
        telemetry.addData("Current intake state", pollenManipulator.getCurrentState());
        telemetry.addData("Intake velocity", (int) pollenManipulator.getFlywheelVelocity());
        telemetry.addLine();
        telemetry.addData("Left motor power", "%.2f", driveTrain.getLeftPower());
        telemetry.addData("Right motor power", "%.2f", driveTrain.getRightPower());
        telemetry.addLine();
        telemetry.addData("Yaw (Z)", "%.2f Deg. (Heading)", orientation.getYaw(AngleUnit.DEGREES));
        telemetry.update();
    }
}
