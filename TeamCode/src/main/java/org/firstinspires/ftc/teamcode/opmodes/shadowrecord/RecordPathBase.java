package org.firstinspires.ftc.teamcode.opmodes.shadowrecord;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.constants.RobotConstants;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.io.PrintWriter;
import java.util.ArrayList;

// Not needed here anymore (not an OpMode) - @TeleOp(group = "Path Recording")
public abstract class RecordPathBase extends LinearOpMode {
    protected abstract String getShadowFileName();
  
    // BioBuzz Starter Bot Configuration
    private DcMotor leftDrive;
    private DcMotor rightDrive;
    private DcMotorEx flywheelMotor;
    private CRServo feederServo;
    private DcMotor intakeMotor;
    private Servo pusherServo;

    // Recording Setup
    private boolean isRecording = false;
    private boolean lastAState = false;
    private final ElapsedTime runtime = new ElapsedTime();
    private double nextRecordTime = 0.0;
    private final double RECORD_INTERVAL_SECS = 0.020; // 20ms (50Hz sampling)
    private final double DRIVE_SPEED_MULTIPLIER = 1.0; // Scale down drive powers (0.4 = 40% speed)
    private final double TURN_SPEED_MULTIPLIER = 0.5; // Scale down turn speed
    private final double DRIVE_INPUT_CURVE = 0.6;

    // RAM Buffer to prevent I/O blocking/lag during OpMode execution
    private final ArrayList<String> logBuffer = new ArrayList<>();

    @Override
    public void runOpMode() {
        // Hardware maps
        leftDrive = hardwareMap.get(DcMotor.class, RobotConstants.MOTOR_TANK_LEFT);
        rightDrive = hardwareMap.get(DcMotor.class, RobotConstants.MOTOR_TANK_RIGHT);
        flywheelMotor = hardwareMap.get(DcMotorEx.class, RobotConstants.MOTOR_FLY);
        feederServo = hardwareMap.get(CRServo.class, RobotConstants.SERVO_FEEDER);
        intakeMotor = hardwareMap.get(DcMotor.class, RobotConstants.MOTOR_INTAKE);
        pusherServo = hardwareMap.get(Servo.class, RobotConstants.SERVO_PUSHER);

        // Starter bot basic direction setup
        leftDrive.setDirection(DcMotor.Direction.REVERSE);
        rightDrive.setDirection(DcMotor.Direction.FORWARD);

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        feederServo.setDirection(DcMotorSimple.Direction.FORWARD);
        flywheelMotor.setDirection(DcMotorSimple.Direction.FORWARD);

        // Use encoders for better accuracy
        leftDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        rightDrive.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        double pusherPosition = RobotConstants.PUSHER_POS_UP; // Set pollen pusher up at start

        // Control Hub Scoped Storage Path (Safe for Android 10+)
        File logFile = AppUtil.getInstance().getSettingsFile(getShadowFileName());

        telemetry.addData("Status", "Initialized. Press 'A' to Start Recording.");
        telemetry.update();

        waitForStart();
        runtime.reset();

        while (opModeIsActive()) {
            // This class does not implement robot subsystems
            // because it needs direct access to motor input powers.

            // 1. Tank Drive Controls
            double drive = -gamepad1.left_stick_y;
            double turn = -gamepad1.right_stick_x;

            // Deadzone filter
            if (Math.abs(drive) < RobotConstants.CONTROLLER_DEADZONE) {
                drive = 0;
            }
            if (Math.abs(turn) < RobotConstants.CONTROLLER_DEADZONE) {
                turn = 0;
            }

            // Filter stick inputs
            drive = (DRIVE_INPUT_CURVE*(Math.pow(drive, 3)))+((1-DRIVE_INPUT_CURVE)*drive);
            turn = (DRIVE_INPUT_CURVE*(Math.pow(turn, 3)))+((1-DRIVE_INPUT_CURVE)*turn);

            // Scale turn speed
            turn *= TURN_SPEED_MULTIPLIER;

            double leftPower = drive + turn;
            double rightPower = drive - turn;

            // Normalize Drivetrain Powers
            double max = Math.max(Math.abs(leftPower), Math.abs(rightPower));
            if (max > 1.0) {
                leftPower /= max;
                rightPower /= max;
            }

            // Scale drive powers
            leftPower *= DRIVE_SPEED_MULTIPLIER;
            rightPower *= DRIVE_SPEED_MULTIPLIER;

            leftDrive.setPower(leftPower);
            rightDrive.setPower(rightPower);

            // 2. Flywheel Launcher Controls
            double flywheelPower;
            if (gamepad1.left_trigger > 0.5) {
                flywheelPower = RobotConstants.FLYWHEEL_TARGET_VELOCITY;
            } else {
                flywheelPower = 0.0;
            }
            flywheelMotor.setVelocity(flywheelPower);

            // 3. Intake Controls
            double feederPower = 0.0;
            double intakePower = 0.0;
            if (gamepad1.right_bumper) {
                intakePower = RobotConstants.INTAKE_SPEED;  // Intake
            } else if (gamepad1.left_bumper) {
                intakePower = -RobotConstants.INTAKE_SPEED; // Outtake
            }
            intakeMotor.setPower(intakePower);

            if (gamepad1.right_trigger > 0.5) {
                feederPower = RobotConstants.FEEDER_SPEED;
            }
            feederServo.setPower(feederPower);

            // 4. Pollen Pusher Controls
            if (gamepad1.dpad_down) {
                pusherPosition = RobotConstants.PUSHER_POS_DOWN;
            } else if (gamepad1.dpad_up) {
                pusherPosition = RobotConstants.PUSHER_POS_UP;
            }
            pusherServo.setPosition(pusherPosition);

            // 5. Record Toggle System (Gamepad 1 'A')
            boolean currentAState = gamepad1.a;
            if (currentAState && !lastAState) {
                isRecording = !isRecording;
                if (isRecording) {
                    nextRecordTime = runtime.seconds();
                }
            }
            lastAState = currentAState;

            // 6. Safe RAM Logging (No disk writes while active)
            if (isRecording && runtime.seconds() >= nextRecordTime) {
                nextRecordTime += RECORD_INTERVAL_SECS;
                // CSV Scheme: time, left, right, flywheel, feeder, pusher, intake
                String line = String.format(java.util.Locale.US, "%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f",
                        runtime.seconds(), leftPower, rightPower, flywheelPower, feederPower, pusherPosition, intakePower);
                logBuffer.add(line);
            }

            telemetry.addData("Recording Active", isRecording);
            telemetry.addData("Pathing File", getShadowFileName());
            telemetry.addData("Buffered Frames", logBuffer.size());
            telemetry.addData("Time Elapsed (s)", Math.round(runtime.seconds() * 100.0) / 100.0);
            telemetry.update();
        }

        // 7. Flush data to disk safely AFTER OpMode stops running
        if (!logBuffer.isEmpty()) {
            try (PrintWriter writer = new PrintWriter(new FileWriter(logFile, false))) {
                for (String line : logBuffer) {
                    writer.println(line);
                }
                writer.flush();
                telemetry.addData("Successfully saved path to", logFile.getName());
            } catch (IOException e) {
                telemetry.addData("File write error", e.getMessage());
            }
            telemetry.update();
        }
    }
}
