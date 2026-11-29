package org.firstinspires.ftc.teamcode.drivetrain;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

// robot-centric drive only (no odometry) - for checking if the drivetrain drifts when strafing
// left stick = drive/strafe, right stick = turn
@Configurable
@TeleOp(name="Robot Centric Drive Test", group="Test")
public class RobotCentricDriveTest extends LinearOpMode {

    public static double MAX_POWER = 1.0;

    @Override
    public void runOpMode() {
        String[] names = {"FL", "FR", "BL", "BR"};
        DcMotorEx[] motors = new DcMotorEx[4];

        for (int i = 0; i < 4; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, names[i]);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        // same directions as DrivetrainSubsystem (left side reversed)
        motors[0].setDirection(DcMotor.Direction.REVERSE);
        motors[2].setDirection(DcMotor.Direction.REVERSE);

        waitForStart();

        while (opModeIsActive()) {
            double y = -gamepad1.left_stick_y; // forward
            double x = gamepad1.left_stick_x;  // strafe
            double rx = gamepad1.right_stick_x; // turn

            double denominator = Math.max(Math.abs(y) + Math.abs(x) + Math.abs(rx), 1);
            double[] powers = {
                    (y + x + rx) / denominator, // FL
                    (y - x - rx) / denominator, // FR
                    (y - x + rx) / denominator, // BL
                    (y + x - rx) / denominator  // BR
            };

            for (int i = 0; i < 4; i++) {
                motors[i].setPower(powers[i] * MAX_POWER);
                telemetry.addData(names[i], "power %.2f   speed %.0f ticks/s", powers[i] * MAX_POWER, motors[i].getVelocity());
            }
            telemetry.update();
        }
    }
}
