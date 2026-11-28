package org.firstinspires.ftc.teamcode.drivetrain;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@Configurable
@TeleOp(name="Drive Forward Test", group="Test")
public class DriveForwardTest extends LinearOpMode {

    public static double POWER = 0.5;

    @Override
    public void runOpMode() {
        String[] names = {"FL", "FR", "BL", "BR"};
        DcMotorEx[] motors = new DcMotorEx[4];

        for (int i = 0; i < 4; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, names[i]);
        }
        motors[0].setDirection(DcMotor.Direction.REVERSE);
        motors[2].setDirection(DcMotor.Direction.REVERSE);
        motors[3].setDirection(DcMotor.Direction.FORWARD);

        waitForStart();

        while (opModeIsActive()) {
            for (int i = 0; i < 4; i++) {
                motors[i].setPower(POWER);
                telemetry.addData(names[i], "%.0f ticks/s", motors[i].getVelocity());
            }
            telemetry.update();
        }
    }
}
