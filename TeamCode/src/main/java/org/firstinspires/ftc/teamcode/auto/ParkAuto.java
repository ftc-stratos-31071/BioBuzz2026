package org.firstinspires.ftc.teamcode.auto;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.localization.LocalizationSubsystem;

// LEAVE + PARK backup auto.
// PLACE: back of the robot against the side wall, right next to the loading zone,
//        with the loading zone on the robot's LEFT (robot just outside the zone line, not touching it).
// DOES:  1) drives forward off the wall, 2) slides left into the loading zone, then stops.
// distances are measured with the Pinpoint (x = forward, y = left), each step has a timeout for safety.
@Configurable
@Autonomous(name = "Park Only", group = "Auto")
public class ParkAuto extends LinearOpMode {

    public static double FORWARD_IN = 10;   // off the wall (LEAVE needs it not touching the wall)
    public static double LEFT_IN = -100;    // no slide (step 2 ends right away)
    public static double POWER = 0.3;
    public static long TIMEOUT_MS = 2000;  // per step, in case something goes wrong

    private DcMotorEx fl, fr, bl, br;

    @Override
    public void runOpMode() {
        fl = hardwareMap.get(DcMotorEx.class, "FL");
        fr = hardwareMap.get(DcMotorEx.class, "FR");
        bl = hardwareMap.get(DcMotorEx.class, "BL");
        br = hardwareMap.get(DcMotorEx.class, "BR");
        // same directions as the drivetrain
        fl.setDirection(DcMotor.Direction.REVERSE);
        fr.setDirection(DcMotor.Direction.FORWARD);
        bl.setDirection(DcMotor.Direction.REVERSE);
        br.setDirection(DcMotor.Direction.FORWARD);
        for (DcMotorEx m : new DcMotorEx[]{fl, fr, bl, br}) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        LocalizationSubsystem loc = new LocalizationSubsystem(hardwareMap, "pinpoint", 0, 0, 0, false);

        waitForStart();

        // 1) forward off the wall
        ElapsedTime t = new ElapsedTime();
        while (opModeIsActive() && t.milliseconds() < TIMEOUT_MS) {
            loc.periodic();
            if (loc.getX() >= FORWARD_IN) break;
            drive(POWER, 0);
            telemetry.addData("step", "forward");
            telemetry.addData("x", loc.getX());
            telemetry.update();
        }
        drive(0, 0);
        sleep(200);

        // 2) slide left into the loading zone
        t.reset();
        while (opModeIsActive() && t.milliseconds() < TIMEOUT_MS) {
            loc.periodic();
            if (loc.getY() >= LEFT_IN) break;
            drive(0, POWER);
            telemetry.addData("step", "left");
            telemetry.addData("y", loc.getY());
            telemetry.update();
        }
        drive(0, 0);

        while (opModeIsActive()) {
            loc.periodic();
            telemetry.addData("done x", loc.getX());
            telemetry.addData("done y", loc.getY());
            telemetry.update();
        }
    }

    // forward = + forward, left = + strafe left (mecanum)
    private void drive(double forward, double left) {
        fl.setPower(forward - left);
        fr.setPower(forward + left);
        bl.setPower(forward + left);
        br.setPower(forward - left);
    }
}
