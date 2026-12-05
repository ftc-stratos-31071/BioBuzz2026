package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

// backup auto: only drives from the start spot to park (LEAVE + PARK = 8 points)
@Autonomous(name = "Park Only", group = "Auto")
public class ParkAuto extends LinearOpMode {

    @Override
    public void runOpMode() {
        PoseFactory poseFactory = PoseFactory.degrees();

        Pose start = poseFactory.of(83.3, 134, 270);    // same spot as Main Auto, but facing the field (back against the top wall)
        Pose control = poseFactory.of(128, 110, 270);   // pulls the curve right, around the hive
        Pose park = poseFactory.of(129, 36, 270);       // partly in the loading zone, off the wall

        Follower follower = Constants.create(hardwareMap);
        follower.setPose(start);

        // faces 270 the whole way, no turning
        Path toPark = Paths.curve(start, control, park).constant(park);

        waitForStart();

        follower.follow(toPark);
        while (opModeIsActive()) {
            follower.update();
        }
    }
}
