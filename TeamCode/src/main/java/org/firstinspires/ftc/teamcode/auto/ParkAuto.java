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

        // start = where we place it (from the visualizer screenshot): back on the wall, facing the field
        // drives up the left side (clear of the hive and the left-wall flower) into the loading zone.
        // everything is relative to the start, so it works the same on either alliance.
        Pose start = poseFactory.of(57, 8, 90);
        Pose control = poseFactory.of(24, 50, 90);    // bends the path left, away from the hive
        Pose park = poseFactory.of(13, 109, 90);      // ~3 in into the loading zone, ~7 in off the wall

        Follower follower = Constants.create(hardwareMap);
        follower.setPose(start);

        // no turning
        Path toPark = Paths.curve(start, control, park).constant(park);

        waitForStart();

        follower.follow(toPark);
        while (opModeIsActive()) {
            follower.update();
        }
    }
}
