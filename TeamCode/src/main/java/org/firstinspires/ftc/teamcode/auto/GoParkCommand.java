package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.api.Paths;
import com.pedropathing.follower.Follower;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.CommandBase;

// 25 s cutoff: drives straight from wherever the robot is to the park spot
public class GoParkCommand extends CommandBase {
    private final Follower follower;
    private final Localizer localizer;
    private final Pose park;

    public GoParkCommand(Follower f, Localizer l, Pose parkPose) {
        follower = f;
        localizer = l;
        park = parkPose;
    }

    @Override
    public void initialize() {
        Pose here = localizer.pose();
        follower.follow(Paths.line(here, park).linear(here, park));
    }

    @Override
    public boolean isFinished() {
        return follower.atParametricEnd();
    }
}
