package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.CommandBase;

// drives one Pedro path, ends when the robot reaches the end of it
public class FollowPathCommand extends CommandBase {
    private final Follower follower;
    private final Path path;

    public FollowPathCommand(Follower f, Path p) {
        follower = f;
        path = p;
    }

    @Override
    public void initialize() {
        follower.follow(path);
    }

    @Override
    public boolean isFinished() {
        return follower.atParametricEnd();
    }
}
