package org.firstinspires.ftc.teamcode.auto;

import com.pedropathing.follower.Follower;
import com.seattlesolvers.solverslib.command.CommandBase;
import java.util.function.BooleanSupplier;

public class ParkPathCommand extends CommandBase {
    private final Follower follower;
    private final AutoPaths paths;
    private final BooleanSupplier top;

    public ParkPathCommand(Follower f, AutoPaths p, BooleanSupplier parkTop) {
        follower = f;
        paths = p;
        top = parkTop;
    }

    @Override
    public void initialize() {
        follower.follow(paths.path3(top.getAsBoolean()));
    }

    @Override
    public boolean isFinished() {
        return follower.atParametricEnd();
    }
}
