package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class AutoPaths3Tip {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 5, 90);
    private final Pose intakecorner = poseFactory.of(10, 5, 0);
    private final Pose shot2Start = poseFactory.of(10, 5, 0);
    private final Pose shot2 = poseFactory.of(36, 120, 90);
    private final Pose shot2Control1 = poseFactory.of(31.7441, 48.023, 0);
    private final Pose shot3 = poseFactory.of(36, 132, 90);
    private final Pose intakeflower = poseFactory.of(47, 132, 90);
    private final Pose shot4Start = poseFactory.of(47, 132, 90);
    private final Pose shot4 = poseFactory.of(56, 5, 0);
    private final Pose shot4Control1 = poseFactory.of(3.5056, 62.3739, 0);
    private final Pose intakeflower2 = poseFactory.of(10, 47, 0);
    private final Pose shot5 = poseFactory.of(56, 5, 0);
    private final Pose parkStart = poseFactory.of(56, 5, 0);
    private final Pose park = poseFactory.of(4, 100, 90);

    public Path intakecorner() {
        return Paths.line(start, intakecorner).constant(intakecorner);
    }

    public Path shot2() {
        return Paths.curve(shot2Start, shot2Control1, shot2).linear(shot2Start, shot2);
    }

    public Path shot3() {
        return Paths.line(shot2, shot3).constant(shot3);
    }

    public Path intakeflower() {
        return Paths.line(shot3, intakeflower).constant(intakeflower);
    }

    public Path shot4() {
        return Paths.curve(shot4Start, shot4Control1, shot4).linear(shot4Start, shot4);
    }

    public Path intakeflower2() {
        return Paths.line(shot4, intakeflower2).constant(intakeflower2);
    }

    public Path shot5() {
        return Paths.line(intakeflower2, shot5).constant(shot5);
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }
}
