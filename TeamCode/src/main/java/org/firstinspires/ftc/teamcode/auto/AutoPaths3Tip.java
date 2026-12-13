package org.firstinspires.ftc.teamcode.auto;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;

public class AutoPaths3Tip {

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Jibraan's red-side points, turned around onto the blue side (x -> 144-x, y -> 144-y, heading +180) so this auto
    // starts exactly like Main Auto. Works on red too: set up on red's matching spot, same as Main Auto.
    private final Pose start = poseFactory.of(87, 137.75, 0);           // same as Main Auto
    private final Pose wallOff = poseFactory.of(87, 136.75, 0);         // 1 in sideways off the wall so the wires don't rub it
    private final Pose cornerApproach = poseFactory.of(118, 136.75, 0); // fast up to here, then crawl into the corner
    private final Pose intakecorner = poseFactory.of(134, 136.75, 0);   // straight forward along the wall to the corner
    private final Pose shot2Start = poseFactory.of(134, 136.75, 0);
    // shot 2: right in front of the partner's line of 4 balls (bottom wall, between the corner and the bottom flower)
    private final Pose shot2 = poseFactory.of(108, 24, -90);
    private final Pose shot2Control1 = poseFactory.of(118, 100, 0);  // keeps the curve ~7 in off the right flower and clear of the hive
    // shot 3: drive straight forward through the line to pick the balls up, shoot from here
    private final Pose linePickup = poseFactory.of(108, 12, -90);
    // bottom flower pull, same spots as Main Auto's bottom flower (that one works): drop ramp, push in, back out
    private final Pose flowerDrop = poseFactory.of(90, 30, -90);
    private final Pose flowerClose = poseFactory.of(90, 16, -90);
    private final Pose flowerOut = poseFactory.of(90, 27, -90);
    private final Pose shot4Start = poseFactory.of(108, 12, -90);   // shot 3 is fired from the line pickup spot
    private final Pose shot4 = poseFactory.of(88, 139, 180);
    private final Pose shot4Control1 = poseFactory.of(140.4944, 81.6261, 0);
    private final Pose intakeflower2 = poseFactory.of(134, 97, 0);      // heading 0 so the intake faces the flower
    private final Pose shot5 = poseFactory.of(88, 139, 180);
    private final Pose parkStart = poseFactory.of(88, 139, 180);
    private final Pose park = poseFactory.of(140, 44, -90);

    // tiny strafe off the wall before anything else
    public Path wallOff() {
        return Paths.line(start, wallOff).constant(wallOff);
    }

    // off the wall -> most of the way to the corner, full speed
    public Path cornerApproach() {
        return Paths.line(wallOff, cornerApproach).constant(cornerApproach);
    }

    // last bit into the corner, slow
    public Path intakecorner() {
        return Paths.line(cornerApproach, intakecorner).constant(intakecorner);
    }

    public Path shot2() {
        return Paths.curve(shot2Start, shot2Control1, shot2).linear(shot2Start, shot2);
    }

    // shot 2 spot -> straight forward through the partner's line of balls
    public Path intakeLine() {
        return Paths.line(shot2, linePickup).constant(linePickup);
    }

    // shot 2 spot -> bottom flower drop spot (not used right now)
    public Path toFlower() {
        return Paths.line(shot2, flowerDrop).constant(flowerDrop);
    }

    public Path flowerPush() {
        return Paths.line(flowerDrop, flowerClose).constant(flowerClose);
    }

    public Path flowerOut() {
        return Paths.line(flowerClose, flowerOut).constant(flowerOut);
    }

    // back to the shot 2 spot to fire shot 3
    public Path shot3() {
        return Paths.line(flowerOut, shot2).constant(shot2);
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
