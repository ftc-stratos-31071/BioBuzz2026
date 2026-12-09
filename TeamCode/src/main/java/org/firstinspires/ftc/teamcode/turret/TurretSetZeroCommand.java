//package org.firstinspires.ftc.teamcode.turret;
//
//import com.seattlesolvers.solverslib.command.CommandBase;
//
//import org.firstinspires.ftc.teamcode.shooter.AutoAimSubsystem;
//
//public class TurretSetZeroCommand extends CommandBase {
//    private final TurretSubsystem turret;
//
//    public TurretSetZeroCommand(TurretSubsystem t) {
//        turret = t;
//        addRequirements(t);
//    }
//
//    @Override
//    public void initialize() {
//        turret.reset();
//        AutoAimSubsystem.CONTROL_TURRET = true;
//        TurretSubsystem.MANUAL_TEST = false;
//    }
//
//    @Override
//    public boolean isFinished() {
//        return true; // Ends immediately after toggling
//    }
//}