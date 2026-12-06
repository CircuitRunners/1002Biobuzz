package org.firstinspires.ftc.teamcode.testers;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.opmodes.teleops.CompetitionTeleOp;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.Poses;

@Configurable
@TeleOp(name = "Velocity Control Method", group = "TESTING")
public class VelocityControlMethod extends CompetitionTeleOp {
    // Manual targets
    public static double targetVelocity = 0, hoodAngle = 13;

    // PIDF tunables
    public static double kP = Shooter.Flywheel.pidfCoefficients.p, kI = Shooter.Flywheel.pidfCoefficients.i,
                        kD = Shooter.Flywheel.pidfCoefficients.d, kF = Shooter.Flywheel.pidfCoefficients.f;

    // Bang-bang tunables
    public static double BANG_BANG_THRESHOLD = Shooter.Flywheel.BANG_BANG_THRESHOLD, VELOCITY_TOLERANCE = Shooter.Flywheel.VELOCITY_TOLERANCE;
    public static double bbKS = Shooter.Flywheel.BANG_BANG_KS, bbKF = Shooter.Flywheel.BANG_BANG_KF, bbKV = Shooter.Flywheel.BANG_BANG_KV;

    @Override
    public void init() {
        super.init();
        shooter.setMode(Shooter.Mode.NO_TURRET);
        shooter.setControlMethod(Shooter.Flywheel.Control.BANG_BANG);
    }

    @Override
    protected void handleShooterMode() {
        super.handleShooterMode();
        handleControlMethod();
    }

    private void handleControlMethod() {
        if (!player1.wasJustPressed(GamepadKeys.Button.LEFT_BUMPER)) return;
        if (shooter.getControlMethod() == Shooter.Flywheel.Control.PIDF) {
            shooter.setControlMethod(Shooter.Flywheel.Control.BANG_BANG);
            gamepad1.rumble(1.0, 1.0, 200);
        } else {
            shooter.setControlMethod(Shooter.Flywheel.Control.PIDF);
            gamepad1.rumble(0.2, 0.2, 200);
        }
    }

    @Override
    protected void handleShootingState() {
        shooter.setPIDFCoefficients(new PIDFCoefficients(kP, kI, kD, kF));
        Shooter.Flywheel.BANG_BANG_THRESHOLD = BANG_BANG_THRESHOLD;
        Shooter.Flywheel.VELOCITY_TOLERANCE = VELOCITY_TOLERANCE;
        Shooter.Flywheel.BANG_BANG_KS = bbKS;
        Shooter.Flywheel.BANG_BANG_KF = bbKF;
        Shooter.Flywheel.BANG_BANG_KV = bbKV;

        shooter.setManualTargets(targetVelocity, hoodAngle);

        intake.unblockTransfer();
        if (player1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.2) {
            if (shooter.isReady()) intake.transfer();
            else intake.intakeUnblocking();
        }
        else if (player1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.2) intake.outtake();
        else intake.stopUnblocking();
    }

    @Override
    protected void updateTelemetry() {
        tele.header("CONTROL METHOD")
                .addData("Velocity Control", shooter.getControlMethod())
                .addLine("LEFT BUMPER -> switch PIDF / BANG_BANG")
                .addLine()
                .header("POSITIONS")
                .addData("Current Pose", currentPose)
                .addData("Target Pose", targetPose)
                .addData("Distance to Target", currentPose.distance(targetPose))
                .addData("Alliance", Poses.getCurrentAlliance())
                .addData("Current Zone", currentZone)
                .addLine()
                .header("STATES")
                .addData("Drive State", lMecDrive.getState())
                .addData("Auto Align", driveAutoAlign)
                .addData("Intake State", intake.getState())
                .addData("Shooter State", shooter.getMode())
                .addData("TeleOp State", mode)
                .addLine()
                .header("DIAGNOSTICS")
                .addData("Flywheel Power", shooter.getFlywheelPower())
                .addData("Wheel 1 Velo", shooter.getWheel1Velo())
                .addData("Wheel 2 Velo", shooter.getWheel2Velo())
                .addData("Flywheel Velocity", shooter.getFlywheelVelo())
                .addData("Target Flywheel Velocity", shooter.getTargetFlywheelVelo())
                .addData("Flywheel Ready", shooter.isReady())
                .addData("Hood Angle", shooter.getHoodAngle())
                .addData("Hood Offset", HOOD_OFFSET)
                .addData("Turret Angle", shooter.getTurretAngle())
                .addData("Turret Offset", TURRET_OFFSET)
                .addData("Target DY Inches", TARGET_DY_INCHES)
                .showLoopTime()
                .update();
    }
}
