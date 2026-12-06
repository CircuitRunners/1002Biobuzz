package org.firstinspires.ftc.teamcode.testers;

import com.bylazar.configurables.annotations.Configurable;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.opmodes.teleops.CompetitionTeleOp;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.GlobalTelemetry;
import org.firstinspires.ftc.teamcode.util.Logger;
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

    // Indexed (one-ball-at-a-time) feed tunables
    public static boolean INDEXED_FEED = false;          // false -> original continuous feed
    public static boolean SLOW_FEED = true;             // true -> feed at 0.5 instead of 1.0 (keep true with velocity control, see below)
    public static double READY_DWELL_MS = 80;           // flywheel must stay in tolerance this long before feeding
    public static double MIN_SHOT_INTERVAL_MS = 150;    // minimum time between shots regardless of readiness
    public static double SHOT_DROP_THRESHOLD = 50;      // ticks/s drop from feed-start velocity that counts as a shot
    public static double FEED_TIMEOUT_MS = 600;         // give up on a feed if no shot detected

    // Transfer speed control. With RUN_USING_ENCODER the hub's velocity PID holds a speed, and Intake's
    // setPower(p) calls become "p * max motor speed" targets, so feed speed no longer depends on how
    // many balls are loaded. REQUIRES an encoder cable on the motor, otherwise it runs at full power.
    // Use a target below 1.0 (SLOW_FEED) so the motor has headroom to hold speed under a 4-ball load.
    public static boolean VELOCITY_TRANSFER = true;
    public static boolean VELOCITY_INTAKE = false;
    private DcMotorEx transferMotor, intakeMotor;
    private boolean transferVelocityApplied, intakeVelocityApplied;

    private enum FeedState { STAGING, FEEDING }
    private FeedState feedState = FeedState.STAGING;
    private final ElapsedTime readyTimer = new ElapsedTime();
    private final ElapsedTime feedTimer = new ElapsedTime();
    private final ElapsedTime shotIntervalTimer = new ElapsedTime();
    private double feedStartVelocity, minVelocityDuringShot;
    private double lastShotFeedVelocity, lastShotInterval, lastShotFeedTime;
    private int shotCount, feedTimeouts;

    @Override
    public void init() {
        super.init();
        // Logger.start(this);

        // CHECK LOOP TIMES
        // tele = new GlobalTelemetry(telemetry, true);
        shooter.setMode(Shooter.Mode.NO_TURRET);
        shooter.setControlMethod(Shooter.Flywheel.Control.BANG_BANG);

        // Same objects Intake uses; Intake's constructor resets them to RUN_WITHOUT_ENCODER in other opmodes
        transferMotor = hardwareMap.get(DcMotorEx.class, "transfer");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intake");
        transferVelocityApplied = !VELOCITY_TRANSFER;
        intakeVelocityApplied = !VELOCITY_INTAKE;
        applyMotorModes();
    }

    private void applyMotorModes() {
        if (VELOCITY_TRANSFER != transferVelocityApplied) {
            transferMotor.setMode(VELOCITY_TRANSFER ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            transferVelocityApplied = VELOCITY_TRANSFER;
        }
        if (VELOCITY_INTAKE != intakeVelocityApplied) {
            intakeMotor.setMode(VELOCITY_INTAKE ? DcMotor.RunMode.RUN_USING_ENCODER : DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intakeVelocityApplied = VELOCITY_INTAKE;
        }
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
        applyMotorModes(); // lets VELOCITY_TRANSFER / VELOCITY_INTAKE be toggled live from the dashboard

        double velocity = shooter.getFlywheelVelo();
        if (!shooter.isReady()) readyTimer.reset();
        minVelocityDuringShot = Math.min(minVelocityDuringShot, velocity); // lowest velo since last feed start

        boolean feedPressed = player1.getTrigger(GamepadKeys.Trigger.RIGHT_TRIGGER) > 0.2;
        if (!feedPressed) feedState = FeedState.STAGING;

        if (feedPressed && INDEXED_FEED) {
            handleIndexedFeed(velocity);
        } else if (feedPressed) {
            // Original continuous feed, kept for A/B comparison
            intake.unblockTransfer();
            if (shooter.isReady()) intake.transfer();
            else intake.intakeUnblocking();
        }
        else if (player1.getTrigger(GamepadKeys.Trigger.LEFT_TRIGGER) > 0.2) intake.outtake();
        else intake.stopUnblocking();
    }

    /**
     * Fires one ball at a time:
     * STAGING  - blocker closed, transfer runs until a ball sits at sensor1. Waits until the flywheel
     *            has been in tolerance for READY_DWELL_MS and MIN_SHOT_INTERVAL_MS has passed.
     * FEEDING  - blocker open, transfer runs until a shot is detected (flywheel velocity drops
     *            SHOT_DROP_THRESHOLD below its value at feed start) or FEED_TIMEOUT_MS passes.
     *            Then it immediately returns to STAGING so the next ball is held back.
     */
    private void handleIndexedFeed(double velocity) {
        switch (feedState) {
            case STAGING:
                intake.intake(); // closes blocker, transfer stops once sensor1 sees a ball
                if (intake.transferHasBall()
                        && readyTimer.milliseconds() >= READY_DWELL_MS
                        && shotIntervalTimer.milliseconds() >= MIN_SHOT_INTERVAL_MS) {
                    feedState = FeedState.FEEDING;
                    feedStartVelocity = velocity;
                    minVelocityDuringShot = velocity;
                    feedTimer.reset();
                }
                break;

            case FEEDING:
                if (SLOW_FEED) intake.slowTransfer();
                else intake.transfer();

                boolean shotDetected = feedStartVelocity - velocity >= SHOT_DROP_THRESHOLD;
                boolean timedOut = feedTimer.milliseconds() >= FEED_TIMEOUT_MS;

                if (shotDetected || timedOut) {
                    if (shotDetected) {
                        shotCount++;
                        lastShotInterval = shotIntervalTimer.milliseconds();
                        lastShotFeedVelocity = feedStartVelocity;
                        lastShotFeedTime = feedTimer.milliseconds();
                    } else {
                        feedTimeouts++;
                    }
                    shotIntervalTimer.reset();
                    feedState = FeedState.STAGING;
                    intake.intake(); // close blocker this loop, don't wait for the next one
                }
                break;
        }
    }

    @Override
    protected void updateTelemetry() {
        tele.header("CONTROL METHOD")
                .addData("Velocity Control", shooter.getControlMethod())
                .addLine("LEFT BUMPER -> switch PIDF / BANG_BANG")
                .addLine()
                .header("FEED")
                .addData("Indexed Feed", INDEXED_FEED)
                .addData("Feed State", feedState)
                .addData("Ball Staged (sensor1)", intake.transferHasBall())
                .addData("Shots Detected", shotCount)
                .addData("Feed Timeouts", feedTimeouts)
                .addData("Last Shot Feed-Start Velo", lastShotFeedVelocity)
                .addData("Last Shot Min Velo", minVelocityDuringShot)
                .addData("Last Shot Feed Time (ms)", lastShotFeedTime)
                .addData("Last Shot Interval (ms)", lastShotInterval)
                .addData("Transfer Velocity Control", VELOCITY_TRANSFER)
                .addData("Transfer Velo (ticks/s)", transferMotor.getVelocity())
                .addData("Intake Velocity Control", VELOCITY_INTAKE)
                .addData("Intake Velo (ticks/s)", intakeMotor.getVelocity())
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
