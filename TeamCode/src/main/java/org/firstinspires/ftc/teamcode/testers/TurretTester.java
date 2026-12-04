package org.firstinspires.ftc.teamcode.testers;

import com.bylazar.configurables.annotations.Configurable;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.LockingMecanumDrive;
import org.firstinspires.ftc.teamcode.subsystems.Shooter;
import org.firstinspires.ftc.teamcode.util.GlobalTelemetry;
import org.firstinspires.ftc.teamcode.util.Logger;
import org.firstinspires.ftc.teamcode.util.Poses;

import java.util.List;

@Configurable
@TeleOp(name = "TurretTester", group = "TESTING")
public class TurretTester extends OpMode {

    private GlobalTelemetry tele;
    private Shooter.Turret turret;
    private List<LynxModule> hubs;
    private GamepadEx player1;
    private double position = 0.5;

    @Override
    public void init() {
        tele = new GlobalTelemetry(telemetry, false);
        tele.addLine("Initializing...")
                .update();

        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);

        turret = new Shooter.Turret(hardwareMap);

        player1 = new GamepadEx(gamepad1);

        tele.addLine("Ready")
                .update();
    }

    @Override
    public void loop() {
        for (LynxModule hub : hubs) hub.clearBulkCache();

        player1.readButtons();

        if (player1.wasJustPressed(GamepadKeys.Button.DPAD_UP)) position += 0.01;
        if (player1.wasJustPressed(GamepadKeys.Button.DPAD_DOWN)) position -= 0.01;
        if (player1.wasJustPressed(GamepadKeys.Button.DPAD_RIGHT)) position += 0.1;
        if (player1.wasJustPressed(GamepadKeys.Button.DPAD_LEFT)) position -= 0.1;
        position = Range.clip(position, Shooter.Turret.MIN_POSITION, Shooter.Turret.MAX_POSITION);

        if (gamepad1.triangle) turret.setAngle(0);
        else turret.setPosition(position);

        tele.addData("Current Position", position)
                .addData("Calculated Angle", turret.getAngle())
                .showLoopTime()
                .update();
    }
}
