package org.firstinspires.ftc.teamcode.pedro.realOpModes;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.autoConstants;
import org.firstinspires.ftc.teamcode.pedro.driverAssistControl;
import org.firstinspires.ftc.teamcode.pedro.subsystemControl;

@Autonomous(name = "#AutoBasicRed")
public class AutoBasicRed extends LinearOpMode {
    boolean isRedSide = true; // true if red side, false if blue side
    Follower follower;
    //driverAssistControl autoController = new driverAssistControl();
    subsystemControl subsystemController = new subsystemControl();
    autoConstants autoConstants = new autoConstants();
    boolean tempOverride = false;
    boolean aimOnly = false;

    Command launchCycle = null;



    @Override
    public void runOpMode() throws InterruptedException {
        follower = Constants.create(hardwareMap);
        telemetry.setMsTransmissionInterval(100);
        telemetry.addData("Status", "Initialized");
        telemetry.update();
        waitForStart();
        autoConstants.setAutoSide(isRedSide);


        follower.setPose(autoConstants.auto1Start);

       // autoController.initializeAutoControl(this,isRedSide);
        subsystemController.initializeSubsystems(this);
        Pose redRightCell = Constants.RobotConstants.redRightCell;
        Pose blueRightCell = Constants.RobotConstants.blueRightCell;

        Command runIntake = instant(() -> {
            subsystemController.submitSubSysRequest(1,Constants.feedPriorities.driver, 0);
        });
        Command updateTeleStart = instant(() -> {
                    if (isRedSide) {
                        Constants.RobotConstants.updatedRedStart = follower.pose();
                    } else {
                        Constants.RobotConstants.updatedBlueStart = follower.pose();
                    }
                }
        );
        Command leg1 =
                follow(follower,
                        line(autoConstants.auto1Start, isRedSide? Constants.RobotConstants.redRightCell : Constants.RobotConstants.blueRightCell)
                                .constant(autoConstants.auto1Start.heading()));

        Command auto = sequential(
                leg1,
                subsystemController.launchCycle(),
                parallel(follow(follower, curve(isRedSide? redRightCell: blueRightCell, autoConstants.path2Control1, autoConstants.path2Control2, autoConstants.path2).linear(autoConstants.auto1Start, autoConstants.path2)),
                        runIntake, updateTeleStart),
                updateTeleStart
        );
        Scheduler.schedule(auto);

        while (opModeIsActive()) {
            follower.update();
            subsystemController.updateAll();
        }
    }
}
