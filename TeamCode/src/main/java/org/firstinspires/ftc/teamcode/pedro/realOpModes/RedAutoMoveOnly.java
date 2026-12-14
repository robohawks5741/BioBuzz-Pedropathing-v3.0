package org.firstinspires.ftc.teamcode.pedro.realOpModes;

import static com.pedropathing.api.Paths.line;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.autoConstants;
import org.firstinspires.ftc.teamcode.pedro.subsystemControl;

public class RedAutoMoveOnly extends LinearOpMode {
    boolean isRedSide = true; // true if red side, false if blue side
    Follower follower;
    //driverAssistControl autoController = new driverAssistControl();
    subsystemControl subsystemController = new subsystemControl();
    autoConstants autoConstants = new autoConstants();
    boolean tempOverride = false;
    boolean aimOnly = false;

    Command launchCycle = null;
    public void runOpMode() throws InterruptedException {
        follower = Constants.create(hardwareMap);
        waitForStart();
        autoConstants.setAutoSide(isRedSide);


        follower.setPose(autoConstants.auto1Start);

        // autoController.initializeAutoControl(this,isRedSide);
        subsystemController.initializeSubsystems(this);
        Command auto = follow(follower, line(isRedSide? Constants.RobotConstants.redStart: Constants.RobotConstants.blueStart, autoConstants.path2).linear(isRedSide? Constants.RobotConstants.redStart.heading(): Constants.RobotConstants.blueStart.heading(), autoConstants.path2.heading()));
        Scheduler.schedule(auto);

    }
}
