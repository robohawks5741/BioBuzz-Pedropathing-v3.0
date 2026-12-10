package org.firstinspires.ftc.teamcode.pedro.realOpModes;


import static org.firstinspires.ftc.teamcode.pedro.Constants.RobotConstants.launchRPM;
import static java.lang.Math.clamp;

import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.driverAssistControl;
import org.firstinspires.ftc.teamcode.pedro.subsystemControl;
@TeleOp(name = "#TeleRed")
public class TeleRed extends LinearOpMode {
    boolean isRedSide = true; // true if red side, false if blue side
    Follower follower;
    driverAssistControl autoController = new driverAssistControl();
    subsystemControl subsystemController = new subsystemControl();
    boolean tempOverride = false;
    boolean aimOnly = false;
    Command launchCycle = null;

    @Override
    public void runOpMode() throws InterruptedException {

        autoController.initializeAutoControl(this,isRedSide);

        subsystemController.initializeSubsystems(this);
        waitForStart();
        Scheduler.reset();
        while (opModeIsActive()) {
            //manual launcher control
            if (gamepad1.y) {
                subsystemController.submitSubSysRequest(launchRPM, Constants.feedPriorities.driver, 1);
            } else {
                subsystemController.submitSubSysRequest(0, Constants.feedPriorities.driver, 1);
            }

            //toggle auto using x and b buttons
            if (gamepad1.xWasPressed()) {
                autoController.toggleAuto(true);
            } else if (gamepad1.bWasPressed()) {
                autoController.toggleAuto(false);
            }

            //tempOverride is true if there is any input on any of the sticks
            //tempOverride is used when the driver overrides the auto pathing while in auto mode temporarily
            tempOverride = (Math.abs(gamepad1.left_stick_x) > 0.1 || Math.abs(gamepad1.left_stick_y) > 0.1 || Math.abs(gamepad1.right_stick_x) > 0.1);

            aimOnly = gamepad1.dpad_down;
            aimOnly = false;
            autoController.updateAuto(tempOverride, aimOnly);

            //manual launcher door control
            if (gamepad1.leftBumperWasPressed()) {
                subsystemController.submitSubSysRequest(subsystemController.launchDoorOpen, Constants.feedPriorities.driver, 2);
            } else if (gamepad1.rightBumperWasPressed()) {
                subsystemController.submitSubSysRequest(subsystemController.launchDoorClosed, Constants.feedPriorities.driver, 2);
            }

            //manual feed control
            subsystemController.submitSubSysRequest(clamp(gamepad1.right_trigger - gamepad1.left_trigger, -1, 1), Constants.feedPriorities.driver, 0);


            //toggles launch cycle
            if (gamepad1.aWasPressed()) {
                if (launchCycle != null && launchCycle.isScheduled()) {
                    launchCycle.cancel();
                } else {
                    launchCycle = subsystemController.launchCycle();
                    launchCycle.schedule();
                    autoController.clearFollow();
                    autoController.clearAuto();

                }
            }

            subsystemController.updateAll();

            telemetry.addData("tempOverride", tempOverride);
            telemetry.addData("auto l/r", autoController.getAutoLeft() + " " + autoController.getAutoRight());
            telemetry.addData("aimOnly", aimOnly);
            telemetry.addData("Pose", autoController.getFollower().pose());
            telemetry.addData("Target Pose", autoController.getTargetCell());
            telemetry.addData("Powers (1)", subsystemController.launchMotor.getPower());
            telemetry.addData("Powers (2)", subsystemController.launchMotor2.getPower());
            telemetry.addData("Target RPM", subsystemController.targetRPM);
            telemetry.addData("launcher #1 RPM", subsystemController.launchMotor.getVelocity()*(60.0/28.0));
            telemetry.addData("launcher #2 RPM", subsystemController.launchMotor2.getVelocity()*(60.0/28.0));
            telemetry.addData("launchCycle.isScheduled", subsystemController.launchCycle().isScheduled());
            telemetry.addData("launchDoorPosition", subsystemController.launchDoor.getPosition());
            telemetry.addData("intakePower", subsystemController.intakepow);
            telemetry.addData("feedRPM", subsystemController.feed.getVelocity() * (60.0 / Constants.RobotConstants.intakeTPR));
            telemetry.addData("pauseFeed", subsystemController.pauseFeed);
            telemetry.addData("cycleStarted", subsystemController.cycleStarted);
        }



    }
}
