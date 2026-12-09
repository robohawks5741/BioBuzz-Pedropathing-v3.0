package org.firstinspires.ftc.teamcode.pedro.realOpModes;


import static org.firstinspires.ftc.teamcode.pedro.Constants.RobotConstants.launchRPM;
import static java.lang.Math.clamp;

import com.pedropathing.follower.Follower;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.autoControl;
import org.firstinspires.ftc.teamcode.pedro.subsystemControl;
@TeleOp(name = "TeleRed")
public class TeleRed extends LinearOpMode {
    boolean isRedSide = true; // true if red side, false if blue side
    Follower follower;
    autoControl autoController = new autoControl();
    subsystemControl subsystemController = new subsystemControl();
    boolean tempOverride = false;
    boolean aimOnly = false;

    @Override
    public void runOpMode() throws InterruptedException {

        autoController.initializeAutoControl(this,isRedSide);

        subsystemController.initializeSubsystems(this);
        waitForStart();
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
            tempOverride = (gamepad1.left_stick_x != 0 || gamepad1.left_stick_y != 0 || gamepad1.right_stick_x != 0 || gamepad1.right_bumper);

            aimOnly = gamepad1.right_bumper;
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
                if (!subsystemController.launchCycle().isScheduled()) {
                    subsystemController.launchCycle().schedule();
                } else {
                    subsystemController.launchCycle().cancel();
                }
            }

            subsystemController.updateAll();
        }



    }
}
