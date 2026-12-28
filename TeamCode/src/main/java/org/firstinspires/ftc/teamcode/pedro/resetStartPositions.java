package org.firstinspires.ftc.teamcode.pedro;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name = "RESET_START_POSITIONS")
public class resetStartPositions extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        waitForStart();
        Constants.RobotConstants.updatedRedStart = Constants.RobotConstants.redStart;
        Constants.RobotConstants.updatedBlueStart = Constants.RobotConstants.blueStart;
    }
}
