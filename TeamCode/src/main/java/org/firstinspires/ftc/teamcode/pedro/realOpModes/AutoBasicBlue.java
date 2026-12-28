package org.firstinspires.ftc.teamcode.pedro.realOpModes;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

@Autonomous(name = "AutoBasicBlue")
public class AutoBasicBlue extends AutoBasicRed{
    @Override
    public void runOpMode() throws InterruptedException {
        isRedSide = false;
        super.runOpMode();
    }
}
