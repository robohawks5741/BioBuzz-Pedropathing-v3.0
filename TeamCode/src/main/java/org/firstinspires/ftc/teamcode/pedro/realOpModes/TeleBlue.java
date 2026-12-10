package org.firstinspires.ftc.teamcode.pedro.realOpModes;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

@TeleOp(name="#TeleBlue")
public class TeleBlue extends TeleRed{
    @Override
    public void runOpMode() throws InterruptedException {
        isRedSide = false;
        super.runOpMode();
    }
}
