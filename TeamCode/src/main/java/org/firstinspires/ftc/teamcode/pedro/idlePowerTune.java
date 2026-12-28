package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.teamcode.pedro.Constants.RobotConstants.AALaunchRPM;

import com.pedropathing.ivy.Scheduler;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.ArrayList;

@TeleOp(name="idlePowerTune")
public class idlePowerTune extends LinearOpMode {
    subsystemControl subsystemController = new subsystemControl();
    ElapsedTime elapsedTime = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    ElapsedTime trackerTime = new ElapsedTime(ElapsedTime.Resolution.MILLISECONDS);
    boolean upToSpeed = false;

    @Override
    public void runOpMode() throws InterruptedException {
        subsystemController.initializeSubsystems(this);
        telemetry.setMsTransmissionInterval(50);
        telemetry.addLine("<font color='#00FF00'><b>INTITIALIZED</b></font>");
        telemetry.update();
        Scheduler.reset();
        ArrayList<Double> timeGaps = new ArrayList<>(); //A list of time spans between over-speed events at the current idlePower
        ArrayList<Double> averages = new ArrayList<>(); //A list of average time gaps at different idlePowers
        double oldAverageGap = 0; //The average time gap at the previous idlePower
        double averageGap = 0; //The average time gap at the current idlePower
        boolean overSpeed = false;
        waitForStart();
        trackerTime.reset();
        elapsedTime.reset();
        while (opModeIsActive()) {
            //manual launcher control
            if (gamepad1.y){
                subsystemController.submitSubSysRequest(AALaunchRPM,Constants.feedPriorities.driver,1);
            } else  {
                subsystemController.submitSubSysRequest(0,Constants.feedPriorities.driver,1);
                // spinTo = launchControl.spinTo(0, launcher, 200);

                //spinTo.execute();
            }

            if(subsystemController.launchMotor2.getPower()==Constants.RobotConstants.idlePower && elapsedTime.time() > 100) {
                upToSpeed = true;
            }

            if(upToSpeed){
                if(subsystemController.launchMotor2.getPower()==1 && !overSpeed){
                    overSpeed = true;
                    timeGaps.add(trackerTime.time());
                    trackerTime.reset();

                    double sum = 0;
                    for (double t : timeGaps) sum += t;
                    averageGap = sum / timeGaps.toArray().length;
                }
            } if (subsystemController.launchMotor2.getPower()==0 || subsystemController.launchMotor2.getPower()==Constants.RobotConstants.idlePower){
                overSpeed = false;
            }

            if (gamepad1.dpadUpWasPressed()) {
                Constants.RobotConstants.idlePower += 0.005;
                averages.add(averageGap);
                oldAverageGap = averageGap;
                averageGap = 0;
                timeGaps.clear();
            } else if (gamepad1.dpadDownWasPressed()) {
                Constants.RobotConstants.idlePower -= 0.005;
                averages.add(averageGap);
                oldAverageGap = averageGap;
                averageGap = 0;
                timeGaps.clear();
            }

            telemetry.addData("averageGap", averageGap);
            telemetry.addData("Change of Averages", averageGap - oldAverageGap);
            telemetry.addData("Powers (1)", subsystemController.launchMotor.getPower());
            telemetry.addData("Powers (2)", subsystemController.launchMotor2.getPower());
            telemetry.addData("Target RPM", subsystemController.targetRPM);
            telemetry.addData("launcher #1 RPM", subsystemController.launchMotor.getVelocity()*(60.0/28.0));
            telemetry.addData("launcher #2 RPM", subsystemController.launchMotor2.getVelocity()*(60.0/28.0));
            telemetry.addData("idlePower", Constants.RobotConstants.idlePower);
            telemetry.update();

            subsystemController.updateAll();
        }
    }
}
