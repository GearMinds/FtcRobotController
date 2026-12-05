package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.lib.DriveTrain;
import org.firstinspires.ftc.teamcode.lib.Robot;

@com.qualcomm.robotcore.eventloop.opmode.Autonomous(name="Autonomous", group="Robot")
public class Autonomous extends Robot {
    DriveTrain driveTrain;

    public void setup() throws InterruptedException {
        driveTrain = new DriveTrain(this);
    }

    @Override
    public void run() throws InterruptedException {
        driveTrain.strafeRightFor(6);
        driveTrain.forwardFor(12);
    }
}
