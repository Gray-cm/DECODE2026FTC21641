package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import android.util.Size;

import com.arcrobotics.ftclib.controller.PIDFController;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

public class Flywheel {
    private static final double kp = 0.255;
    private static final double ki = 0.18;
    private static final double kd = 0.25;
    private static final double kf = 0.10;
    public Flywheel(HardwareMap hardwareMap){
        shoot1 = hardwareMap.get(DcMotorEx.class, "Shoot1");
        DcMotorEx shoot2 = hardwareMap.get(DcMotorEx.class, "Shoot2");
        shoot1.setDirection(DcMotorEx.Direction.REVERSE);
        shoot2.setDirection(DcMotorEx.Direction.REVERSE);
        shoot1.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        shoot2.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

    }
    static PIDFController flywheel = new PIDFController(kp,ki,kd,kf);
    private static DcMotorEx shoot1;
/*
    public Flywheel(HardwareMap hardwareMap) {
        shoot1 = hardwareMap.get(DcMotorEx.class, "Shoot1");
        DcMotorEx shoot2 = hardwareMap.get(DcMotorEx.class, "Shoot2");
    }*/

    public static double Velocity(double input){
        return flywheel.calculate(getShotVelocity(), input);
    }
    public static double AutoShoot(double CamInput){
        return flywheel.calculate(getShotVelocity(), CamInput);
    }
    public static double getShotVelocity(){
        return shoot1.getVelocity() / 1500;
    }
}
