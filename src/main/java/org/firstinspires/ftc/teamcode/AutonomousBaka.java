package org.firstinspires.ftc.teamcode;

import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@Autonomous
public abstract class AutonomousBaka extends OpMode {
    VisionPortal myVisionPortal;
    AprilTagProcessor myAprilTagProcessor;
    @Override
    public void init() {
        DcMotorEx fl = hardwareMap.get(DcMotorEx.class, "forwardleft_motor");
        DcMotorEx fr = hardwareMap.get(DcMotorEx.class, "forwardright_motor");
        DcMotorEx br = hardwareMap.get(DcMotorEx.class, "backright_motor");
        DcMotorEx bl = hardwareMap.get(DcMotorEx.class, "backleft_motor");
        DcMotor spinner = hardwareMap.get(DcMotor.class, "spinner");
        DcMotorEx boot = hardwareMap.get(DcMotorEx.class, "boot");
        DcMotorEx shoot1 = hardwareMap.get(DcMotorEx.class, "Shoot1");
        DcMotorEx shoot2 = hardwareMap.get(DcMotorEx.class, "Shoot2");
        Drivetrain myDrive = new Drivetrain(hardwareMap);
        Flywheel myFly = new Flywheel(hardwareMap);
        intake myIntake = new intake(hardwareMap);
        DriveStateMachine myState;
        ElapsedTime time;

        fl.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        bl.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        fr.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        br.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shoot1.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shoot2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        boot.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);


        AprilTagProcessor myAprilTagProcessor = new AprilTagProcessor.Builder().build();
        myVisionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam"))
                .setCameraResolution(new Size(640,480))
                .setStreamFormat(VisionPortal.StreamFormat.YUY2)
                .addProcessor(myAprilTagProcessor)
                .build();

        telemetry.addData("Heyo", "initialized");
    }
    public void loop(){
        //Drivetrain.AutonomousTrap(5,10,10,0,0,0);
        Drivetrain.drive(10, 0,0);
        Drivetrain.stopMotors();
        Drivetrain.drive(0,5,0);
        AprilTagDetection myDetection = null;
        int myAprilTagIdCode = 20;
        List<AprilTagDetection> myDetections;
        myDetections = myAprilTagProcessor.getDetections();
        if(myDetections != null){
            for(AprilTagDetection detection : myDetections){
                telemetry.addData("ID seen", detection.id);
                if(detection.metadata != null){
                    myAprilTagIdCode = detection.id;
                    if(myAprilTagIdCode == 20 || myAprilTagIdCode == 23){
                        intake.spinning(1,true);
                        Flywheel.AutoShoot(detection.ftcPose.y);
                    }
                    else{
                        intake.spinning(0,false);
                    }
                }
            }
        }
        telemetry.addData("State: ", DriveStateMachine::new);
    }
    public void stop(){
        if(myVisionPortal !=null){
            myVisionPortal.close();
        }
    }
}
