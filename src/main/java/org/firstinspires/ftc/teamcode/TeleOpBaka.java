package org.firstinspires.ftc.teamcode;
import android.util.Size;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

import java.util.List;
@TeleOp
public abstract class TeleOpBaka extends OpMode {
    private DcMotorEx fl;
    private DcMotorEx fr;
    private DcMotorEx br;
    private DcMotorEx bl;
    private DcMotorEx shoot2;
    private DcMotorEx shoot1;
    private DcMotorEx boot;

    VisionPortal myVisionPortal;
    AprilTagProcessor myAprilTagProcessor;

    /**
     * User-defined init method
     * <p>
     * This method will be called once, when the INIT button is pressed.
     */
    @Override
    public void init() {

        fl = hardwareMap.get(DcMotorEx.class, "forwardleft_motor");
        fr = hardwareMap.get(DcMotorEx.class, "forwardright_motor");
        br = hardwareMap.get(DcMotorEx.class, "backright_motor");
        bl = hardwareMap.get(DcMotorEx.class, "backleft_motor");
        DcMotor spinner = hardwareMap.get(DcMotor.class, "spinner");
        boot = hardwareMap.get(DcMotorEx.class, "boot");
        shoot1 = hardwareMap.get(DcMotorEx.class, "Shoot1");
        shoot2 = hardwareMap.get(DcMotorEx.class, "Shoot2");
        Drivetrain myDriver = new Drivetrain(hardwareMap);
        Flywheel myFly = new Flywheel(hardwareMap);
        intake myIntake = new intake(hardwareMap);
        DriveStateMachine myState;

        fl.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        bl.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        fr.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        br.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shoot1.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shoot2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        boot.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);


        myAprilTagProcessor = new AprilTagProcessor.Builder().build();
        myVisionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, "Webcam"))
                .setCameraResolution(new Size(640,480))
                .setStreamFormat(VisionPortal.StreamFormat.YUY2)
                .addProcessor(myAprilTagProcessor)
                .build();

        telemetry.addData("Heyo", "initialized");
    }

    /**
     * User-defined loop method
     * <p>
     * This method will be called repeatedly during the period between when
     * the play button is pressed and when the OpMode is stopped.
     */
    @Override
    public void loop() {
        Drivetrain.drive(gamepad1.left_stick_y,gamepad1.right_stick_x,gamepad1.left_stick_x);
        double shootPower = Flywheel.Velocity(gamepad1.right_trigger);
        shoot1.setVelocity(shootPower);
        shoot2.setVelocity(shootPower);
        intake.spinning(gamepad1.left_trigger, gamepad1.left_bumper);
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
                       Flywheel.AutoShoot(detection.ftcPose.y);
                   }
                }
            }
        }
        telemetry.addData("State: ", DriveStateMachine.update(gamepad1.left_stick_y,gamepad1.right_stick_x,gamepad1.left_stick_x));
    }
    public void stop(){
        fl.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        bl.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        fr.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        br.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shoot1.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        shoot2.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        boot.setMode(DcMotorEx.RunMode.STOP_AND_RESET_ENCODER);
        if(myVisionPortal !=null){
            myVisionPortal.close();
        }
    }
}
