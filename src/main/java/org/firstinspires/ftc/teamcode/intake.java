package org.firstinspires.ftc.teamcode;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;

public class intake {
    private static DcMotorEx spinner;
    private static DcMotorEx boot;
    public intake(HardwareMap hwMap){
        spinner = hwMap.get(DcMotorEx.class, "spinner");
        boot = hwMap.get(DcMotorEx.class, "boot");
        spinner.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        boot.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

    }
    public static void spinning(double button, boolean kick) {
        spinner.setPower(button);
        int bootTarget = 0;
        if (kick) {
            bootTarget = boot.getCurrentPosition() + 300;

        }
        boot.setTargetPosition(bootTarget);
        boot.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        boot.setVelocity(1000);

    }
}
