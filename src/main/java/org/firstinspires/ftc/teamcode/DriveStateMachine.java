package org.firstinspires.ftc.teamcode;

public class DriveStateMachine {
    static Drivetrain myDrive;
    public enum State{
        IDLE,
        DRIVING,
        TURNING,
        STRAFING
    }

    public static State update(double driveInput, double strafeInput, double turnInput){
        State currentState = State.IDLE;
        if(Math.abs(strafeInput) > 0.05){
            currentState = State.STRAFING;
        }
        else if(Math.abs(turnInput) > 0.05){
            currentState = State.TURNING;
        }
        else if(Math.abs(driveInput) > 0.05){
            currentState = State.DRIVING;
        }
        else{
            currentState = State.IDLE;
        }
        switch(currentState){
            case IDLE:
                Drivetrain.stopMotors();
                if(strafeInput > 0){
                    currentState = State.STRAFING;
                }
                break;
            case STRAFING:
                Drivetrain.drive(0.005,strafeInput,0.005);
                if(strafeInput == 0 && turnInput > 0){
                    currentState = State.TURNING;
                }
                break;
            case TURNING:
                Drivetrain.drive(0,0,turnInput);
                if(strafeInput == 0 && turnInput == 0 && driveInput > 0){
                    currentState = State.DRIVING;
                }
                break;
            case DRIVING:
                Drivetrain.drive(driveInput,0,0);
                if(strafeInput == 0 && turnInput == 0 && driveInput == 0){
                    currentState = State.IDLE;
                }
                break;
        }
        return currentState;
    }
}
