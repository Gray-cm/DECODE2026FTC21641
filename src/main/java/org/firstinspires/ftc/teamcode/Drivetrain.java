package org.firstinspires.ftc.teamcode;
import com.arcrobotics.ftclib.controller.PIDFController;
import com.arcrobotics.ftclib.controller.wpilibcontroller.ProfiledPIDController;
import com.arcrobotics.ftclib.trajectory.TrapezoidProfile;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.teamcode.TrapezoidalMovement;
public class Drivetrain{
    private static final PIDFController flPIDF = new PIDFController(getKp(), getKi(), getKd(), getKf());
    /**
     *
     */
    private static final ThreadLocal<Double> Ki = new ThreadLocal<Double>() {
        @Override
        protected Double initialValue() {
            return 0.025;
        }
    };
    private static PIDFController frPIDF = new PIDFController(getKp(), getKi(), getKd(), getKf());
    private static PIDFController blPIDF = new PIDFController(getKp(), getKi(), getKd(), getKf());
    private static PIDFController brPIDF = new PIDFController(getKp(), getKi(), getKd(), getKf());
    private static double TICKS_PER_METER = 1500; //will need tuning
    private static DcMotorEx fl;
    private static DcMotorEx fr;
    private static DcMotorEx br;
    private static DcMotorEx bl;
    private static double Kp = 0.05;
    private static double Kd = 0.04;
    private static double Kf = 0;

    public Drivetrain(HardwareMap hwMap){
        fl = hwMap.get(DcMotorEx.class, "forwardleft_motor");
        fr = hwMap.get(DcMotorEx.class, "forwardright_motor");
        br = hwMap.get(DcMotorEx.class, "backright_motor");
        bl = hwMap.get(DcMotorEx.class, "backleft_motor");
        fl.setDirection(DcMotorEx.Direction.REVERSE);
        br.setDirection(DcMotorEx.Direction.REVERSE);
        fl.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        br.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        bl.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);
        fr.setMode(DcMotorEx.RunMode.RUN_USING_ENCODER);

    }
    public static void drive(double power, double strafe, double turn){
        double flTarget = power + strafe + turn;
        double frTarget = power - strafe - turn;
        double blTarget = power - strafe + turn;
        double brTarget = power + strafe - turn;
        fl.setPower(flPIDF.calculate(getFLVelocity(), flTarget));
        fr.setPower(frPIDF.calculate(getFRVelocity(), frTarget));
        bl.setPower(blPIDF.calculate(getBLVelocity(), blTarget));
        br.setPower(brPIDF.calculate(getBRVelocity(), brTarget));
    }
    public static void AutonomousTrap(double maxV, double maxA, double goalPos, double goalFv, double initPos, double initFv){
        TrapezoidProfile.Constraints constraints = new TrapezoidProfile.Constraints(maxV,maxA);
        TrapezoidProfile.State goal = new TrapezoidProfile.State(goalPos,goalFv);
        TrapezoidProfile.State init = new TrapezoidProfile.State(initPos,initFv);
        TrapezoidProfile profile = new TrapezoidProfile(constraints, goal, init);
        double kP = 0.05;
        double kI = 0.001;
        double kD = 0.025;
        ProfiledPIDController controller = new ProfiledPIDController(kP,kI,kD,constraints);;
        fl.setVelocity(controller.calculate(fl.getCurrentPosition(), goal));
        bl.setVelocity(controller.calculate(bl.getCurrentPosition(), goal));
        fr.setVelocity(controller.calculate(fr.getCurrentPosition(), goal));
        br.setVelocity(controller.calculate(br.getCurrentPosition(), goal));
    }
    public static void stopMotors(){
        fl.setPower(0);
        fr.setPower(0);
        bl.setPower(0);
        br.setPower(0);
    }
    public static double getFLVelocity(){
        double rawVelocity = fl.getVelocity();
        return rawVelocity / TICKS_PER_METER; //mps
    }
    public static double getFRVelocity(){
        double rawVelocity = fr.getVelocity();
        return rawVelocity / TICKS_PER_METER; //mps
    }
    public static double getBLVelocity(){
        double rawVelocity = bl.getVelocity();
        return rawVelocity / TICKS_PER_METER; //mps
    }
    public static double getBRVelocity(){
        double rawVelocity = br.getVelocity();
        return rawVelocity / TICKS_PER_METER; //mps
    }


    public static double getKp() {
        return Kp;
    }

    public void setKp(double kp) {
        Kp = kp;
    }

    public static double getKi() {
        assert Ki != null;
        return Ki.get();
    }

    public void setKi(double ki) {
        Ki.set(ki);
    }

    public static double getKd() {
        return Kd;
    }

    public void setKd(double kd) {
        Kd = kd;
    }

    public static double getKf() {
        return Kf;
    }

    public void setKf(double kf) {
        Kf = kf;
    }

    public PIDFController getBlPIDF() {
        return blPIDF;
    }

    public void setBlPIDF(PIDFController blPIDF) {
        this.blPIDF = blPIDF;
    }

    public PIDFController getBrPIDF() {
        return brPIDF;
    }

    public void setBrPIDF(PIDFController brPIDF) {
        this.brPIDF = brPIDF;
    }
}
