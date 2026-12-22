package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkClosedLoopController;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.SparkBase.ControlType;
import com.revrobotics.spark.SparkLowLevel.MotorType;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.CanIDS;
import frc.robot.Constants.FeedForward;
import frc.robot.Constants.Limits;
import frc.robot.Constants.MeasureMents;
import frc.robot.Constants.PID;
import frc.robot.Constants.Setpoints;

public class IntakeRollersSubsystem extends SubsystemBase{
    private final SparkMax algeaRoller = new SparkMax(CanIDS.IntakeAlgeaRoller, MotorType.kBrushless);
    private final SparkMax coralRoller = new SparkMax(CanIDS.IntakeCoralRoller, MotorType.kBrushless);

    private final RelativeEncoder algeaEncoder = algeaRoller.getEncoder();
    private final RelativeEncoder coralEncoder = algeaRoller.getEncoder();

    private final SparkClosedLoopController algeaPID = algeaRoller.getClosedLoopController();
    private final SparkClosedLoopController coralPID = coralRoller.getClosedLoopController();

    private double algeaDegPerRotation = 360.0/MeasureMents.AlgeaRollerGearRatio;
    private double coralDegPerRotation = 360.0/MeasureMents.CoralRollerGearRatio;

    private double algeaTargetSpeed;
    private double coralTargetSpeed;

    public IntakeRollersSubsystem(){
        SparkMaxConfig algeaConfig = new SparkMaxConfig();

        algeaConfig.closedLoop.
        p(PID.P).
        i(PID.I).
        d(PID.D).
        outputRange(-1, 1);

        algeaConfig.closedLoop.feedForward.
        kA(FeedForward.kA).
        kV(FeedForward.kV).
        kS(FeedForward.kS).
        kG(FeedForward.kG);

        algeaConfig.smartCurrentLimit(40);
        algeaConfig.idleMode(IdleMode.kCoast);

        algeaConfig.encoder.positionConversionFactor(algeaDegPerRotation).velocityConversionFactor(algeaDegPerRotation/60);

        algeaRoller.configure(algeaConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        SparkMaxConfig coralConfig = new SparkMaxConfig();

        coralConfig.closedLoop.
        p(PID.P).
        i(PID.I).
        d(PID.D).
        outputRange(-1, 1);

        coralConfig.closedLoop.feedForward.
        kA(FeedForward.kA).
        kV(FeedForward.kV).
        kS(FeedForward.kS).
        kG(FeedForward.kG);

        coralConfig.smartCurrentLimit(40);
        coralConfig.idleMode(IdleMode.kCoast);

        coralConfig.encoder.positionConversionFactor(coralDegPerRotation).velocityConversionFactor(coralDegPerRotation/60);

        coralRoller.configure(coralConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public double getAlgeaRollerVelocity(){
        return algeaEncoder.getVelocity();
    }

    public double getCoralRollerVelocity(){
        return coralEncoder.getVelocity();
    }    

    public void setAlgeaRoller(double speed){
        algeaTargetSpeed = MathUtil.clamp(speed, Limits.AlgeaRollerMin, Limits.AlgeaRollerMax);
        algeaPID.setSetpoint(algeaTargetSpeed, ControlType.kVelocity);
    }

    public void setCoralRoller(double speed){
        coralTargetSpeed = MathUtil.clamp(speed, Limits.CoralRollerMin, Limits.CoralRollerMax);
        coralPID.setSetpoint(coralTargetSpeed, ControlType.kVelocity);
    }

    public void algeaIntake(){
        setAlgeaRoller(Setpoints.AlgeaRollerIntake);
    }

    public void algeaOuttake(){
        setAlgeaRoller(Setpoints.AlgeaRollerOuttake);
    }

    public void algeaHold(){
        setAlgeaRoller(Setpoints.AlgeaRollerHold);
    }

    public void coralIntake(){
        setCoralRoller(Setpoints.CoralRollerIntake);
    }

    public void coralOuttake(){
        setCoralRoller(Setpoints.CoralRollerOuttake);
    }

    public void coralHold(){
        setCoralRoller(Setpoints.CoralRollerHold);
    }

    public void stop(){
        algeaRoller.stopMotor();
        coralRoller.stopMotor();
    }

    public boolean isAlgeaRollerRunning(){
        return Math.abs(getAlgeaRollerVelocity())>0.5;
    }

    public boolean isCoralRollerRunning(){
        return Math.abs(getCoralRollerVelocity())>0.5;
    }

    public boolean algeaRollerHasGamePieceByCurrent(double thresholdAmps) {
        return algeaRoller.getOutputCurrent() >= thresholdAmps;
    }

    public boolean coralRollerHasGamePieceByCurrent(Double thresholdAmps) {
        return coralRoller.getOutputCurrent() >= thresholdAmps;
    }

    @Override
    public void periodic(){
        SmartDashboard.putNumber("IntakeRollers/algeaRollerVelocity", getAlgeaRollerVelocity());
        SmartDashboard.putNumber("IntakeRollers/coralRollerVelocity", getCoralRollerVelocity());

        SmartDashboard.putNumber("IntakeRollers/algeaTargetSpeed",algeaTargetSpeed);
        SmartDashboard.putNumber("IntakeRollers/coralTargetSpeed",coralTargetSpeed);

        SmartDashboard.putBoolean("IntakeRollers/isAlgeaRollerRunning", isAlgeaRollerRunning());
        SmartDashboard.putBoolean("IntakeRollers/isCoralRollerRunning", isCoralRollerRunning());

        SmartDashboard.putBoolean("IntakeRollers/algeaRollerHasGamePieceByCurrent", algeaRollerHasGamePieceByCurrent(20.0));
        SmartDashboard.putBoolean("IntakeRollers/coralRollerHasGamePieceByCurrent", coralRollerHasGamePieceByCurrent(20.0));
    }
}
