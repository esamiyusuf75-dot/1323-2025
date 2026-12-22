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

public class IntakePivotSubsystem extends SubsystemBase{
    private final SparkMax algeaPivot = new SparkMax(CanIDS.IntakeAlgeaPivot, MotorType.kBrushless);
    private final SparkMax coralPivot = new SparkMax(CanIDS.IntakeCoralPivot, MotorType.kBrushless);

    private final RelativeEncoder algeaEncoder = algeaPivot.getEncoder();
    private final RelativeEncoder coralEncoder = algeaPivot.getEncoder();

    private final SparkClosedLoopController algeaPID = algeaPivot.getClosedLoopController();
    private final SparkClosedLoopController coralPID = coralPivot.getClosedLoopController();

    private double algeaDegPerRotation = 360.0/MeasureMents.AlgeaPivotGearRatio;
    private double coralDegPerRotation = 360.0/MeasureMents.CoralPivotGearRatio;

    private double algeaTargetDeg;
    private double coralTargetDeg;

    public IntakePivotSubsystem(){
        SparkMaxConfig algeaConfig = new SparkMaxConfig();

        algeaConfig.closedLoop.
        p(PID.P).
        i(PID.I).
        d(PID.D).
        outputRange(-1, 1);

        algeaConfig.closedLoop.feedForward.
        kV(FeedForward.kV).
        kA(FeedForward.kA).
        kS(FeedForward.kS).
        kG(FeedForward.kG);

        algeaConfig.softLimit.
        forwardSoftLimit(Limits.AlgeaIntakeMaxDeg).
        reverseSoftLimit(Limits.AlgeaIntakeMinDeg).
        forwardSoftLimitEnabled(true).
        reverseSoftLimitEnabled(true);

        algeaConfig.smartCurrentLimit(40);
        algeaConfig.idleMode(IdleMode.kBrake);

        algeaConfig.encoder.positionConversionFactor(algeaDegPerRotation).
        velocityConversionFactor(algeaDegPerRotation/60);

        algeaPivot.configure(algeaConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);



        SparkMaxConfig coralConfig = new SparkMaxConfig();

        coralConfig.closedLoop.
        p(PID.P).
        i(PID.I).
        d(PID.D).
        outputRange(-1, 1);

        coralConfig.closedLoop.feedForward.
        kV(FeedForward.kV).
        kA(FeedForward.kA).
        kS(FeedForward.kS).
        kG(FeedForward.kG);

        coralConfig.softLimit.
        forwardSoftLimit(Limits.CoralIntakeMaxDeg).
        reverseSoftLimit(Limits.CoralIntakeMinDeg).
        forwardSoftLimitEnabled(true).
        reverseSoftLimitEnabled(true);

        coralConfig.smartCurrentLimit(40);
        coralConfig.idleMode(IdleMode.kBrake);

        coralConfig.encoder.positionConversionFactor(coralDegPerRotation).
        velocityConversionFactor(coralDegPerRotation/60);


        coralPivot.configure(coralConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public double getAlgeaPivotPosition(){
        return algeaEncoder.getPosition();
    }

    public double getCoralPivotPosition(){
        return coralEncoder.getPosition();
    }

    public double getAlgeaPivotVelocity(){
        return algeaEncoder.getVelocity();
    }
    
    public double getCoralPivotVelocity(){
        return coralEncoder.getVelocity();
    }

    public void setAlgeaDeg(double deg){
        algeaTargetDeg = MathUtil.clamp(deg, Limits.AlgeaIntakeMinDeg, Limits.AlgeaIntakeMaxDeg);
        algeaPID.setSetpoint(algeaTargetDeg, ControlType.kPosition);
    }

    public void setCoralDeg(double deg){
        coralTargetDeg = MathUtil.clamp(deg, Limits.CoralIntakeMinDeg, Limits.CoralIntakeMaxDeg);
        coralPID.setSetpoint(coralTargetDeg, ControlType.kPosition);
    }

    public void goAlgeaIntake(){
        setAlgeaDeg(Setpoints.AlgeaIntakeDeg);
        setCoralDeg(Setpoints.CoralStowDeg);
    }

    public void goCoralIntake(){
        setCoralDeg(Setpoints.CoralIntakeDeg);
        setAlgeaDeg(Setpoints.AlgeaStowDeg);
    }

    public void goBothStow(){
        setAlgeaDeg(Setpoints.AlgeaStowDeg);
        setCoralDeg(Setpoints.CoralStowDeg);
    }

    public void stop(){
        algeaPivot.stopMotor();
        coralPivot.stopMotor();
    }

    public boolean isAlgeaRunning(){
        return Math.abs(getAlgeaPivotVelocity())>0.5;
    }

    public boolean isCoralRunning(){
        return Math.abs(getCoralPivotVelocity())>0.5;
    }

    @Override
    public void periodic(){
        SmartDashboard.putNumber("IntakePivot/algeaPivotPosition", getAlgeaPivotPosition());
        SmartDashboard.putNumber("IntakePivot/coralPivorPosition", getCoralPivotPosition());
        
        SmartDashboard.putNumber("IntakePivot/algeaTargetDeg", algeaTargetDeg);
        SmartDashboard.putNumber("IntakePivot/coralTargetDeg", coralTargetDeg);

        SmartDashboard.putBoolean("IntakePivot/isAlgeaPivotRunning", isAlgeaRunning());
        SmartDashboard.putBoolean("IntakePivot/isCoralPivotRunning", isCoralRunning());

    }
}
