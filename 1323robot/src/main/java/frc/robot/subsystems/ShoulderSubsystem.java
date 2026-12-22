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
import frc.robot.Constants.CurrentLimits;
import frc.robot.Constants.FeedForward;
import frc.robot.Constants.Limits;
import frc.robot.Constants.MeasureMents;
import frc.robot.Constants.PID;
import frc.robot.Constants.Setpoints;


public class ShoulderSubsystem extends SubsystemBase{
    private final SparkMax leader = new SparkMax(CanIDS.ShoulderLeader, MotorType.kBrushless);
    private final SparkMax follower = new SparkMax(CanIDS.ShoulderFollower, MotorType.kBrushless);

    private final RelativeEncoder leaderEncoder = leader.getEncoder();
    private final SparkClosedLoopController leaderPID = leader.getClosedLoopController();
    
    private double degPerRotataion = 360.0/MeasureMents.ShoulderGearRatio;

    private double targetAngle = Limits.ShoulderMinDeg;

    public ShoulderSubsystem(){
        SparkMaxConfig leaderConfig = new SparkMaxConfig();

        leaderConfig.closedLoop.
        p(PID.P).
        i(PID.I).
        d(PID.D).
        outputRange(-1, 1);

        leaderConfig.closedLoop.feedForward.
        kV(FeedForward.kV).
        kA(FeedForward.kA).
        kG(FeedForward.kG).
        kS(FeedForward.kS);

        leaderConfig.softLimit.
        forwardSoftLimit(Limits.ShoulderMaxDeg).
        reverseSoftLimit(Limits.ShoulderMinDeg).
        forwardSoftLimitEnabled(true).
        reverseSoftLimitEnabled(true);

        leaderConfig.encoder.positionConversionFactor(degPerRotataion).
        velocityConversionFactor(degPerRotataion/60);

        leaderConfig.inverted(true);
        leaderConfig.idleMode(IdleMode.kBrake);
        leaderConfig.smartCurrentLimit(CurrentLimits.ShoulderAmps);

        leader.configure(leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        SparkMaxConfig followerConfig = new SparkMaxConfig();

        
        followerConfig.closedLoop.
        p(PID.P).
        i(PID.I).
        d(PID.D).
        outputRange(-1, 1);

        followerConfig.closedLoop.feedForward.
        kV(FeedForward.kV).
        kA(FeedForward.kA).
        kG(FeedForward.kG).
        kS(FeedForward.kS);

        followerConfig.softLimit.
        forwardSoftLimit(Limits.ShoulderMaxDeg).
        reverseSoftLimit(Limits.ShoulderMinDeg).
        forwardSoftLimitEnabled(true).
        reverseSoftLimitEnabled(true);

        followerConfig.idleMode(IdleMode.kBrake);
        followerConfig.smartCurrentLimit(40);
        followerConfig.follow(CanIDS.ShoulderLeader,false);

        follower.configure(followerConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        leader.set(0);
    }

    public double getAngleDeg(){
        return leaderEncoder.getPosition();
    }

    public double getVelocity(){
        return leaderEncoder.getVelocity();
    }

    public void resetToZero(){
        leaderEncoder.setPosition(0);
        targetAngle = Limits.ShoulderMinDeg;
    }

    public void setAngle(double angleDeg){
        targetAngle = MathUtil.clamp(angleDeg, Limits.ShoulderMinDeg, Limits.ShoulderMaxDeg);
        leaderPID.setSetpoint(targetAngle, ControlType.kPosition);
    }

    public void stow(){
        setAngle(Setpoints.ShoulderStowDeg);
    }

    public void goToIntake(){
        setAngle(Setpoints.ShoulderIntakeDeg);
    }    

    public void goToScore(){
        setAngle(Setpoints.ShoulderScoreDeg);
    }

    public void stop(){
        leader.stopMotor();
    }

    public boolean isRunning(){
        return Math.abs(getVelocity())>0.5;
    }

    @Override
    public void periodic(){
        SmartDashboard.putNumber("shoulder/angleDeg", getAngleDeg());
        SmartDashboard.putNumber("shoulder/velocity", getVelocity());

        SmartDashboard.putNumber("shoulder/targetAngle", targetAngle);

        SmartDashboard.putBoolean("shoulder/isRunning", isRunning());
    }
}
