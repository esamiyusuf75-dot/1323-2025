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
import frc.robot.Constants.Setpoints;
import frc.robot.Constants.ShoulderConstants;


public class ShoulderSubsystem extends SubsystemBase{
    private final SparkMax leader = new SparkMax(CanIDS.ShoulderLeader, MotorType.kBrushless);
    private final SparkMax follower = new SparkMax(CanIDS.ShoulderFollower, MotorType.kBrushless);

    private final RelativeEncoder leaderEncoder = leader.getEncoder();
    private final SparkClosedLoopController leaderPID = leader.getClosedLoopController();
    
    private double degPerRotataion = 360.0/MeasureMents.ShoulderGearRatio;

    private double targetAngle = ShoulderConstants.kminAngleDeg;

    private boolean isRunning;
    public ShoulderSubsystem(){
        SparkMaxConfig leaderConfig = new SparkMaxConfig();

        leaderConfig.closedLoop.
        p(0).
        i(0).
        d(0).
        outputRange(-1, 1);

        leaderConfig.closedLoop.feedForward.
        kV(FeedForward.ShoulderkV).
        kA(FeedForward.ShoulderkA).
        kG(FeedForward.ShoulderkG).
        kS(FeedForward.ShoulderkS);

        leaderConfig.encoder.positionConversionFactor(degPerRotataion).
        velocityConversionFactor(degPerRotataion/60);

        leaderConfig.inverted(true);
        leaderConfig.idleMode(IdleMode.kBrake);
        leaderConfig.smartCurrentLimit(CurrentLimits.ShoulderAmps);

        leader.configure(leaderConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);

        SparkMaxConfig followerConfig = new SparkMaxConfig();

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
        targetAngle = ShoulderConstants.kminAngleDeg;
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

    public boolean isRunning(){
        if(Math.abs(getVelocity())>0.5){
            isRunning = true;
        }else{
            isRunning = false;
        }
        return isRunning;
    }

    public void periodic(){
        SmartDashboard.putNumber("shoulder/angleDeg", getAngleDeg());
        SmartDashboard.putNumber("shoulder/velocity", getVelocity());
        SmartDashboard.putBoolean("shoulder/isRunning", isRunning());
    }
}