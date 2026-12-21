package frc.robot.subsystems;

import com.revrobotics.PersistMode;
import com.revrobotics.RelativeEncoder;
import com.revrobotics.ResetMode;
import com.revrobotics.spark.SparkMax;
import com.revrobotics.spark.config.SparkMaxConfig;
import com.revrobotics.spark.config.SparkBaseConfig.IdleMode;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;

import frc.robot.Constants.CurrentLimits;
import frc.robot.Constants.MeasureMents;
import frc.robot.Constants.Setpoints;

public class EndEffectorSubsystem extends SubsystemBase{
    private final SparkMax frontRoller = new SparkMax(0, null);
    private final SparkMax verticalRoller = new SparkMax(0, null);

    private final RelativeEncoder frontEncoder = frontRoller.getEncoder();
    private final RelativeEncoder verticalEncoder = verticalRoller.getEncoder();

    private double verticalDegPerRotation = 360.0/MeasureMents.VerticalRollerGearRatio;

    public EndEffectorSubsystem(){
        SparkMaxConfig frontConfig = new SparkMaxConfig();

        frontConfig.idleMode(IdleMode.kCoast);
        frontConfig.smartCurrentLimit(CurrentLimits.RollerAmps);

        frontConfig.encoder.positionConversionFactor(360.0).velocityConversionFactor(360.0/60);

        SparkMaxConfig verticalConfig = new SparkMaxConfig();

        verticalConfig.inverted(true);
        verticalConfig.idleMode(IdleMode.kCoast);
        verticalConfig.smartCurrentLimit(CurrentLimits.RollerAmps);
        verticalConfig.encoder.positionConversionFactor(verticalDegPerRotation).velocityConversionFactor(verticalDegPerRotation/60);

        frontRoller.configure(frontConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
        verticalRoller.configure(verticalConfig, ResetMode.kResetSafeParameters, PersistMode.kPersistParameters);
    }

    public double getFrontVelocity(){
        return frontEncoder.getVelocity();
    }

    public double getVerticalVelocity(){
        return verticalEncoder.getVelocity();
    }

    public void setRollers(double front , double vertical){
        double clampedFront = MathUtil.clamp(front, -1, 1);
        double clampedVertical = MathUtil.clamp(vertical, -1, 1);

        frontRoller.set(clampedFront);
        verticalRoller.set(clampedVertical);
    }

    public void coralIntake(){
        setRollers(Setpoints.RollerCoralIntake, Setpoints.RollerCoralIntake);
    }

    public void coralOut(){
        setRollers(Setpoints.RollerCoralOuttake, Setpoints.RollerCoralOuttake);
    }

    public void algeaHold(){
        setRollers(Setpoints.RollerAlgaeHold, Setpoints.RollerAlgaeHold);
    }

    public void stop(){
        setRollers(0.0, 0.0);
    }

    public boolean hasGamePieceByCurrent(double thresholdAmps) {
        return frontRoller.getOutputCurrent() >= thresholdAmps;
    }

    public void periodic(){
        SmartDashboard.putNumber("endEffector/frontVelocity", getFrontVelocity());
        SmartDashboard.putNumber("endEffector/verticalVelocity", getVerticalVelocity());
    }
}
