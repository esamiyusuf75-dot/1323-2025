// Copyright (c) FIRST and other WPILib contributors.
// Open Source Software; you can modify and/or share it under the terms of
// the WPILib BSD license file in the root directory of this project.

package frc.robot;

import frc.robot.Constants.CanIDS;
import frc.robot.subsystems.ArcadeDriveSubsystem;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;

/**
 * This class is where the bulk of the robot should be declared. Since Command-based is a
 * "declarative" paradigm, very little robot logic should actually be handled in the {@link Robot}
 * periodic methods (other than the scheduler calls). Instead, the structure of the robot (including
 * subsystems, commands, and trigger mappings) should be declared here.
 */
public class RobotContainer {
    public final  ArcadeDriveSubsystem arcadeDriveSubsystem = new ArcadeDriveSubsystem();
  
    public final CommandXboxController controller = new CommandXboxController(CanIDS.ArcadeDriveController);
  
  public RobotContainer() {
    configureBindings(); 
  }
    
  private void configureBindings() {
    arcadeDriveSubsystem.setDefaultCommand(
        new RunCommand(
            () -> arcadeDriveSubsystem.arcadeDrive(
                -controller.getLeftY(),
                -controller.getRightX()
            ),
            arcadeDriveSubsystem
        )
    );
  }
}