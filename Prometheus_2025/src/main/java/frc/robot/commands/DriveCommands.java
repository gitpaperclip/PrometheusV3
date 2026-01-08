package frc.robot.commands;

import java.util.function.Supplier;

import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.util.FlippingUtil;

import dev.doglog.DogLog;
import edu.wpi.first.math.controller.PIDController;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.Commands;
import frc.robot.Constants;
import frc.robot.FieldConstants;
import frc.robot.Constants.AlignmentConstraints;
import frc.robot.Constants.kAutoAlign;
import frc.robot.subsystems.CommandSwerveDrivetrain;
import frc.robot.util.UtilityFunctions;
import frc.robot.util.ProfiledController;

public class DriveCommands {

    private DriveCommands() {}

    private static boolean aligned = false;

    public static boolean isAligned() {
        return aligned;
      }
    
      /**
       * A simple drive-to-point controller featuring friction compensation at high speeds.
       * @param drive The drivetrain instance.
       * @param target The target pose to drive to.
       * @param maxVelo The maximum velocity to use.
       * @param maxAccel The maximum acceleration to use.
       * 
       */
    @SuppressWarnings("resource")
    public static Command alignToPoint(CommandSwerveDrivetrain drive, Supplier<Pose2d> target, Supplier<LinearVelocity> maxVelo, Supplier<LinearAcceleration> maxAccel) {
        ProfiledController translationController =
            new ProfiledController(
                kAutoAlign.ALIGN_PID,
                maxVelo.get().in(Units.MetersPerSecond),
                maxAccel.get().in(Units.MetersPerSecondPerSecond)
            );

        PIDController angleController =
            new PIDController(
                5.0, // tune later? idk. initial was 7 0 0.4
                0.0,
                0.1
            );
        angleController.enableContinuousInput(-Math.PI, Math.PI);

        return Commands.sequence(
            Commands.runOnce(() -> {
                // Reset speeds of the controller
                aligned = false;

                ChassisSpeeds speeds = ChassisSpeeds.fromRobotRelativeSpeeds(drive.getState().Speeds, drive.getState().Pose.getRotation());

                translationController.reset(-Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond));
                angleController.reset();
            }),
            Commands.run(() -> {
                // Update the contraints of the controller
                translationController.setContraints(maxVelo.get().in(Units.MetersPerSecond), maxAccel.get().in(Units.MetersPerSecondPerSecond));
                
                Pose2d robotPose = drive.getState().Pose;
                Pose2d targetPose = target.get();
                
                // Calculate linear distances from target.
                double xDiff = targetPose.getX() - robotPose.getX();
                double yDiff = targetPose.getY() - robotPose.getY();

                // compute a vector that describes our distance from the target.
                double totalDiff = Math.hypot(xDiff, yDiff);
                
               /*
                * Friction compensation: If we run an alignment command like 3 inches from the target, 
                // the potential for "stiction" to prevent movement is high. To help overcome this, we add a friction
                // constant, to mitigate the low output of the PID controller while maintaining precision when close to the 
                // final target. This functions as a "fudge factor" to avoid overtuning the PID controller for a specific usecase.
                */

                double frictionConstant = 0.0;
                if (totalDiff >= Units.Meters.convertFrom(0.5, Units.Inches)) {
                    frictionConstant = kAutoAlign.FRICTION_COEFFICIENT * maxVelo.get().in(Units.MetersPerSecond);
                }
                
                // PID + friction: calculated using the vector to our target position.
                double pidOutput = translationController.calculate(totalDiff, 0.0);

                // regardless of the direction of PID output (negative or positive), our friction compensation will be applied properly.
                double speed = Math.signum(pidOutput) * (Math.abs(pidOutput) + frictionConstant);
                                
                // clamp to maximum velocity (at high distances, PID output will exceed maximum theoretical velocity)
                speed = Math.min(speed, maxVelo.get().in(Units.MetersPerSecond));
                
                // calculate the speed to rotate to the target angle.
                double omega =
                angleController.calculate(
                    robotPose.getRotation().getRadians(), targetPose.getRotation().getRadians());
                                            
                // We multiply our total speed by the unit vector components of our differences to the target to get valid x and y speeds.
                double speedX = speed * (xDiff / Math.max(totalDiff, 1e-6)); // avoid divByZero
                double speedY = speed * (yDiff / Math.max(totalDiff, 1e-6)); // avoid divByZero
                
                // produces a robot-relative output from our field relative speeds.(Our distances, angles are given in field coordinate frame)
                drive.driveSpeeds(ChassisSpeeds.fromFieldRelativeSpeeds(speedX, speedY, omega, drive.getState().Pose.getRotation()));

               DogLog.log("AutoAlign/Target", targetPose); 
               DogLog.log("AutoAlign/SpeedOutput", speed);
               DogLog.log("AutoAlign/OmegaOutput", omega);
               DogLog.log("AutoAlign/MaxVelo [m per s]", translationController.getMaxVelocity());
               DogLog.log("AutoAlign/MaxAccel [m per s^2]", translationController.getMaxAcceleration());
            }, drive)
        ).until(() -> {
            Pose2d robotPose = drive.getState().Pose;
            Pose2d targetPose = target.get();
            Angle difference = UtilityFunctions.rotationDifference(targetPose.getRotation(), robotPose.getRotation());
            Distance distance = Units.Meters.of(Math.hypot(robotPose.getX() - targetPose.getX(), robotPose.getY() - targetPose.getY()));
            ChassisSpeeds speeds = drive.getState().Speeds;
            LinearVelocity robotSpeed = Units.MetersPerSecond.of(Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond));

            DogLog.log("AutoAlign/Distance To Alignment [cm]", distance.in(Units.Centimeters)); // DogLog it
            DogLog.log("AutoAlign/Angle To Alignment [degrees]", difference.in(Units.Degrees));
            DogLog.log("AutoAlign/Velocity [m per s]", robotSpeed.in(Units.MetersPerSecond));
        
            if (DriverStation.isAutonomous())
                return
                    distance.lte(kAutoAlign.TRANSLATION_TOLERANCE) &&
                    difference.lte(kAutoAlign.ROTATION_TOLERANCE) &&
                    robotSpeed.lte(kAutoAlign.VELOCITY_TOLERANCE);
            else
                return
                    distance.lte(kAutoAlign.TRANSLATION_TOLERANCE) &&
                    difference.lte(kAutoAlign.ROTATION_TOLERANCE) &&
                    robotSpeed.lte(kAutoAlign.AUTO_VELOCITY_TOLERANCE);
        }
    ).andThen(
        Commands.runOnce(() -> {
            drive.stop();
            aligned = true;
        }, drive)
    );
    }

    public static Command alignToPoseAtDistance(AlignmentConstraints.ScoringSide side, CommandSwerveDrivetrain drive, double distanceFromPoseMeters) {
        int closestTag = FieldConstants.getClosestTagId(drive.getState().Pose);
        Pose2d targetPose2d = FieldConstants.getDesiredPointToDrive(closestTag, AlignmentConstraints.ScoringSide.LEFT, distanceFromPoseMeters);

        if (DriverStation.isAutonomous()) {
            return 
            alignToPoint(
                drive, 
                () -> targetPose2d, 
                () -> Constants.kAutoAlign.AUTO_VELOCITY_TOLERANCE, 
                () -> Constants.kAutoAlign.MAX_AUTO_ALIGN_ACCELERATION_FAST);
        } else {
            return 
            alignToPoint(
                drive, 
                () -> targetPose2d, 
                () -> Constants.kAutoAlign.VELOCITY_TOLERANCE, 
                () -> Constants.kAutoAlign.MAX_AUTO_ALIGN_ACCELERATION_FAST);       
        }
    }
}
