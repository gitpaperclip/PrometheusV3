// Copyright 2021-2025 FRC 6328
// http://github.com/Mechanical-Advantage
//
// This program is free software; you can redistribute it and/or
// modify it under the terms of the GNU General Public License
// version 3 as published by the Free Software Foundation or
// available in the root directory of this project.
//
// This program is distributed in the hope that it will be useful,
// but WITHOUT ANY WARRANTY; without even the implied warranty of
// MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE. See the
// GNU General Public License for more details.

package frc.robot;

import java.util.List;
import java.util.Map;

import com.pathplanner.lib.config.PIDConstants;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.units.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Distance;
import edu.wpi.first.units.measure.LinearAcceleration;
import edu.wpi.first.units.measure.LinearVelocity;
import edu.wpi.first.wpilibj.RobotBase;

/**
 * This class defines the runtime mode used by AdvantageKit. The mode is always "real" when running
 * on a roboRIO. Change the value of "simMode" to switch between "sim" (physics sim) and "replay"
 * (log replay from a file).
 */
public final class Constants {
  public static final Mode simMode = Mode.SIM;
  public static final Mode currentMode = RobotBase.isReal() ? Mode.REAL : simMode;

  public static enum Mode {
    /** Running on a real robot. */
    REAL,

    /** Running a physics simulator. */
    SIM,

    /** Replaying from a log file. */
    REPLAY
  }

  public static final Map<Pose2d, Integer> blueAlliancePoseToTagIDsMap = Map.of(
                FieldConstants.getTagPose(21).toPose2d(), 21,
                FieldConstants.getTagPose(20).toPose2d(), 20,
                FieldConstants.getTagPose(19).toPose2d(), 19,
                FieldConstants.getTagPose(18).toPose2d(), 18,
                FieldConstants.getTagPose(17).toPose2d(), 17,
                FieldConstants.getTagPose(22).toPose2d(), 22);

  public static final Map<Pose2d, Integer> redAlliancePoseToTagIDsMap = Map.of(
                FieldConstants.getTagPose(6).toPose2d(), 6,
                FieldConstants.getTagPose(7).toPose2d(), 7,
                FieldConstants.getTagPose(8).toPose2d(), 8,
                FieldConstants.getTagPose(9).toPose2d(), 9,
                FieldConstants.getTagPose(10).toPose2d(), 10,
                FieldConstants.getTagPose(11).toPose2d(), 11);

    public static final class AlignmentConstraints {

        public static final double X_OFFSET_FROM_TAG_FOR_SCORING_INCHES = 22.0;
        public static final double Y_OFFSET_FROM_TAG_FOR_SCORING_ON_REEF_INCHES = 6.5;

        public enum ScoringSide {
            RIGHT,
            LEFT
        }
   }

  public static final class kAutoAlign {
    public static final PIDConstants TRANSLATION_PID = new PIDConstants(5.0, 0.0, 0.0);
    public static final PIDConstants ROTATION_PID    = new PIDConstants(5.0, 0.0, 0.0);
    public static final PIDConstants ALIGN_PID = new PIDConstants(3.0, 0.0, 0.1);

    public static final LinearVelocity     MAX_AUTO_ALIGN_VELOCITY_SLOW     = Units.MetersPerSecond         .of(2.00);
    public static final LinearVelocity     MAX_AUTO_ALIGN_VELOCITY_FAST     = Units.MetersPerSecond         .of(2.75);
    public static final LinearAcceleration MAX_AUTO_ALIGN_ACCELERATION_SLOW = Units.MetersPerSecondPerSecond.of(8.00);
    public static final LinearAcceleration MAX_AUTO_ALIGN_ACCELERATION_FAST = Units.MetersPerSecondPerSecond.of(16.0);

    /* ------------ WHO'S IN THE HOUSE?? ------------- */
    public static final Distance TRANSLATION_TOLERANCE = Units.Centimeters.of(2.00);
    public static final Angle    ROTATION_TOLERANCE = Units.Degrees.of(1.25);
    public static final LinearVelocity VELOCITY_TOLERANCE = Units.MetersPerSecond.of(0.18);
    public static final LinearVelocity AUTO_VELOCITY_TOLERANCE = Units.MetersPerSecond.of(0.15);

    public static final int  TIME_ADJUSTMENT_TIMEOUT = 10;
    public static final double FRICTION_COEFFICIENT = 0.02;

    }

    public static final class Limelight {
      public static final String[] limelightNames = {"LL_ONE", "LL_TWO"};
    }
}
