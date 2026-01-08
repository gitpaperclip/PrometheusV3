package frc.robot;

import java.util.List;

import edu.wpi.first.apriltag.AprilTagFieldLayout;
import edu.wpi.first.apriltag.AprilTagFields;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;

@SuppressWarnings("UnusedVariable")
public class FieldConstants {
    public static final AprilTagFieldLayout FIELD_LAYOUT;

    static {
        FIELD_LAYOUT = AprilTagFieldLayout.loadField(AprilTagFields.k2025ReefscapeWelded);
        FIELD_LAYOUT.setOrigin(AprilTagFieldLayout.OriginPosition.kBlueAllianceWallRightSide); // This could have adverse effects.
    }

    public static final double FIELD_HEIGHT = 8.0518;
    public static final double FIELD_LENGTH = 17.548249;

    // April tag IDs
    public static final int RED_LEFT_CORAL_STATION = 1;
    public static final int RED_RIGHT_CORAL_STATION = 2;
    public static final int RED_PROCESSOR = 3;
    public static final int RED_RIGHT_NET = 4;
    public static final int RED_LEFT_NET = 5;
    public static final int RED_REEF_LEFT_DRIVER_STATION = 6;
    public static final int RED_REEF_CENTER_DRIVER_STATION = 7;
    public static final int RED_REEF_RIGHT_DRIVER_STATION = 8;
    public static final int RED_REEF_RIGHT_BARGE = 9;
    public static final int RED_REEF_CENTER_BARGE = 10;
    public static final int RED_REEF_LEFT_BARGE = 11;
    public static final int BLUE_RIGHT_CORAL_STATION = 12;
    public static final int BLUE_LEFT_CORAL_STATION = 13;
    public static final int BLUE_LEFT_BARGE = 14;
    public static final int BLUE_RIGHT_BARGE = 15;
    public static final int BLUE_PROCESSOR = 16;
    public static final int BLUE_REEF_RIGHT_DRIVER_STATION = 17;
    public static final int BLUE_REEF_CENTER_DRIVER_STATION = 18;
    public static final int BLUE_REEF_LEFT_DRIVER_STATION = 19;
    public static final int BLUE_REEF_RIGHT_BARGE = 20;
    public static final int BLUE_REEF_CENTER_BARGE = 21;
    public static final int BLUE_REEF_LEFT_BARGE = 22;


    // a method to extract a tag pose from the AprilTagField layout based on an ID
    public static Pose3d getTagPose(int id) {
    if (id < RED_LEFT_CORAL_STATION || id > BLUE_REEF_LEFT_BARGE) {
        throw new IllegalArgumentException("id must be between 1 and 22");
    }
    return FIELD_LAYOUT.getTagPose(id).orElseThrow(() -> {
        final String message = String.format("getTagPose called for unexpected tag %d", id);
        return new RuntimeException(message);
    });
    }


    // a method to calculate the closest tag ID based on the current robot pose
    public static int getClosestTagId(Pose2d currentRobotPose) {
    List<Pose2d> possiblePoses = List.of();
    int correctTagID = 0;

    if (FieldConstants.isBlueAlliance()) {
        possiblePoses = Constants.blueAlliancePoseToTagIDsMap.keySet().stream()
                .toList();
        correctTagID = Constants.blueAlliancePoseToTagIDsMap.get(currentRobotPose.nearest(possiblePoses));

    } else {
        possiblePoses = Constants.redAlliancePoseToTagIDsMap.keySet().stream()
                .toList();
        correctTagID = Constants.redAlliancePoseToTagIDsMap.get(currentRobotPose.nearest(possiblePoses));
    }

    return correctTagID;
    }

    // a method to check if we are on the Blue Alliance
    public static boolean isBlueAlliance() {
        return DriverStation.getAlliance().orElse(DriverStation.Alliance.Blue) == DriverStation.Alliance.Blue;
    }

    // A method to get the closest pose ID to drive to that we can score on.
    public static Pose2d getDesiredPointToDrive(
        int tagID,
        Constants.AlignmentConstraints.ScoringSide scoringSide,
        double distanceFromFinalScoringPose) {

    if (tagID >= 1 && tagID <= 22) {
        Pose2d tagPose = FieldConstants.FIELD_LAYOUT.getTagPose(tagID).get().toPose2d();
        double xOffset = Units.inchesToMeters(Constants.AlignmentConstraints.X_OFFSET_FROM_TAG_FOR_SCORING_INCHES
                + Units.metersToInches(distanceFromFinalScoringPose));

        double yOffset = -Units.inchesToMeters(
                Constants.AlignmentConstraints.Y_OFFSET_FROM_TAG_FOR_SCORING_ON_REEF_INCHES);
        if (scoringSide == Constants.AlignmentConstraints.ScoringSide.RIGHT) {
            yOffset *= -1;
        }
        Translation2d offsetFromTag = new Translation2d(xOffset, yOffset);

        var transformedPose =
                tagPose.plus(new Transform2d(offsetFromTag.getX(), offsetFromTag.getY(), Rotation2d.kZero));



        return transformedPose;
    } else {
        return Pose2d.kZero;
        }
    }
}   