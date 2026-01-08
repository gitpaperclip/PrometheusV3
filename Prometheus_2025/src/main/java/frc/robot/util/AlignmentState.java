package frc.robot.util;

import edu.wpi.first.math.kinematics.ChassisSpeeds;
import frc.robot.Constants.kAutoAlign;

public class AlignmentState {


    private static ChassisSpeeds speeds = new ChassisSpeeds();
    private static int timer = kAutoAlign.TIME_ADJUSTMENT_TIMEOUT;


    public static void reset(ChassisSpeeds speeds) {
        AlignmentState.speeds = speeds;
        timer = kAutoAlign.TIME_ADJUSTMENT_TIMEOUT;
    }

}
