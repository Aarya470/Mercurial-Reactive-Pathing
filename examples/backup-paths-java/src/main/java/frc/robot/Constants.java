package frc.robot;

import com.pathplanner.lib.config.PIDConstants;

import edu.wpi.first.math.geometry.Translation2d;

// all the numbers in one place
public final class Constants {
    public static final class SWERVE {
        // where each wheel is from the middle of the robot (a 54.6 cm square)
        public static final Translation2d FRONT_LEFT_OFFSET = new Translation2d(0.546 / 2.0, 0.546 / 2.0);
        public static final Translation2d FRONT_RIGHT_OFFSET = new Translation2d(0.546 / 2.0, -0.546 / 2.0);
        public static final Translation2d BACK_LEFT_OFFSET = new Translation2d(-0.546 / 2.0, 0.546 / 2.0);
        public static final Translation2d BACK_RIGHT_OFFSET = new Translation2d(-0.546 / 2.0, -0.546 / 2.0);

        // top speeds (m/s and rad/s)
        public static final double MAX_MODULE_SPEED = 4.5;
        public static final double MAX_DRIVE_SPEED = 4.0;
        public static final double MAX_TURN_SPEED = Math.PI;

        // PID for following paths
        public static final PIDConstants TRANSLATION_PID = new PIDConstants(5.0, 0.0, 0.0);
        public static final PIDConstants ROTATION_PID = new PIDConstants(5.0, 0.0, 0.0);
    }

    public static final class CAMERAS {
        // camera names have to match the names in PhotonVision.
        // class numbers have to match the order of the classes in your detection model
        public static final String ROBOT_CAMERA_NAME = "DetectionCam";
        public static final String PIECE_CAMERA_NAME = "IntakeCam";
        public static final int GAME_PIECE_CLASS = 0;
        public static final int RED_ROBOT_CLASS = 1;
        public static final int BLUE_ROBOT_CLASS = 2;
    }

    public static final class AUTO {
        public static final boolean FOLLOW_BY_PROGRESS = true; // the "task based, not time based" checkbox
    }

    public static final class TELEOP {
        public static final double MAX_SPEED = 3.0;
        public static final double MAX_ACCELERATION = 3.0;
        public static final double MAX_TURN_SPEED_DEGREES = 360;
        public static final double MAX_TURN_ACCELERATION_DEGREES = 540;
        public static final double PICKUP_SPEED = 2.0; // how fast the pickup button drives
        public static final double ROBOT_NEARBY_METERS = 1.5; // closer than this = "robot nearby"
    }
}
