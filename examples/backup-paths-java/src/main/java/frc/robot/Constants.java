package frc.robot;

import com.pathplanner.lib.config.PIDConstants;

import edu.wpi.first.math.geometry.Translation2d;

public final class Constants {
    public static final class SWERVE {
        public static final Translation2d FRONT_LEFT_OFFSET = new Translation2d(0.546 / 2.0, 0.546 / 2.0);
        public static final Translation2d FRONT_RIGHT_OFFSET = new Translation2d(0.546 / 2.0, -0.546 / 2.0);
        public static final Translation2d BACK_LEFT_OFFSET = new Translation2d(-0.546 / 2.0, 0.546 / 2.0);
        public static final Translation2d BACK_RIGHT_OFFSET = new Translation2d(-0.546 / 2.0, -0.546 / 2.0);

        public static final double MAX_MODULE_SPEED = 4.5;
        public static final double MAX_DRIVE_SPEED = 4.0;
        public static final double MAX_TURN_SPEED = Math.PI;

        public static final PIDConstants TRANSLATION_PID = new PIDConstants(5.0, 0.0, 0.0);
        public static final PIDConstants ROTATION_PID = new PIDConstants(5.0, 0.0, 0.0);
    }

    public static final class CAMERAS {
        public static final String ROBOT_CAMERA_NAME = "DetectionCam";
        public static final String PIECE_CAMERA_NAME = "IntakeCam";
        public static final int GAME_PIECE_CLASS = 0;
        public static final int RED_ROBOT_CLASS = 1;
        public static final int BLUE_ROBOT_CLASS = 2;
    }

    public static final class AUTO {
        public static final boolean FOLLOW_BY_PROGRESS = true;
    }

    public static final class TELEOP {
        public static final double MAX_SPEED = 3.0;
        public static final double MAX_ACCELERATION = 3.0;
        public static final double MAX_TURN_SPEED_DEGREES = 360;
        public static final double MAX_TURN_ACCELERATION_DEGREES = 540;
        public static final double PICKUP_SPEED = 2.0;
        public static final double ROBOT_NEARBY_METERS = 1.5;
    }
}
