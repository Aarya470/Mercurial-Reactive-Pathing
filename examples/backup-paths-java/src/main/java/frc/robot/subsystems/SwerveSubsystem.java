package frc.robot.subsystems;

import com.mercury1089.reactivepathing.ReactivePathing;
import com.pathplanner.lib.config.RobotConfig;
import com.pathplanner.lib.controllers.PPHolonomicDriveController;
import com.pathplanner.lib.util.PathPlannerLogging;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveDriveKinematics;
import edu.wpi.first.math.kinematics.SwerveDriveOdometry;
import edu.wpi.first.math.kinematics.SwerveModulePosition;
import edu.wpi.first.math.kinematics.SwerveModuleState;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.Field2d;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.SubsystemBase;
import frc.robot.Constants.SWERVE;

// a pretend swerve drive for the simulator. swap this for your team's real drivetrain
public class SwerveSubsystem extends SubsystemBase {
    private SimSwerveModule[] modules;
    private SwerveDriveKinematics kinematics;
    private SwerveDriveOdometry odometry;
    private SimGyro gyro;
    private Field2d field;

    public SwerveSubsystem() {
        gyro = new SimGyro();
        field = new Field2d();
        modules = new SimSwerveModule[] {new SimSwerveModule(), new SimSwerveModule(), new SimSwerveModule(), new SimSwerveModule()};
        kinematics = new SwerveDriveKinematics(SWERVE.FRONT_LEFT_OFFSET, SWERVE.FRONT_RIGHT_OFFSET, SWERVE.BACK_LEFT_OFFSET, SWERVE.BACK_RIGHT_OFFSET);
        odometry = new SwerveDriveOdometry(kinematics, gyro.getRotation2d(), getPositions());

        // the one line that's different from normal PathPlanner:
        // ReactivePathing.configure instead of AutoBuilder.configure, same arguments
        try {
            RobotConfig config = RobotConfig.fromGUISettings();
            ReactivePathing.configure(
                    () -> getPose(),
                    (pose) -> resetPose(pose),
                    () -> getSpeeds(),
                    (speeds) -> driveRobotRelative(speeds),
                    new PPHolonomicDriveController(SWERVE.TRANSLATION_PID, SWERVE.ROTATION_PID),
                    config,
                    () -> isRedAlliance(),
                    this);
        } catch (Exception e) {
            DriverStation.reportError("Failed to load PathPlanner config and set up path following", e.getStackTrace());
        }

        // show the path on the Field widget
        PathPlannerLogging.setLogActivePathCallback((poses) -> field.getObject("path").setPoses(poses));
        SmartDashboard.putData("Field", field);
    }

    @Override
    public void periodic() {
        gyro.updateRotation(getSpeeds().omegaRadiansPerSecond);
        odometry.update(gyro.getRotation2d(), getPositions());
        field.setRobotPose(getPose());
    }

    public Pose2d getPose() {
        return odometry.getPoseMeters();
    }

    public void resetPose(Pose2d pose) {
        odometry.resetPosition(gyro.getRotation2d(), getPositions(), pose);
    }

    public ChassisSpeeds getSpeeds() {
        return kinematics.toChassisSpeeds(getModuleStates());
    }

    public void driveFieldRelative(ChassisSpeeds fieldRelativeSpeeds) {
        driveRobotRelative(ChassisSpeeds.fromFieldRelativeSpeeds(fieldRelativeSpeeds, getPose().getRotation()));
    }

    public void driveRobotRelative(ChassisSpeeds robotRelativeSpeeds) {
        ChassisSpeeds targetSpeeds = ChassisSpeeds.discretize(robotRelativeSpeeds, 0.02);
        setStates(kinematics.toSwerveModuleStates(targetSpeeds));
    }

    public void setStates(SwerveModuleState[] targetStates) {
        SwerveDriveKinematics.desaturateWheelSpeeds(targetStates, SWERVE.MAX_MODULE_SPEED);
        for (int i = 0; i < modules.length; i++) {
            modules[i].setTargetState(targetStates[i]);
        }
    }

    public SwerveModuleState[] getModuleStates() {
        SwerveModuleState[] states = new SwerveModuleState[modules.length];
        for (int i = 0; i < modules.length; i++) {
            states[i] = modules[i].getState();
        }
        return states;
    }

    public SwerveModulePosition[] getPositions() {
        SwerveModulePosition[] positions = new SwerveModulePosition[modules.length];
        for (int i = 0; i < modules.length; i++) {
            positions[i] = modules[i].getPosition();
        }
        return positions;
    }

    private boolean isRedAlliance() {
        return DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == Alliance.Red;
    }

    // fake swerve module: it just does whatever it's told, instantly
    class SimSwerveModule {
        private SwerveModulePosition currentPosition = new SwerveModulePosition();
        private SwerveModuleState currentState = new SwerveModuleState();

        public SwerveModulePosition getPosition() {
            return currentPosition;
        }

        public SwerveModuleState getState() {
            return currentState;
        }

        public void setTargetState(SwerveModuleState targetState) {
            targetState.optimize(currentState.angle);
            currentState = targetState;
            currentPosition = new SwerveModulePosition(currentPosition.distanceMeters + currentState.speedMetersPerSecond * 0.02, currentState.angle);
        }
    }

    // fake gyro: adds up the turn speed every 20 ms
    class SimGyro {
        private Rotation2d currentRotation = new Rotation2d();

        public Rotation2d getRotation2d() {
            return currentRotation;
        }

        public void updateRotation(double angularVelocity) {
            currentRotation = currentRotation.plus(new Rotation2d(angularVelocity * 0.02));
        }
    }
}
