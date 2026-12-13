package frc.robot;

import com.mercury1089.detection.Camera;
import com.mercury1089.reactivepathing.ReactivePathing;
import com.pathplanner.lib.auto.AutoBuilder;
import com.pathplanner.lib.auto.NamedCommands;
import com.pathplanner.lib.commands.PathPlannerAuto;
import com.pathplanner.lib.events.EventTrigger;
import com.pathplanner.lib.path.PathConstraints;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.smartdashboard.SendableChooser;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.PrintCommand;
import edu.wpi.first.wpilibj2.command.RunCommand;
import edu.wpi.first.wpilibj2.command.SequentialCommandGroup;
import edu.wpi.first.wpilibj2.command.button.CommandXboxController;
import edu.wpi.first.wpilibj2.command.button.Trigger;
import frc.robot.Constants.AUTO;
import frc.robot.Constants.CAMERAS;
import frc.robot.Constants.SWERVE;
import frc.robot.Constants.TELEOP;
import frc.robot.subsystems.SwerveSubsystem;

public class RobotContainer {
    private SwerveSubsystem swerve;
    private CommandXboxController driver;
    private Camera robotCamera;
    private Camera pieceCamera;
    private SendableChooser<Command> autoChooser;

    public RobotContainer() {
        swerve = new SwerveSubsystem();
        driver = new CommandXboxController(0);

        robotCamera = Camera.photonVision(CAMERAS.ROBOT_CAMERA_NAME)
                .mountedAt(-0.41, 0.0, 0.13, 0, 180)
                .redRobotClasses(CAMERAS.RED_ROBOT_CLASS)
                .blueRobotClasses(CAMERAS.BLUE_ROBOT_CLASS);

        pieceCamera = Camera.photonVision(CAMERAS.PIECE_CAMERA_NAME)
                .mountedAt(-0.36, 0.0, 0.30, 20, 180)
                .gamePieceClasses(CAMERAS.GAME_PIECE_CLASS);

        NamedCommands.registerCommand("marker1", new PrintCommand("Passed marker 1"));
        NamedCommands.registerCommand("marker2", new PrintCommand("Passed marker 2"));
        NamedCommands.registerCommand("print hello", new PrintCommand("hello"));
        new EventTrigger("Example Marker").onTrue(new PrintCommand("Passed an event marker"));

        configureRegions();
        configureBindings();

        autoChooser = AutoBuilder.buildAutoChooser();
        SmartDashboard.putData("Auto Mode", autoChooser);
    }

    private void configureRegions() {
        if (AUTO.FOLLOW_BY_PROGRESS) {
            ReactivePathing.followByProgress();
        }
        ReactivePathing.watchForRobots(robotCamera);

        SmartDashboard.putBoolean("React to cameras", true);
        ReactivePathing.reactOnlyWhen(() -> SmartDashboard.getBoolean("React to cameras", true));

        ReactivePathing.intakeIsOnBack();
        ReactivePathing.pickUpGamePieces(pieceCamera, () -> intakeCommand(), null);
    }

    private void configureBindings() {
        swerve.setDefaultCommand(new RunCommand(() -> driveWithSticks(), swerve));

        ReactivePathing.stopWhenDriverMoves(() -> driver.getLeftX(), () -> driver.getLeftY(), () -> driver.getRightX());

        PathConstraints teleopConstraints = new PathConstraints(TELEOP.MAX_SPEED, TELEOP.MAX_ACCELERATION,
                Units.degreesToRadians(TELEOP.MAX_TURN_SPEED_DEGREES), Units.degreesToRadians(TELEOP.MAX_TURN_ACCELERATION_DEGREES));
        Pose2d scoringSpot = new Pose2d(2.15, 3.0, Rotation2d.fromDegrees(180));
        Trigger teleop = new Trigger(() -> DriverStation.isTeleop());

        driver.a().and(teleop).whileTrue(ReactivePathing.pathfindToPoseFlipped(scoringSpot, teleopConstraints));
        driver.b().and(teleop).whileTrue(ReactivePathing.pathfindThenFollowPath("Score", teleopConstraints));
        driver.x().and(teleop).whileTrue(ReactivePathing.pickUpClosestGamePiece(TELEOP.PICKUP_SPEED));

        robotCamera.robotNearby(TELEOP.ROBOT_NEARBY_METERS).onTrue(new PrintCommand("Robot nearby"));

        SmartDashboard.putData("Robot Camera", robotCamera);
        SmartDashboard.putData("Piece Camera", pieceCamera);
        SmartDashboard.putData("Example Auto", new PathPlannerAuto("Example Auto"));
        SmartDashboard.putData("Pathfind to Pickup Pos", ReactivePathing.pathfindToPose(new Pose2d(14.0, 6.5, Rotation2d.fromDegrees(0)), teleopConstraints));
        SmartDashboard.putData("Pathfind to Scoring Pos", ReactivePathing.pathfindToPose(scoringSpot, teleopConstraints));
    }

    private void driveWithSticks() {
        double flip = 1.0;
        if (DriverStation.getAlliance().isPresent() && DriverStation.getAlliance().get() == Alliance.Red) {
            flip = -1.0;
        }
        double xSpeed = -driver.getLeftY() * SWERVE.MAX_DRIVE_SPEED * flip;
        double ySpeed = -driver.getLeftX() * SWERVE.MAX_DRIVE_SPEED * flip;
        double turnSpeed = -driver.getRightX() * SWERVE.MAX_TURN_SPEED;
        swerve.driveFieldRelative(new ChassisSpeeds(xSpeed, ySpeed, turnSpeed));
    }

    private Command intakeCommand() {
        return new SequentialCommandGroup(new PrintCommand("Intake running"), new RunCommand(() -> {}));
    }

    public Command getAutonomousCommand() {
        return autoChooser.getSelected();
    }
}
