package com.mercury1089.reactivepathing;

import com.mercury1089.detection.DriveToGamePieceCommand;
import com.pathplanner.lib.util.DriveFeedforwards;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;

/** Teleop button: drive to the closest game piece with the intake on, until it's in. */
// Three steps:
//   LOOKING -> sit still until the camera sees a piece
//   DRIVING -> drive to it (Robot Detection's DriveToGamePieceCommand steers by where the piece is
//              in the camera picture, so it still works if odometry drifted)
//   SITTING -> sit there a sec so the intake can grab it, then look again
// It ends when the beam break says we have it. No beam break? Then it ends after one try.
class PickUpClosestCommand extends Command {
    static final double SIT_SECONDS = 0.5;

    private enum Step {
        LOOKING,
        DRIVING,
        SITTING
    }

    private final double maxSpeed;
    private final double arriveDistance;
    private Step step;
    private DriveToGamePieceCommand driveToPiece;
    private double sitStartTime;
    private boolean done;
    private IntakeRunner intake = new IntakeRunner();

    PickUpClosestCommand(double maxSpeed, double arriveDistance) {
        this.maxSpeed = maxSpeed;
        this.arriveDistance = arriveDistance;
        addRequirements(ReactivePathing.driveSubsystems);
    }

    @Override
    public void initialize() {
        step = Step.LOOKING;
        driveToPiece = null;
        done = false;
        intake = new IntakeRunner();
    }

    @Override
    public void execute() {
        if (isFinished()) {
            return;
        }
        intake.run();

        if (step == Step.LOOKING) {
            ReactivePathing.stopDriving();
            if (ReactivePathing.gamePieceCamera.seesGamePiece()) {
                driveToPiece = new DriveToGamePieceCommand(ReactivePathing.gamePieceCamera, (speeds) -> drive(speeds), maxSpeed,
                        ReactivePathing.intakeOnBack, arriveDistance, ReactivePathing.driveSubsystems[0]);
                driveToPiece.initialize();
                if (!intake.isRunning()) {
                    intake.start();
                }
                step = Step.DRIVING;
            }

        } else if (step == Step.DRIVING) {
            driveToPiece.execute();
            if (driveToPiece.isFinished()) {
                driveToPiece.end(false);
                driveToPiece = null;
                sitStartTime = Timer.getFPGATimestamp();
                step = Step.SITTING;
            }

        } else if (step == Step.SITTING) {
            ReactivePathing.stopDriving();
            if (Timer.getFPGATimestamp() - sitStartTime >= SIT_SECONDS) {
                if (ReactivePathing.hasGamePiece == null) {
                    done = true; // no beam break, so one try is all we do
                } else {
                    step = Step.LOOKING; // missed it, look again
                }
            }
        }
    }

    @Override
    public boolean isFinished() {
        return done || (ReactivePathing.hasGamePiece != null && ReactivePathing.hasGamePiece.getAsBoolean());
    }

    @Override
    public void end(boolean interrupted) {
        if (driveToPiece != null) {
            driveToPiece.end(true);
            driveToPiece = null;
        }
        intake.stop();
        ReactivePathing.stopDriving();
    }

    // DriveToGamePieceCommand gives robot-relative speeds, so just pass them on
    private void drive(ChassisSpeeds speeds) {
        ReactivePathing.drive.accept(speeds, DriveFeedforwards.zeros(ReactivePathing.robotConfig.numModules));
    }
}
