package com.mercury1089.reactivepathing;

import com.mercury1089.detection.DriveToGamePieceCommand;
import com.pathplanner.lib.util.DriveFeedforwards;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Subsystem;

/**
 * For teleop: drive to the closest game piece the camera sees, with the intake running, until the
 * piece is in. If the camera sees no piece, the robot holds still and keeps looking.
 *
 * <p>The driving is Robot Detection's DriveToGamePieceCommand, which steers by where the piece is
 * in the picture, so it doesn't matter if odometry has drifted during the match.
 */
class PickUpClosestCommand extends Command {
    static final double HOLD_STILL_SECONDS = 0.5;

    private enum Step {
        LOOKING,
        DRIVING,
        HOLDING
    }

    private final double maxSpeed;
    private final double arriveDistance;
    private Step step;
    private DriveToGamePieceCommand driveToPiece;
    private double holdStartTime;
    private boolean done;
    private Command intake;
    private boolean intakeRunByHand;
    private boolean warnedIntakeBusy;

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
        intake = null;
        warnedIntakeBusy = false;
    }

    @Override
    public void execute() {
        if (isFinished()) {
            return;
        }
        runIntakeByHand();

        if (step == Step.LOOKING) {
            ReactivePathing.stopDriving();
            if (ReactivePathing.gamePieceCamera.seesGamePiece()) {
                driveToPiece = makeDriveCommand();
                driveToPiece.initialize();
                if (!intakeRunning()) {
                    startIntake();
                }
                step = Step.DRIVING;
            }

        } else if (step == Step.DRIVING) {
            driveToPiece.execute();
            if (driveToPiece.isFinished()) {
                driveToPiece.end(false);
                driveToPiece = null;
                holdStartTime = Timer.getFPGATimestamp();
                step = Step.HOLDING;
            }

        } else if (step == Step.HOLDING) {
            ReactivePathing.stopDriving();
            if (Timer.getFPGATimestamp() - holdStartTime >= HOLD_STILL_SECONDS) {
                if (ReactivePathing.hasGamePiece == null) {
                    done = true;
                } else {
                    step = Step.LOOKING;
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
        stopIntake();
        ReactivePathing.stopDriving();
    }

    private DriveToGamePieceCommand makeDriveCommand() {
        return new DriveToGamePieceCommand(ReactivePathing.gamePieceCamera, (speeds) -> driveRobotRelative(speeds), maxSpeed,
                ReactivePathing.intakeOnBack, arriveDistance, ReactivePathing.driveSubsystems[0]);
    }

    private void driveRobotRelative(ChassisSpeeds speeds) {
        ReactivePathing.drive.accept(speeds, DriveFeedforwards.zeros(ReactivePathing.robotConfig.numModules));
    }

    private boolean intakeRunning() {
        if (intake == null) {
            return false;
        }
        return intakeRunByHand || CommandScheduler.getInstance().isScheduled(intake);
    }

    private void startIntake() {
        intake = null;
        if (ReactivePathing.intakeCommand == null) {
            return;
        }
        Command command = ReactivePathing.intakeCommand.get();
        if (command == null) {
            return;
        }
        CommandScheduler scheduler = CommandScheduler.getInstance();
        if (scheduler.isComposed(command)) {
            DriverStation.reportWarning("Reactive Pathing: can't start the intake. Give pickUpGamePieces(...) a method that makes "
                    + "a new command each time, such as intake::intakeCommand.", false);
            return;
        }

        Command us = scheduler.requiring(ReactivePathing.driveSubsystems[0]);
        boolean weHaveIt = false;
        for (Subsystem subsystem : command.getRequirements()) {
            Command using = scheduler.requiring(subsystem);
            if (using == null || using == subsystem.getDefaultCommand()) {
                continue;
            }
            if (using == us) {
                weHaveIt = true;
                continue;
            }
            if (!warnedIntakeBusy) {
                DriverStation.reportWarning("Reactive Pathing: didn't start the intake, because " + using.getName() + " is using it", false);
                warnedIntakeBusy = true;
            }
            return;
        }

        intake = command;
        intakeRunByHand = weHaveIt;
        if (intakeRunByHand) {
            intake.initialize();
        } else {
            scheduler.schedule(intake);
        }
    }

    private void runIntakeByHand() {
        if (intake == null || !intakeRunByHand) {
            return;
        }
        intake.execute();
        if (intake.isFinished()) {
            intake.end(false);
            intake = null;
        }
    }

    private void stopIntake() {
        if (intake == null) {
            return;
        }
        if (intakeRunByHand) {
            intake.end(true);
        } else {
            CommandScheduler.getInstance().cancel(intake);
        }
        intake = null;
    }
}
