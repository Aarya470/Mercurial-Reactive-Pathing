package com.mercury1089.reactivepathing;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.Subsystem;

/** Starts, runs and stops the team's intake command during a pickup. */
// Used by ReactivePathCommand (auto pickups) and PickUpClosestCommand (teleop button).
//
// The tricky part: if the intake uses a subsystem that our command also uses, scheduling it
// would cancel OUR command. So in that case we run the intake ourselves by hand
// (initialize/execute/end). Otherwise we just schedule it like normal.
class IntakeRunner {
    private Command intake;
    private boolean byHand;
    private boolean warnedBusy; // only warn once, so the console doesn't get spammed

    void start() {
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
            // the team gave us the same command object every time, and WPILib won't let us reuse it
            DriverStation.reportWarning("Reactive Pathing: can't start the intake. Give pickUpGamePieces(...) a method that makes "
                    + "a new command each time, such as intake::intakeCommand.", false);
            return;
        }

        // "us" is whatever is holding the drivetrain: our command, or the auto it's inside of
        Command us = null;
        if (ReactivePathing.driveSubsystems.length > 0) {
            us = scheduler.requiring(ReactivePathing.driveSubsystems[0]);
        }
        boolean sharesWithUs = false;
        for (Subsystem subsystem : command.getRequirements()) {
            Command using = scheduler.requiring(subsystem);
            if (using == null || using == subsystem.getDefaultCommand()) {
                continue; // free, or just the default command
            }
            if (using == us) {
                sharesWithUs = true;
                continue;
            }
            // some other command is using the intake, so leave it alone
            if (!warnedBusy) {
                DriverStation.reportWarning("Reactive Pathing: didn't start the intake, because " + using.getName() + " is using it", false);
                warnedBusy = true;
            }
            return;
        }

        intake = command;
        byHand = sharesWithUs;
        if (byHand) {
            intake.initialize();
        } else {
            scheduler.schedule(intake);
        }
    }

    // call every loop. only does something when we're running it by hand
    void run() {
        if (intake == null || !byHand) {
            return;
        }
        intake.execute();
        if (intake.isFinished()) {
            intake.end(false);
            intake = null;
        }
    }

    boolean isRunning() {
        if (intake == null) {
            return false;
        }
        return byHand || CommandScheduler.getInstance().isScheduled(intake);
    }

    void stop() {
        if (intake == null) {
            return;
        }
        if (byHand) {
            intake.end(true);
        } else {
            CommandScheduler.getInstance().cancel(intake);
        }
        intake = null;
    }
}
