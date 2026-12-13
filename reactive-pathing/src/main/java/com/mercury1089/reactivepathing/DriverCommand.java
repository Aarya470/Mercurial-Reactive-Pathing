package com.mercury1089.reactivepathing;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import java.util.function.DoubleSupplier;

/** Wraps a teleop button command so the driver can always take over. */
// What it adds:
//   - in teleop, the robot stops when the command starts and when it gets cut short, so it never
//     keeps rolling at the last speed
//   - it ends as soon as the driver moves a stick (see stopWhenDriverMoves). it only starts
//     watching once the sticks have been back in the middle, so if the driver is still holding a
//     stick when they press the button it doesn't end right away
class DriverCommand extends WrapperCommand {
    static final double DEADBAND = 0.15; // stick moved more than this = driver wants control

    private boolean sticksWereCentered;
    private boolean takenOver;

    DriverCommand(Command command) {
        super(command);
    }

    @Override
    public void initialize() {
        sticksWereCentered = false;
        takenOver = false;
        if (DriverStation.isTeleop()) {
            ReactivePathing.stopDriving();
        }
        super.initialize();
    }

    @Override
    public boolean isFinished() {
        if (super.isFinished()) {
            return true;
        }
        takenOver = driverTookOver();
        // if we're inside a bigger command (like a sequence), cancel that whole thing instead
        if (takenOver && ReactivePathing.driveSubsystems.length > 0) {
            CommandScheduler scheduler = CommandScheduler.getInstance();
            Command top = scheduler.requiring(ReactivePathing.driveSubsystems[0]);
            if (top != null && top != this) {
                scheduler.cancel(top);
                return false;
            }
        }
        return takenOver;
    }

    @Override
    public void end(boolean interrupted) {
        super.end(interrupted || takenOver);
        if (interrupted || takenOver) {
            ReactivePathing.stopDriving();
        }
    }

    // has the driver moved a stick (after first letting them all go back to the middle)?
    private boolean driverTookOver() {
        DoubleSupplier[] sticks = ReactivePathing.driverSticks;
        if (sticks == null || sticks.length == 0 || !DriverStation.isTeleopEnabled()) {
            return false;
        }
        boolean moved = false;
        for (DoubleSupplier stick : sticks) {
            if (stick == null) {
                continue;
            }
            double value;
            try {
                value = stick.getAsDouble();
            } catch (RuntimeException e) {
                continue;
            }
            if (Math.abs(value) > DEADBAND) {
                moved = true;
            }
        }
        if (!sticksWereCentered) {
            if (!moved) {
                sticksWereCentered = true;
            }
            return false;
        }
        return moved;
    }
}
