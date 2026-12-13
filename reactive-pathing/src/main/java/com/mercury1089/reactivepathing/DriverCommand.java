package com.mercury1089.reactivepathing;

import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.CommandScheduler;
import edu.wpi.first.wpilibj2.command.WrapperCommand;
import java.util.function.DoubleSupplier;

/**
 * Wraps a command the driver starts with a button, for teleop:
 *
 * <ul>
 *   <li>In teleop, the drivetrain is stopped when it starts, and whenever it is cut short (the
 *       button let go, or the driver took over), so the robot never keeps driving at the last
 *       speed it was given. When it finishes on its own, the command inside decides, so an auto
 *       that pathfinds into a path at speed keeps its speed.
 *   <li>It ends when the driver moves a stick (see {@link ReactivePathing#stopWhenDriverMoves}).
 *       This only starts counting once every stick has been back in the middle since the command
 *       started, so a driver still pushing a stick while pressing the button doesn't end it at
 *       once. Only in teleop: in auto, no one is driving.
 * </ul>
 */
class DriverCommand extends WrapperCommand {
    static final double DEADBAND = 0.15;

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
