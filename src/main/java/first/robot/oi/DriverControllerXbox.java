package first.robot.oi;

import org.wpilib.command3.Trigger;
import org.wpilib.command3.button.CommandXboxController;

import first.robot.Robot;
import first.robot.constants.ControllerConstants;

//TODO: Check JavaDocs, assumes that view = start and menu = back

public class DriverControllerXbox implements DriverControllerIO {
    private final CommandXboxController controller;

    public DriverControllerXbox() {
        if (Robot.isSimulation()) {
            controller = new CommandXboxController(ControllerConstants.kDriverControllerPort); //TODO: Change to simulated controller at a later date
        } else {
            controller = new CommandXboxController(ControllerConstants.kDriverControllerPort);
        }
    }

    @Override
    public double getThrottle() {
        return -(Math.pow(Math.abs(controller.getLeftY()), 1.5)) * Math.signum(controller.getLeftY());
    }

    @Override
    public double getStrafe() {
        return -(Math.pow(Math.abs(controller.getLeftX()), 1.5)) * Math.signum(controller.getLeftX());
    }

    @Override
    public double getRotation() {
        return -(Math.pow(Math.abs(controller.getRightX()), 2.0)) * Math.signum(controller.getRightX());
    }

    @Override
    public double getRotationY() {
        return -(Math.pow(Math.abs(controller.getRightY()), 2.0)) * Math.signum(controller.getRightY());
    }

    @Override
    public Trigger resetGyro() {
        return controller.menu().and(controller.view().negate());
    }

    @Override
    public Trigger toggleDrivingMode() {
        return controller.view();
    }
}