package robot.humaninterface.operators;

import edu.wpi.first.wpilibj2.command.Command;
import edu.wpi.first.wpilibj2.command.ParallelCommandGroup;
import lib.commands.conditional.SwitchingConditionalCommand;
import lib.custom.controllers.CustomCommandJoystick.Axis;
import lib.humaninput.Operator;
import lib.util.CmdUtil;
import lib.util.Util;
import robot.RobotMap;
import robot.RobotMap.Component;

import static robot.subsystems.ShooterSubsystem.getShooterVelocityForDistance;

public class DefaultOperator extends Operator {

    public static final double SHOOT_INDEXER_DELAY = 0.5;

    public static Command wrapShootCommand(Command command) {
        return new ParallelCommandGroup(
            command,
            CmdUtil.delayed(SHOOT_INDEXER_DELAY, new ParallelCommandGroup(
                Component.indexer.c_forward(true),
                Component.intake.c_wobble()
            )).asProxy()
        );
    }

    public static Command c_smartShoot() {
        return new SwitchingConditionalCommand(
            wrapShootCommand(Component.shooter.c_smartShoot()),
            null,
            Component.shooter::canShoot
        );
    }

    double getVelocity() {
        var joystick = RobotMap.HumanInput.Operator.joystick;

        double value = joystick.getAxis(Axis.SLIDER);
        double distance = Util.transformRange(value, 1, -1, 2, 5);
        double velocity = getShooterVelocityForDistance(distance);

        return velocity;
    }

    @Override
    public void bindCommands() {
        var joystick = RobotMap.HumanInput.Operator.joystick;

        /// TEMPORARY INTAKE SHENANIGANS
        // joystick.button6.whileTrue(Component.INTAKE_DO_NOT_USE_OR_YOU_WILL_BE_FIRED.c_forward(true));
        // joystick.button4.whileTrue(Component.INTAKE_DO_NOT_USE_OR_YOU_WILL_BE_FIRED.c_backward(true));

        // joystick.button10.whileTrue(
        //     Component.TEMPORARY_INTAKE_SHENANIGANS.c_DEBUG_tunePIDkG(() -> 1 - joystick.getAxis(Axis.SLIDER))
        // );

        /// INTAKE
        joystick.button3.onTrue(Component.intake.c_extend());
        joystick.button5.onTrue(Component.intake.c_retract());
        joystick.button11.whileTrue(Component.intake.c_wobble());

        joystick.button3.or(joystick.button5).or(joystick.button11)
            .whileTrue(Component.intake.c_intake());

        /// INDEXER
        joystick.button4.whileTrue(Component.indexer.c_backward(true));
        joystick.button6.whileTrue(Component.indexer.c_forward(true));

        /// SHOOTER
        joystick.button1.whileTrue(c_smartShoot());
        joystick.button2.whileTrue(wrapShootCommand(Component.shooter.c_longShoot()));
        joystick.button12.whileTrue(
            wrapShootCommand(Component.shooter.c_controlVelocity(this::getVelocity))
        );

        /// CLIMBER
        joystick.button7.whileTrue(Component.climber.c_down());
        joystick.button8.whileTrue(Component.climber.c_up());
        // GENUINELY TERRIBLE
        // joystick.button7.onTrue(new AlwaysRunnableInstantCommand(() -> {
        //     ShooterSubsystem.VELOCITY_MULT -= 0.01;
        //     SmartDashboard.putString("vel mult", String.format("%.2f", ShooterSubsystem.VELOCITY_MULT));
        // }));
        // joystick.button8.onTrue(new AlwaysRunnableInstantCommand(() -> {
        //     ShooterSubsystem.VELOCITY_MULT += 0.01;
        //     SmartDashboard.putString("vel mult", String.format("%.2f", ShooterSubsystem.VELOCITY_MULT));
        // }));
        joystick.button9.onTrue(Component.climber.c_gotoDown());
        joystick.button10.onTrue(Component.climber.c_gotoUp());

        /// NOTIFS
        // joystick.button7.onTrue(Notifications.c_sendRandom());

    }}