package org.firstinspires.ftc.teamcode.autokit;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.command.Subsystem;

/**
 * Makes sure a command's end() gets called exactly once. SolversLib's race group never calls it on the command
 * that finished by itself, so inside a race a flywheel would stay on.
 */
final class AlwaysEnds extends CommandBase {

    private final Command command;
    private boolean ended;

    AlwaysEnds(Command command) {
        this.command = command;
        addRequirements(command.getRequirements().toArray(new Subsystem[0]));
    }

    @Override
    public void initialize() {
        ended = false;
        command.initialize();
    }

    @Override
    public void execute() {
        if (!ended) command.execute();
    }

    @Override
    public boolean isFinished() {
        if (!ended && command.isFinished()) {
            ended = true;
            command.end(false);
        }
        return ended;
    }

    @Override
    public void end(boolean interrupted) {
        if (ended) return;
        ended = true;
        command.end(interrupted);
    }
}
