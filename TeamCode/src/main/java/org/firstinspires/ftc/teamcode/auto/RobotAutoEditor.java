package org.firstinspires.ftc.teamcode.auto;

import org.firstinspires.ftc.teamcode.autokit.AutoServer;
import org.firstinspires.ftc.teamcode.autokit.AutoStore;

import java.io.IOException;

/**
 * Starts the web editor with this season's commands
 */
public final class RobotAutoEditor {

    private RobotAutoEditor() {}

    /**
     * This computer only, for the sim
     */
    public static void start() throws IOException {
        start("localhost");
    }

    static void start(String host) throws IOException {
        AutoServer.start(host, AutoServer.PORT, AutoStore.get(), RobotCommands.create());
    }
}
