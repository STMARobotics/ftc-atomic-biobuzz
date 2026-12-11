package org.firstinspires.ftc.teamcode.OpModes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Cross Map Blue", group = "Blue", preselectTeleOp = "ChunkMode")
public class CrossMapBlueAuto extends CrossMapAuto {
    public CrossMapBlueAuto() {
        super(Alliance.BLUE);
    }
}
