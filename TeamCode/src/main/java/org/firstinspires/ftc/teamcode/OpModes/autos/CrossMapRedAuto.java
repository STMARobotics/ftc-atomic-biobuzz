package org.firstinspires.ftc.teamcode.OpModes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "Cross Map Red", group = "Red", preselectTeleOp = "ChunkMode")
public class CrossMapRedAuto extends CrossMapAuto {
    public CrossMapRedAuto() {
        super(Alliance.RED);
    }
}
