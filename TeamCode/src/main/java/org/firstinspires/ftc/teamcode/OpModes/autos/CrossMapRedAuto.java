package org.firstinspires.ftc.teamcode.OpModes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Disabled // replaced by the web editor version (assets/auto/autos). Delete this line to get the Java one back
@Autonomous(name = "Cross Map Red", group = "Red", preselectTeleOp = "ChunkMode")
public class CrossMapRedAuto extends CrossMapAuto {
    public CrossMapRedAuto() {
        super(Alliance.RED);
    }
}
