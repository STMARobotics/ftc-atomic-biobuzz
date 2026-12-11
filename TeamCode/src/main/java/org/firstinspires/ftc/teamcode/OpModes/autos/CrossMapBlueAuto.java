package org.firstinspires.ftc.teamcode.OpModes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Disabled // replaced by the web editor version (assets/auto/autos). Delete this line to get the Java one back
@Autonomous(name = "Cross Map Blue", group = "Blue", preselectTeleOp = "ChunkMode")
public class CrossMapBlueAuto extends CrossMapAuto {
    public CrossMapBlueAuto() {
        super(Alliance.BLUE);
    }
}
