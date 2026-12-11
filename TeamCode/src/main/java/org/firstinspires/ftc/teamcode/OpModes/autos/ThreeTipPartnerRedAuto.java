package org.firstinspires.ftc.teamcode.OpModes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "3 Tip Partner Red", group = "Red", preselectTeleOp = "ChunkMode")
public class ThreeTipPartnerRedAuto extends ThreeTipPartnerAuto {
    public ThreeTipPartnerRedAuto() {
        super(Alliance.RED);
    }
}
