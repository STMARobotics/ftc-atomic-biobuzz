package org.firstinspires.ftc.teamcode.OpModes.autos;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;

import org.firstinspires.ftc.teamcode.util.Alliance;

@Autonomous(name = "3 Tip Partner Blue", group = "Blue", preselectTeleOp = "ChunkMode")
public class ThreeTipPartnerBlueAuto extends ThreeTipPartnerAuto {
    public ThreeTipPartnerBlueAuto() {
        super(Alliance.BLUE);
    }
}
