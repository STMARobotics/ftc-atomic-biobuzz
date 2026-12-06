package sim;

import static org.junit.jupiter.api.Assertions.assertEquals;

import org.firstinspires.ftc.teamcode.util.ShotLookupTable;
import org.junit.jupiter.api.Test;

/**
 * The shot table's math on its own: exact points, in between, past the ends, out of order, repeats.
 */
class LookupTableTest {

    @Test
    void interpolatesAndClamps() {
        ShotLookupTable table = new ShotLookupTable()
                .add(48, 3600, 0.20, 0.30, 0.6) // out of order on purpose
                .add(24, 3000, 0.80, 0.90, 0.5)
                .add(36, 3300, 0.40, 0.50, 0.55);

        ShotLookupTable.Setting s = table.get(36); // exactly a point
        assertEquals(3300, s.rpm, 1e-9);
        assertEquals(0.40, s.pollenHood, 1e-9);

        s = table.get(30); // halfway between 24 and 36
        assertEquals(3150, s.rpm, 1e-9);
        assertEquals(0.60, s.pollenHood, 1e-9);
        assertEquals(0.70, s.nectarHood, 1e-9);

        s = table.get(45); // three quarters of the way from 36 to 48
        assertEquals(3525, s.rpm, 1e-9);
        assertEquals(0.25, s.pollenHood, 1e-9);

        assertEquals(3000, table.get(10).rpm, 1e-9); // closer than the first point: the first point
        assertEquals(3600, table.get(90).rpm, 1e-9); // past the last point: the last point
    }

    @Test
    void sameDistanceTwiceKeepsTheLastOne() {
        ShotLookupTable table = new ShotLookupTable()
                .add(30, 3000, 0.5, 0.5, 0.5)
                .add(30, 3200, 0.6, 0.6, 0.5);
        assertEquals(3200, table.get(30).rpm, 1e-9);
        assertEquals(0.6, table.get(30).pollenHood, 1e-9);
    }
}
