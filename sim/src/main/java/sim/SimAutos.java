package sim;

import org.firstinspires.ftc.teamcode.autokit.AutoStore;

import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStream;

/**
 * Points the auto system at the files in the repo. On the PC there's only one copy: saving in the auto editor
 * writes straight into TeamCode/src/main/assets/auto, ready to commit and deploy.
 */
final class SimAutos {

    private SimAutos() {}

    private static final File ASSETS = new File("../TeamCode/src/main/assets"); // the sim runs from sim/

    static void use() {
        AutoStore.use(store(null, new File(ASSETS, "auto")));
    }

    /**
     * @param codeFolder like on the robot, "auto". Null for just one copy
     * @param saved      where saving writes
     */
    static AutoStore store(String codeFolder, File saved) {
        return new AutoStore(new AutoStore.Assets() {
            @Override
            public String[] list(String folder) {
                String[] names = new File(ASSETS, folder).list();
                return names == null ? new String[0] : names;
            }

            @Override
            public InputStream open(String path) throws IOException {
                return new FileInputStream(new File(ASSETS, path));
            }
        }, codeFolder, saved);
    }
}
