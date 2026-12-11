package org.firstinspires.ftc.teamcode.autokit;

import android.content.Context;
import android.content.res.AssetManager;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileNotFoundException;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.TreeSet;

/**
 * Where auto files live: "shared.json" and "autos/Name.json".
 *
 * Two places. The code has its own copy (TeamCode/src/main/assets/auto, it goes on the robot when you deploy).
 * Saving in the web editor writes to the robot's storage (/sdcard/FIRST/auto), and that copy wins. So tuning
 * survives a redeploy. tools/pull_autos.py copies the robot's version back into the code, after which the two
 * match and the saved copy is thrown away.
 */
public final class AutoStore {

    public static final String SHARED = "shared.json";

    /**
     * Read only files that came with the code
     */
    public interface Assets {
        /**
         * File names in a folder, empty if there's no such folder
         */
        String[] list(String folder) throws IOException;

        /**
         * @throws IOException if there's no such file
         */
        InputStream open(String path) throws IOException;
    }

    private static AutoStore instance;

    private final Assets assets;
    private final String codeFolder; // in assets, null if there is no code copy
    private final File saved;

    /**
     * @param assets     the web editor's files, and the code's autos in codeFolder
     * @param codeFolder null if saved is the only copy (the sim edits the code's files directly)
     * @param saved      where saving writes
     */
    public AutoStore(Assets assets, String codeFolder, File saved) {
        this.assets = assets;
        this.codeFolder = codeFolder;
        this.saved = saved;
    }

    public static synchronized AutoStore get() {
        if (instance == null) instance = onRobot(AppUtil.getDefContext());
        return instance;
    }

    /**
     * The sim points this at the files on the PC
     */
    public static synchronized void use(AutoStore store) {
        instance = store;
    }

    private static AutoStore onRobot(Context context) {
        AssetManager manager = context.getAssets();
        Assets assets = new Assets() {
            @Override
            public String[] list(String folder) throws IOException {
                String[] names = manager.list(folder);
                return names == null ? new String[0] : names;
            }

            @Override
            public InputStream open(String path) throws IOException {
                return manager.open(path);
            }
        };
        return new AutoStore(assets, "auto", new File(AppUtil.FIRST_FOLDER, "auto"));
    }

    public Assets assets() {
        return assets;
    }

    public synchronized List<String> autoNames() {
        TreeSet<String> names = new TreeSet<>();
        if (codeFolder != null) {
            try {
                for (String file : assets.list(codeFolder + "/autos")) addName(names, file);
            } catch (IOException ignored) {
                // no autos in the code
            }
        }
        String[] files = new File(saved, "autos").list();
        if (files != null) for (String file : files) addName(names, file);
        return new ArrayList<>(names);
    }

    private static void addName(TreeSet<String> names, String file) {
        if (file.endsWith(".json")) names.add(file.substring(0, file.length() - 5));
    }

    public static String file(String autoName) {
        // it becomes a file name, nothing that could point somewhere else
        if (!autoName.matches("[A-Za-z0-9][A-Za-z0-9 _()'+-]{0,59}")) {
            throw new IllegalArgumentException("names can use letters, numbers, spaces and _ - ( ) ' +");
        }
        return "autos/" + autoName + ".json";
    }

    /**
     * The version that runs: the saved one if there is one
     */
    public synchronized String read(String file) throws IOException {
        File mine = new File(saved, file);
        if (mine.isFile()) {
            String edit = text(new FileInputStream(mine));
            if (!same(edit, readCode(file))) return edit;
            revert(file); // the code caught up (pulled and deployed), so stop covering it up
        }
        String code = readCode(file);
        if (code == null) throw new FileNotFoundException("no file called " + file);
        return code;
    }

    /**
     * The code's version, or null if the code doesn't have this file
     */
    public synchronized String readCode(String file) {
        if (codeFolder == null) return null;
        try {
            return text(assets.open(codeFolder + "/" + file));
        } catch (IOException e) {
            return null;
        }
    }

    public synchronized void save(String file, String text) throws IOException {
        String code = readCode(file);
        if (same(text, code)) {
            revert(file); // same as the code, no need for our own copy
            return;
        }
        File mine = new File(saved, file);
        // remember what the code said when this edit started, to notice if the code changes underneath it
        if (code != null && !mine.isFile()) write(base(file), code);
        write(mine, text);
    }

    /**
     * Throws away the saved copy: back to the code's version, or gone if the code doesn't have it
     */
    public synchronized void revert(String file) throws IOException {
        delete(new File(saved, file));
        if (codeFolder != null) delete(base(file));
    }

    /**
     * Saved on the robot and different from the code
     */
    public synchronized boolean isEdited(String file) {
        if (codeFolder == null || !new File(saved, file).isFile()) return false;
        try {
            return !same(text(new FileInputStream(new File(saved, file))), readCode(file));
        } catch (IOException e) {
            return false;
        }
    }

    /**
     * Edited on the robot, and since then the code's version changed too. The robot's one is still what runs
     */
    public synchronized boolean codeChangedUnderneath(String file) {
        if (!isEdited(file) || !base(file).isFile()) return false;
        String code = readCode(file);
        try {
            return code != null && !same(text(new FileInputStream(base(file))), code);
        } catch (IOException e) {
            return false;
        }
    }

    // git on Windows changes line endings, that isn't an edit
    private static boolean same(String a, String b) {
        return b != null && a.replace("\r", "").equals(b.replace("\r", ""));
    }

    private File base(String file) {
        return new File(saved, file + ".base");
    }

    private static void delete(File f) throws IOException {
        if (f.exists() && !f.delete()) throw new IOException("couldn't delete " + f);
    }

    // write beside it then swap, so a robot switched off halfway doesn't leave half a file
    private static void write(File target, String text) throws IOException {
        File folder = target.getParentFile();
        if (!folder.isDirectory() && !folder.mkdirs()) throw new IOException("couldn't make " + folder);
        File temp = new File(folder, target.getName() + ".tmp");
        try (FileOutputStream out = new FileOutputStream(temp)) {
            out.write(text.getBytes("UTF-8"));
            out.getFD().sync();
        }
        if (!temp.renameTo(target)) {
            delete(target); // Windows won't rename over a file
            if (!temp.renameTo(target)) throw new IOException("couldn't save " + target);
        }
    }

    private static String text(InputStream in) throws IOException {
        try (InputStream stream = in) {
            ByteArrayOutputStream bytes = new ByteArrayOutputStream();
            byte[] buffer = new byte[8192];
            int n;
            while ((n = stream.read(buffer)) > 0) bytes.write(buffer, 0, n);
            return bytes.toString("UTF-8");
        }
    }
}
