package org.firstinspires.ftc.teamcode.autokit;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.net.JarURLConnection;
import java.net.URL;
import java.util.ArrayList;
import java.util.Enumeration;
import java.util.List;
import java.util.jar.JarEntry;
import java.util.jar.JarFile;

/**
 * Finds the classes in the team's code, so the editor can offer your Commands without anyone listing them.
 * On the robot that's the app's dex files, in the sim it's the compiled classes on the classpath.
 */
final class ClassScan {

    private ClassScan() {}

    /**
     * Every class in this package (and below). Loaded without running anything in them
     */
    static List<Class<?>> find(String packagePrefix) {
        List<String> names;
        try {
            names = fromDex(packagePrefix);
        } catch (Throwable notOnTheRobot) {
            names = fromClasspath(packagePrefix);
        }
        List<Class<?>> classes = new ArrayList<>();
        ClassLoader loader = ClassScan.class.getClassLoader();
        for (String name : names) {
            try {
                classes.add(Class.forName(name, false, loader)); // false: don't run static setup
            } catch (Throwable broken) {
                // a class that can't load isn't one anyone can use
            }
        }
        return classes;
    }

    @SuppressWarnings("deprecation") // the only way to list an app's classes before Android 8, and it still works
    private static List<String> fromDex(String prefix) throws Exception {
        String apk = AppUtil.getDefContext().getPackageCodePath();
        List<String> names = new ArrayList<>();
        dalvik.system.DexFile dex = new dalvik.system.DexFile(apk);
        try {
            Enumeration<String> all = dex.entries();
            while (all.hasMoreElements()) {
                String name = all.nextElement();
                if (name.startsWith(prefix) && name.indexOf('$') < 0) names.add(name);
            }
        } finally {
            dex.close();
        }
        return names;
    }

    private static List<String> fromClasspath(String prefix) {
        List<String> names = new ArrayList<>();
        String path = prefix.replace('.', '/');
        try {
            Enumeration<URL> roots = ClassScan.class.getClassLoader().getResources(path);
            while (roots.hasMoreElements()) {
                URL url = roots.nextElement();
                if (url.getProtocol().equals("file")) {
                    File folder = new File(url.toURI());
                    walk(folder, prefix, names);
                } else if (url.getProtocol().equals("jar")) {
                    JarFile jar = ((JarURLConnection) url.openConnection()).getJarFile();
                    Enumeration<JarEntry> entries = jar.entries();
                    while (entries.hasMoreElements()) {
                        String entry = entries.nextElement().getName();
                        if (entry.startsWith(path) && entry.endsWith(".class") && entry.indexOf('$') < 0) {
                            names.add(entry.substring(0, entry.length() - 6).replace('/', '.'));
                        }
                    }
                }
            }
        } catch (Exception e) {
            System.err.println("AutoEditor: couldn't list the classes: " + e);
        }
        return names;
    }

    private static void walk(File folder, String packageName, List<String> names) {
        File[] files = folder.listFiles();
        if (files == null) return;
        for (File f : files) {
            if (f.isDirectory()) {
                walk(f, packageName + "." + f.getName(), names);
            } else if (f.getName().endsWith(".class") && f.getName().indexOf('$') < 0) {
                names.add(packageName + "." + f.getName().substring(0, f.getName().length() - 6));
            }
        }
    }
}
