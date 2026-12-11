package org.firstinspires.ftc.teamcode.autokit;

import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.IOException;
import java.io.InputStream;
import java.util.List;

import fi.iki.elonen.NanoHTTPD;

/**
 * The auto editor website, served by the robot (or the sim). Connect to the robot's wifi and open
 * http://192.168.43.1:8123. It only reads and writes auto files, nothing here can move the robot.
 *
 *   GET    /api/state              commands, shared.json, the list of autos
 *   GET    /api/auto?name=X        one auto file
 *   PUT    /api/auto?name=X        save it
 *   DELETE /api/auto?name=X        back to the code's version (or delete, if the code doesn't have it)
 *   GET    /api/shared             shared.json as written (state has it too, but shuffles the order)
 *   PUT    /api/shared             save shared.json
 *   DELETE /api/shared             back to the code's shared.json
 *   GET    /api/live               where the robot is right now
 *   GET    /api/export             every file, for tools/pull_autos.py
 *
 * Changes are only ever PUT or DELETE: a random web page open on the same computer can't send those here.
 */
public final class AutoServer extends NanoHTTPD {

    public static final int PORT = 8123;
    private static final String WEB_FOLDER = "autoeditor";
    private static final int MAX_BODY = 2_000_000;

    private static AutoServer running;

    private final AutoStore store;
    private final AutoCommands<?> commands;

    private AutoServer(String host, int port, AutoStore store, AutoCommands<?> commands) {
        super(host, port);
        this.store = store;
        this.commands = commands;
    }

    /**
     * Starts the website, stopping any older one
     *
     * @param host null for everyone on the network, "localhost" for only this computer
     */
    public static synchronized void start(String host, int port, AutoStore store, AutoCommands<?> commands)
            throws IOException {
        stopRunning();
        running = new AutoServer(host, port, store, commands);
        running.start(NanoHTTPD.SOCKET_READ_TIMEOUT, true);
    }

    public static synchronized void stopRunning() {
        if (running != null) running.stop();
        running = null;
    }

    @Override
    public Response serve(IHTTPSession session) {
        String uri = session.getUri();
        try {
            if (uri.startsWith("/api/")) return api(session, uri.substring(5));
            if (session.getMethod() != Method.GET) return error(Response.Status.METHOD_NOT_ALLOWED, "only GET");
            return page(uri);
        } catch (IllegalArgumentException e) {
            return error(Response.Status.BAD_REQUEST, e.getMessage());
        } catch (Exception e) {
            e.printStackTrace();
            return error(Response.Status.INTERNAL_ERROR, String.valueOf(e.getMessage()));
        }
    }

    private Response api(IHTTPSession session, String what) throws IOException, JSONException {
        Method method = session.getMethod();
        List<String> nameParam = session.getParameters().get("name");
        String name = nameParam == null ? "" : nameParam.get(0);

        if (what.equals("state") && method == Method.GET) return json(state());
        if (what.equals("live") && method == Method.GET) return json(AutoLive.json());
        if (what.equals("export") && method == Method.GET) return json(export());
        if (what.equals("auto")) {
            String file = AutoStore.file(name);
            if (method == Method.GET) return text("application/json; charset=UTF-8", store.read(file));
            if (method == Method.PUT) {
                String body = body(session);
                JSONObject auto = parse(body);
                store.save(file, body);
                return json(new JSONObject().put("problems", new JSONArray(problems(auto, shared()))));
            }
            if (method == Method.DELETE) {
                store.revert(file);
                return json(new JSONObject());
            }
        }
        if (what.equals("shared")) {
            if (method == Method.GET) return text("application/json; charset=UTF-8", store.read(AutoStore.SHARED));
            if (method == Method.PUT) {
                String body = body(session);
                parse(body);
                store.save(AutoStore.SHARED, body);
                return json(new JSONObject());
            }
            if (method == Method.DELETE) {
                store.revert(AutoStore.SHARED);
                return json(new JSONObject());
            }
        }
        return error(Response.Status.NOT_FOUND, "nothing here");
    }

    private JSONObject state() throws IOException, JSONException {
        JSONObject shared = shared();
        JSONArray autos = new JSONArray();
        for (String name : store.autoNames()) {
            String file = AutoStore.file(name);
            JSONObject entry = new JSONObject().put("name", name)
                    .put("inCode", store.readCode(file) != null)
                    .put("edited", store.isEdited(file))
                    .put("codeChanged", store.codeChangedUnderneath(file));
            try {
                entry.put("problems", new JSONArray(problems(new JSONObject(store.read(file)), shared)));
            } catch (JSONException e) {
                entry.put("problems", new JSONArray().put("the file is broken: " + e.getMessage()));
            }
            autos.put(entry);
        }
        return commands.describe()
                .put("autos", autos)
                .put("shared", shared)
                .put("sharedEdited", store.isEdited(AutoStore.SHARED))
                .put("sharedCodeChanged", store.codeChangedUnderneath(AutoStore.SHARED));
    }

    private JSONObject export() throws IOException, JSONException {
        JSONObject files = new JSONObject().put(AutoStore.SHARED, store.read(AutoStore.SHARED));
        for (String name : store.autoNames()) files.put(AutoStore.file(name), store.read(AutoStore.file(name)));
        return new JSONObject().put("files", files);
    }

    private JSONObject shared() throws IOException, JSONException {
        return new JSONObject(store.read(AutoStore.SHARED));
    }

    private List<String> problems(JSONObject auto, JSONObject shared) {
        return new AutoBuilder<>(commands, auto, shared, false).check();
    }

    private static JSONObject parse(String body) {
        try {
            return new JSONObject(body);
        } catch (JSONException e) {
            throw new IllegalArgumentException("that isn't JSON, nothing was saved");
        }
    }

    private static String body(IHTTPSession session) throws IOException {
        String header = session.getHeaders().get("content-length");
        int length = header == null ? 0 : Integer.parseInt(header.trim());
        if (length <= 0 || length > MAX_BODY) throw new IllegalArgumentException("nothing sent, or far too much");
        byte[] bytes = new byte[length];
        InputStream in = session.getInputStream();
        int read = 0;
        while (read < length) {
            int n = in.read(bytes, read, length - read);
            if (n < 0) throw new IOException("the connection dropped partway");
            read += n;
        }
        return new String(bytes, "UTF-8");
    }

    private Response page(String uri) {
        String path = uri.equals("/") ? "/index.html" : uri;
        if (path.contains("..")) return error(Response.Status.NOT_FOUND, "nothing here");
        try {
            InputStream in = store.assets().open(WEB_FOLDER + path);
            return newChunkedResponse(Response.Status.OK, mimeType(path), in);
        } catch (IOException e) {
            return error(Response.Status.NOT_FOUND, "nothing here");
        }
    }

    private static String mimeType(String path) {
        if (path.endsWith(".html")) return "text/html; charset=UTF-8";
        if (path.endsWith(".js")) return "text/javascript; charset=UTF-8";
        if (path.endsWith(".css")) return "text/css; charset=UTF-8";
        if (path.endsWith(".json")) return "application/json; charset=UTF-8";
        if (path.endsWith(".webmanifest")) return "application/manifest+json";
        if (path.endsWith(".svg")) return "image/svg+xml";
        if (path.endsWith(".png")) return "image/png";
        if (path.endsWith(".webp")) return "image/webp";
        if (path.endsWith(".ico")) return "image/x-icon";
        if (path.endsWith(".woff2")) return "font/woff2";
        return "application/octet-stream";
    }

    private static Response json(JSONObject o) {
        return text("application/json; charset=UTF-8", o.toString());
    }

    private static Response text(String type, String body) {
        Response r = newFixedLengthResponse(Response.Status.OK, type, body);
        r.addHeader("Cache-Control", "no-store");
        return r;
    }

    private static Response error(Response.IStatus status, String message) {
        return newFixedLengthResponse(status, "text/plain; charset=UTF-8", message);
    }
}
