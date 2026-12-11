package sim;

import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertFalse;
import static org.junit.jupiter.api.Assertions.assertTrue;

import org.firstinspires.ftc.teamcode.auto.RobotAutoEditor;
import org.firstinspires.ftc.teamcode.autokit.AutoServer;
import org.firstinspires.ftc.teamcode.autokit.AutoStore;
import org.json.JSONArray;
import org.json.JSONObject;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

import java.io.File;
import java.net.URI;
import java.net.http.HttpClient;
import java.net.http.HttpRequest;
import java.net.http.HttpResponse;
import java.nio.file.Files;

/**
 * Autos made in the web editor, and the editor's server.
 */
class AutoEditorTest extends SimTest {

    private static final String SERVER = "http://localhost:" + AutoServer.PORT;
    private final HttpClient http = HttpClient.newHttpClient();

    @Test
    void crossMapDrivesItsPathsAndParks(@TempDir File saved) throws Exception {
        try (SimHarness sim = new SimHarness()) {
            // the real start is right against the wall, where the sim's slightly bigger robot gets shoved off
            AutoStore.use(SimAutos.store("auto", saved));
            JSONObject shared = new JSONObject(AutoStore.get().read(AutoStore.SHARED));
            shared.getJSONObject("points").getJSONObject("Start").put("y", 11);
            shared.getJSONObject("points").getJSONObject("Wall grab").put("y", 11);
            AutoStore.get().save(AutoStore.SHARED, shared.toString());

            sim.init("Cross Map Red");
            assertTrue(sim.telemetryLines().contains("Cross Map for RED, start at (38, 11) 180 deg"),
                    "INIT should say what's about to run: " + sim.telemetryLines());
            sim.start();
            assertTrue(sim.waitUntil(() -> Math.hypot(sim.physics.x - 10, sim.physics.y - 125) < 8, 45),
                    String.format("should end parked at (10, 125), robot at (%.1f, %.1f)", sim.physics.x, sim.physics.y));
        }
    }

    @Test
    void savingInTheEditorChangesTheNextRun(@TempDir File saved) throws Exception {
        try (SimHarness sim = new SimHarness()) {
            AutoStore.use(SimAutos.store("auto", saved)); // like the robot: the code's copy, edits saved apart
            RobotAutoEditor.start();
            try {
                JSONObject state = new JSONObject(get("/api/state"));
                assertTrue(state.getJSONArray("commands").length() > 0, "the editor needs the command list");
                JSONArray autos = state.getJSONArray("autos");
                for (int i = 0; i < autos.length(); i++) {
                    JSONObject auto = autos.getJSONObject(i);
                    assertEquals("[]", auto.getJSONArray("problems").toString(), auto.getString("name"));
                }

                // move the start point
                JSONObject shared = new JSONObject(get("/api/export")).getJSONObject("files");
                JSONObject edited = new JSONObject(shared.getString("shared.json"));
                edited.getJSONObject("points").getJSONObject("Start").put("x", 50);
                assertEquals(200, send("PUT", "/api/shared", edited.toString()));
                sim.init("Cross Map Red");
                assertTrue(sim.telemetryLines().contains("Cross Map for RED, start at (50, 9) 180 deg"),
                        "the next run should use the saved point: " + sim.telemetryLines());

                // saving while it sits in INIT is picked up too
                edited.getJSONObject("points").getJSONObject("Start").put("x", 44);
                assertEquals(200, send("PUT", "/api/shared", edited.toString()));
                assertTrue(sim.waitUntil(() -> sim.telemetryLines()
                        .contains("Cross Map for RED, start at (44, 9) 180 deg"), 4), "" + sim.telemetryLines());

                // an edit that breaks it: the code's version runs, and says so
                assertEquals(200, send("PUT", "/api/auto?name=Cross%20Map",
                        "{\"startPoint\":{\"x\":1,\"y\":1},\"lines\":[],\"routine\":[{\"type\":\"command\",\"name\":\"nope\"}]}"));
                sim.stop();
                sim.init("Cross Map Red");
                assertTrue(sim.telemetryLines().contains("Running the version from the code instead"),
                        "" + sim.telemetryLines());
                sim.stop();

                // back to the code's version
                assertEquals(200, send("DELETE", "/api/auto?name=Cross%20Map", null));
                assertEquals(200, send("DELETE", "/api/shared", null));
                sim.init("Cross Map Red");
                assertTrue(sim.telemetryLines().contains("Cross Map for RED, start at (38, 9) 180 deg"),
                        "" + sim.telemetryLines());

                assertEquals(400, send("PUT", "/api/auto?name=..%2F..%2Fevil", "{}"), "no writing outside the folder");
                assertEquals(400, send("PUT", "/api/shared", "not json"));
            } finally {
                AutoServer.stopRunning();
            }
        }
    }

    @Test
    void theEditorFindsSubsystemCallsAndCommandsByItself(@TempDir File saved) throws Exception {
        try (SimHarness sim = new SimHarness()) {
            AutoStore.use(SimAutos.store("auto", saved));
            RobotAutoEditor.start();
            try {
                JSONObject found = new JSONObject(get("/api/state")).getJSONObject("discovered");
                assertTrue(callsOf(found, "intake").contains("setIntaking(boolean)"), "" + callsOf(found, "intake"));
                assertTrue(callsOf(found, "hood").contains("setPositions(double,double)"), "" + callsOf(found, "hood"));
                assertTrue(!callsOf(found, "hood").contains("periodic()"), "lifecycle methods aren't actions");
                JSONArray commands = found.getJSONArray("commands");
                boolean hive = false;
                for (int i = 0; i < commands.length(); i++) {
                    hive |= commands.getJSONObject(i).getString("name").equals("WaitForHiveTipCommand");
                }
                assertTrue(hive, "Command classes are found too: " + commands);

                String start = "\"startPoint\":{\"x\":40,\"y\":12,\"headingDeg\":180},\"lines\":[],";
                // a call that isn't there is reported
                String bad = "{" + start + "\"routine\":[{\"type\":\"call\",\"target\":\"intake\",\"method\":\"fly()\"}]}";
                JSONObject reply = new JSONObject(post("/api/auto?name=Cross%20Map", bad));
                assertEquals(1, reply.getJSONArray("problems").length(), "" + reply);

                // and good ones run: the hoods move, the turret aims, a command class runs
                String good = "{" + start + "\"routine\":["
                        + "{\"type\":\"call\",\"target\":\"hood\",\"method\":\"setPositions(double,double)\",\"args\":[0.61,0.33]},"
                        + "{\"type\":\"call\",\"target\":\"turret\",\"method\":\"aimAtRobotRelative(double)\",\"args\":[25]},"
                        + "{\"type\":\"run\",\"command\":\"WaitForHiveTipCommand\",\"args\":[300]}]}";
                reply = new JSONObject(post("/api/auto?name=Cross%20Map", good));
                assertEquals(0, reply.getJSONArray("problems").length(), "" + reply);
                sim.init("Cross Map Red");
                sim.start();
                assertTrue(sim.waitUntil(() -> Math.abs(sim.world.servo("pollenHoodServo").lastSet - 0.61) < 1e-6, 5),
                        "the hood call should have run");
            } finally {
                AutoServer.stopRunning();
            }
        }
    }

    private static String callsOf(JSONObject found, String subsystem) throws Exception {
        JSONArray subs = found.getJSONArray("subsystems");
        for (int i = 0; i < subs.length(); i++) {
            if (!subs.getJSONObject(i).getString("name").equals(subsystem)) continue;
            JSONArray calls = subs.getJSONObject(i).getJSONArray("calls");
            StringBuilder all = new StringBuilder();
            for (int j = 0; j < calls.length(); j++) all.append(calls.getJSONObject(j).getString("method")).append(' ');
            return all.toString();
        }
        return "";
    }

    private String post(String path, String body) throws Exception {
        HttpResponse<String> r = http.send(HttpRequest.newBuilder(URI.create(SERVER + path))
                .PUT(HttpRequest.BodyPublishers.ofString(body)).build(), HttpResponse.BodyHandlers.ofString());
        assertEquals(200, r.statusCode(), r.body());
        return r.body();
    }

    @Test
    void aRobotEditStopsCoveringTheCodeOnceTheCodeCatchesUp(@TempDir File saved) throws Exception {
        AutoStore store = SimAutos.store("auto", saved);
        String code = store.readCode(AutoStore.SHARED);
        store.save(AutoStore.SHARED, code.replace("144", "145"));
        assertTrue(store.isEdited(AutoStore.SHARED));

        // as if it was pulled, committed and deployed (git on Windows changes the line endings)
        File mine = new File(saved, AutoStore.SHARED);
        Files.writeString(mine.toPath(), code.replace("\r", "").replace("\n", "\r\n"));
        assertFalse(store.isEdited(AutoStore.SHARED));
        store.read(AutoStore.SHARED);
        assertFalse(mine.exists(), "the saved copy should be gone, so later code changes get through");
    }

    private String get(String path) throws Exception {
        HttpResponse<String> r = http.send(HttpRequest.newBuilder(URI.create(SERVER + path)).build(),
                HttpResponse.BodyHandlers.ofString());
        assertEquals(200, r.statusCode(), path + ": " + r.body());
        return r.body();
    }

    private int send(String method, String path, String body) throws Exception {
        HttpRequest request = HttpRequest.newBuilder(URI.create(SERVER + path))
                .method(method, body == null ? HttpRequest.BodyPublishers.noBody()
                        : HttpRequest.BodyPublishers.ofString(body))
                .build();
        return http.send(request, HttpResponse.BodyHandlers.ofString()).statusCode();
    }
}
