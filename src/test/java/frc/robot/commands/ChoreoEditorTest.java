package frc.robot.commands;

import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonParser;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.Filesystem;
import java.nio.file.Files;
import java.util.List;
import org.junit.jupiter.api.Test;

class ChoreoEditorTest {
  @Test
  void readsProjectAndGeneratedRoutesFromEditorFolder() throws Exception {
    assertTrue(HAL.initialize(500, 0));
    var folder = Filesystem.getDeployDirectory().toPath().resolve("choreo/8817");
    var project = JsonParser.parseString(Files.readString(folder.resolve("8817.chor"))).getAsJsonObject();
    assertEquals("Swerve", project.get("type").getAsString());
    try (var paths = Files.newDirectoryStream(folder, "Auto*.traj")) {
      for (var file : paths) {
        var doc = JsonParser.parseString(Files.readString(file)).getAsJsonObject();
        var samples = doc.getAsJsonObject("trajectory").getAsJsonArray("samples");
        if (samples.size() == 0) continue;
        // Choreo's animation slider reads snapshot.waypoints for every nonempty preview.
        var snapshot = doc.get("snapshot");
        assertTrue(snapshot != null && snapshot.isJsonObject(), file + " needs a preview snapshot");
        var points = snapshot.getAsJsonObject().getAsJsonArray("waypoints");
        assertNotNull(points, file.toString());
        assertTrue(points.size() >= 2, file.toString());
        assertEquals(doc.getAsJsonObject("trajectory").getAsJsonArray("waypoints").size(),
            points.size(), file.toString());
        for (var point : points) {
          for (String key : List.of("x", "y", "heading")) {
            assertTrue(point.getAsJsonObject().getAsJsonPrimitive(key).isNumber(), file + " " + key);
          }
        }
        String name = file.getFileName().toString().replaceFirst("[.]traj$", "");
        var leg = RefinedAuto.prepare(List.of("8817/" + name), true).get(0);
        double duration = samples.get(samples.size() - 1).getAsJsonObject().get("t").getAsDouble();
        assertEquals(duration, leg.timing().duration(), 1e-8);
        assertTrue(duration > 0);
        System.out.printf("EDITOR %s duration=%.3f samples=%d%n", name, duration, samples.size());
      }
    }
  }
}
