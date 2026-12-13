package frc.robot.subsystems.intake;

import static org.junit.jupiter.api.Assertions.*;

import com.google.gson.JsonParser;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.Test;

class RobotVisualTest {
  @Test
  void matchesExportedPivotsAndBinaryFiles() throws Exception {
    var root = Path.of("ascope", "Robot_8817");
    var cfg = JsonParser.parseString(Files.readString(root.resolve("config.json"))).getAsJsonObject();
    var parts = cfg.getAsJsonArray("components");
    var stowed = new RobotVisual().poses(0, 0);
    assertEquals(stowed.length, parts.size());
    for (int n = -1; n < parts.size(); n++) {
      var file = root.resolve(n < 0 ? "model.glb" : "model_" + n + ".glb");
      var data = ByteBuffer.wrap(Files.readAllBytes(file)).order(ByteOrder.LITTLE_ENDIAN);
      assertEquals(0x46546c67, data.getInt());
      assertEquals(2, data.getInt());
      assertEquals(data.capacity(), data.getInt());
      if (n < 0) continue;
      var offset = parts.get(n).getAsJsonObject().getAsJsonArray("zeroedPosition");
      assertEquals(-stowed[n].getX(), offset.get(0).getAsDouble(), 1e-8);
      assertEquals(-stowed[n].getY(), offset.get(1).getAsDouble(), 1e-8);
      assertEquals(-stowed[n].getZ(), offset.get(2).getAsDouble(), 1e-8);
    }
  }

  @Test
  void followsIntakeAndReturnsHoodToRest() {
    var model = new RobotVisual();
    assertEquals(0, model.poses(0.05, 0)[3].getX(), 1e-8);
    var parts = model.poses(Math.PI / 2, 0.5);
    assertEquals(IntakeIOSim.FRONT + IntakeIOSim.REACH, parts[1].getX(), 1e-8);
    assertEquals(0.09, parts[1].getZ(), 1e-8);
    assertEquals(0.18, parts[3].getX(), 1e-8);
    assertEquals(0.438, parts[4].getX(), 1e-8);
    assertEquals(-0.5, parts[4].getRotation().getY(), 1e-8);
    model.preview(true, true);
    for (int i = 0; i < 20; i++) model.step();
    assertEquals(Math.toRadians(-24), model.poses(0, 0)[6].getRotation().getY(), 1e-8);
    assertTrue(model.poses(0, 0)[5].getRotation().getAngle() > 0);
    model.preview(false, false);
    for (int i = 0; i < 20; i++) model.step();
    assertEquals(0, model.poses(0, 0)[6].getRotation().getAngle(), 1e-8);
  }
}
