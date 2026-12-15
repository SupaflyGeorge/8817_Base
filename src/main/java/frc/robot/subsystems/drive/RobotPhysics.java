package frc.robot.subsystems.drive;

/** Offseason estimates for 8817. Replace with measured values before competition. */
public final class RobotPhysics {
  private RobotPhysics() {}

  // Includes battery and bumpers. Midpoint of 125 to 130 lb.
  public static final double MASS_KG = 127.5 * 0.45359237;
  // Dumper Bot_OS_26 STEP: nominal 25 x 30 in frame plus 3.75 in bumpers per side.
  public static final double LENGTH_X_METERS = 32.5 * 0.0254;
  public static final double WIDTH_Y_METERS = 37.5 * 0.0254;

  // Uniform rectangle about its center. Swapping X and Y preserves yaw inertia.
  public static final double YAW_INERTIA_KG_M2 =
      MASS_KG * (LENGTH_X_METERS * LENGTH_X_METERS + WIDTH_Y_METERS * WIDTH_Y_METERS) / 12.0;

  // Template placeholder until SDS Spike Grip traction is measured on carpet.
  public static final double WHEEL_COF = 1.2;
}
