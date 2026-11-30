import carla
import pygame
import math

# ---------------------------------------------------------
# Connect to CARLA
# ---------------------------------------------------------
client = carla.Client('localhost', 2000)
client.set_timeout(10.0)

world = client.get_world()

vehicle_blueprints = list(world.get_blueprint_library().filter('vehicle.*'))
if not vehicle_blueprints:
    raise RuntimeError("No vehicle blueprints are available in this CARLA world.")

vehicle_blueprint = next(
    (bp for bp in vehicle_blueprints if bp.id == 'vehicle.tesla.model3'),
    vehicle_blueprints[0]
)

# ---------------------------------------------------------
# Pygame setup
# ---------------------------------------------------------
pygame.init()

screen = pygame.display.set_mode((760, 300))
pygame.display.set_caption("CARLA Coordinate and Yaw Picker")

clock = pygame.time.Clock()
font = pygame.font.SysFont("Arial", 20)

# ---------------------------------------------------------
# Starting position and heading of the point
# ---------------------------------------------------------
x = -29.2
y = -24.4
z = 0.0
yaw = 0.0

step = 0.1
yaw_step = 1.0  # Degrees per frame while holding Left/Right.
spawn_height = 0.5  # Extra height above selected Z for ground clearance.
status = "Ready. Focus this window to use the keyboard controls."

running = True

while running:

    # -----------------------------------------------------
    # Keyboard events
    # -----------------------------------------------------
    for event in pygame.event.get():

        if event.type == pygame.QUIT:
            running = False

        if event.type == pygame.KEYDOWN:

            if event.key == pygame.K_ESCAPE:
                running = False

            # Print the selected coordinate and heading.
            elif event.key == pygame.K_SPACE:
                print("\nSelected coordinate and yaw:")
                print(f"x = {x:.2f}")
                print(f"y = {y:.2f}")
                print(f"z = {z:.2f}")
                print(f"yaw = {yaw:.1f} degrees")

            # Each press attempts to spawn one new vehicle.
            elif event.key == pygame.K_r:
                spawn_transform = carla.Transform(
                    carla.Location(x=x, y=y, z=z + spawn_height),
                    carla.Rotation(yaw=yaw)
                )
                vehicle = world.try_spawn_actor(vehicle_blueprint, spawn_transform)
                if vehicle is None:
                    status = "Spawn blocked. Move the point or adjust Z, then press R again."
                else:
                    status = f"Spawned vehicle {vehicle.id} at yaw {yaw:.1f} degrees."
                    print(
                        f"\nSpawned {vehicle.type_id} (id={vehicle.id}): "
                        f"x={x:.2f}, y={y:.2f}, z={z + spawn_height:.2f}, "
                        f"yaw={yaw:.1f} degrees"
                    )
                print(status)

    if not running:
        break

    # -----------------------------------------------------
    # Hold keys to move the point or select yaw
    # -----------------------------------------------------
    keys = pygame.key.get_pressed()

    if keys[pygame.K_w]:
        x += step

    if keys[pygame.K_s]:
        x -= step

    if keys[pygame.K_a]:
        y -= step

    if keys[pygame.K_d]:
        y += step

    if keys[pygame.K_q]:
        z += step

    if keys[pygame.K_e]:
        z -= step

    if keys[pygame.K_LEFT]:
        yaw -= yaw_step

    if keys[pygame.K_RIGHT]:
        yaw += yaw_step

    yaw %= 360.0

    # -----------------------------------------------------
    # Draw the selected point and heading in CARLA
    # -----------------------------------------------------
    location = carla.Location(x=x, y=y, z=z)

    world.debug.draw_point(
        location,
        size=0.15,
        color=carla.Color(r=255, g=0, b=0),
        life_time=0.1
    )

    arrow_start = location + carla.Location(z=0.2)
    yaw_radians = math.radians(yaw)
    arrow_end = arrow_start + carla.Location(
        x=2.0 * math.cos(yaw_radians),
        y=2.0 * math.sin(yaw_radians)
    )
    world.debug.draw_arrow(
        arrow_start,
        arrow_end,
        thickness=0.05,
        arrow_size=0.15,
        color=carla.Color(r=0, g=255, b=0),
        life_time=0.1
    )

    world.debug.draw_string(
        location + carla.Location(z=0.3),
        f"({x:.2f}, {y:.2f}, {z:.2f}) yaw={yaw:.1f}",
        draw_shadow=True,
        color=carla.Color(r=255, g=255, b=0),
        life_time=0.1
    )

    # -----------------------------------------------------
    # Display instructions and spawn feedback
    # -----------------------------------------------------
    screen.fill((30, 30, 30))

    lines = [
        f"X: {x:.2f}   Y: {y:.2f}   Z: {z:.2f}   Yaw: {yaw:.1f} degrees",
        "W/S = X   A/D = Y   Q/E = Z",
        "Left/Right = yaw   R = spawn vehicle",
        f"Vehicle spawn Z = selected Z + {spawn_height:.1f} m",
        "SPACE = print position/yaw   ESC = quit (vehicles stay)",
        status
    ]
    for index, line in enumerate(lines):
        text = font.render(line, True, (255, 255, 255))
        screen.blit(text, (20, 25 + index * 40))

    pygame.display.flip()
    clock.tick(30)

pygame.quit()
