import carla

if __package__:
    from .connection_config import load_connection_config
else:
    from connection_config import load_connection_config


def corners_to_rectangle(corner1, corner2, yaw=0.0):
    """
    this is the same function as the one in a_star.py
    """
    (x1, y1), (x2, y2) = corner1, corner2
    return (x1 + x2) / 2.0, (y1 + y2) / 2.0, abs(x2 - x1), abs(y2 - y1), yaw

host, port = load_connection_config()
client = carla.Client(host, port)
client.set_timeout(10.0)

world = client.get_world()

spectator = world.get_spectator()
print(f"Spectator Coordinates: {spectator.get_transform()}")

parking_spots = ( # these are hardcoded bounding boxes that represent the parking spots FROM RIGHT TO LEFT, facing the colored boxes
    corners_to_rectangle((-0.2,-13.8),(13.6,-46.5)),
    corners_to_rectangle((-16.5,-13.8),(-2.3,-46.5)),
    corners_to_rectangle((-32.5,-13.8),(-19.5,-46.5)))

world.debug.clear_debug_shape()
for cx, cy, L, W, yaw in parking_spots: # draws bounding boxes for spots
    world.debug.draw_box(carla.BoundingBox(carla.Location(cx, cy, 1.0), carla.Vector3D(L / 2, W / 2, 1.0)),
                            carla.Rotation(yaw=yaw), 0.05, carla.Color(255, 0, 0), life_time=30.0)


