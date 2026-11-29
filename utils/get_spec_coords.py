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
        corners_to_rectangle((0.0,-14.0),(13.6,-46.5)),
        corners_to_rectangle((-17.0,-14.0),(-2.0,-46.5)),
        corners_to_rectangle((-33.0,-14.0),(-18.9,-46.5)))

for cx, cy, L, W, yaw in parking_spots: # draws bounding boxes for spots
    world.debug.draw_box(carla.BoundingBox(carla.Location(cx, cy, 0.5), carla.Vector3D(L / 2, W / 2, 0.5)),
                            carla.Rotation(yaw=yaw), 0.05, carla.Color(255, 0, 0), life_time=60.0)