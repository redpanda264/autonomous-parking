"""Fill E1, E4, E9, E10, F4 through F8, and F10, plus selected and random bays."""

import argparse
import json
from pathlib import Path
import random
import sys

import carla

if __package__:
    from .connection_config import load_connection_config
else:
    from connection_config import load_connection_config


LAYOUT_PATH = Path(__file__).resolve().parents[1] / "parking" / "parking_slots.json"
LEGACY_ROLE_NAME = "parking_slot_test"
ROLE_NAME_PREFIX = f"{LEGACY_ROLE_NAME}_"
REQUIRED_SLOTS = {
    "E1", "E4", "E9", "E10",
    "F4", "F5", "F6", "F7", "F8", "F10",
}
OCCUPIED_SLOTS = {
    "F1", "F2", "F9",
    "E5", "E6", "E7",
    "D1", "D6",
    "C3", "C6", "C9", "C10",
    "B3",
    "A1", "A2", "A9", "A10",
}

# Compact cars for the mapped bays, which are about five meters deep.
VEHICLE_MODELS = {
    "vehicle.audi.a2",
    "vehicle.audi.tt",
    "vehicle.citroen.c3",
    "vehicle.mini.cooper_s",
    "vehicle.mini.cooper_s_2021",
    "vehicle.nissan.micra",
    "vehicle.seat.leon",
}


def vehicle_bounds(vehicle):
    vertices = vehicle.bounding_box.get_world_vertices(vehicle.get_transform())
    return (
        min(vertex.x for vertex in vertices),
        max(vertex.x for vertex in vertices),
        min(vertex.y for vertex in vertices),
        max(vertex.y for vertex in vertices),
    )


def slot_overlaps_vehicle(slot, bounds):
    # Town05's mapped bays face along the X axis at yaw 0 or 180.
    min_x, max_x, min_y, max_y = bounds
    half_depth = slot["depth"] / 2
    half_width = slot["width"] / 2
    return (
        min_x < slot["x"] + half_depth
        and max_x > slot["x"] - half_depth
        and min_y < slot["y"] + half_width
        and max_y > slot["y"] - half_width
    )


def spawn_in_slots(world, slots, blueprints, limit):
    spawned = 0
    for name, slot in slots:
        if spawned == limit:
            break
        role_name = f"{ROLE_NAME_PREFIX}{name}"
        transform = carla.Transform(
            carla.Location(x=slot["x"], y=slot["y"], z=0.5),
            carla.Rotation(yaw=slot["yaw_deg"]),
        )
        for blueprint in random.sample(blueprints, len(blueprints)):
            blueprint.set_attribute("role_name", role_name)
            vehicle = world.try_spawn_actor(blueprint, transform)
            if vehicle is None:
                continue
            vehicle.apply_control(carla.VehicleControl(hand_brake=True))
            print(f"Parked {vehicle.type_id} as {role_name} (ID {vehicle.id}).")
            spawned += 1
            break
    return spawned


def respawn_vehicles(world, count, full_rows=()):
    map_name = world.get_map().name
    if map_name.rsplit("/", 1)[-1] != "Town05":
        raise ValueError(f"Load Town05 before running this script. Current map is {map_name}.")

    layout = json.loads(LAYOUT_PATH.read_text(encoding="utf-8"))["parking_slots"]
    slots = []
    for slot in layout:
        name = slot["id"].removeprefix("row_").replace("-", "")
        if name not in OCCUPIED_SLOTS:
            slots.append((name, slot))
    if not 1 <= count <= len(slots):
        raise ValueError(f"Request between 1 and {len(slots)} test vehicles.")
    random_count = min(count, sum(
        name not in REQUIRED_SLOTS and name[0] not in full_rows for name, _ in slots
    ))

    blueprints = [
        blueprint for blueprint in world.get_blueprint_library().filter("vehicle.*")
        if blueprint.id in VEHICLE_MODELS
    ]
    if not blueprints:
        raise RuntimeError("No suitable parking vehicle blueprints are available.")

    occupied_bounds = []
    removed = 0
    for vehicle in world.get_actors().filter("vehicle.*"):
        role_name = vehicle.attributes.get("role_name", "")
        if role_name == LEGACY_ROLE_NAME or role_name.startswith(ROLE_NAME_PREFIX):
            if not vehicle.destroy():
                raise RuntimeError(f"Could not remove test vehicle {vehicle.id}.")
            removed += 1
        else:
            occupied_bounds.append(vehicle_bounds(vehicle))
    print(f"Removed {removed} previous test vehicle(s).")

    required_slots = []
    full_slots = []
    random_slots = []
    for name, slot in slots:
        if any(slot_overlaps_vehicle(slot, bounds) for bounds in occupied_bounds):
            if name in REQUIRED_SLOTS:
                print(f"Required bay {name} is already occupied.")
            continue
        if name in REQUIRED_SLOTS:
            required_slots.append((name, slot))
        elif name[0] in full_rows:
            full_slots.append((name, slot))
        else:
            random_slots.append((name, slot))

    required_spawned = spawn_in_slots(world, required_slots, blueprints, len(required_slots))
    if required_spawned != len(required_slots):
        print(f"Filled {required_spawned} of {len(required_slots)} required free bay(s).", file=sys.stderr)

    full_spawned = spawn_in_slots(world, full_slots, blueprints, len(full_slots))
    if full_rows:
        rows = ", ".join(sorted(full_rows))
        print(f"Filled {full_spawned} of {len(full_slots)} free bay(s) in rows {rows}.")

    random.shuffle(random_slots)
    random_spawned = spawn_in_slots(world, random_slots, blueprints, random_count)
    if random_count:
        print(f"Spawned {random_spawned} of {random_count} planned random test vehicle(s).")

    return (
        required_spawned == len(required_slots)
        and full_spawned == len(full_slots)
        and random_spawned == random_count
    )


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "rows", nargs="*", type=str.upper, metavar="ROW",
        help="rows to fill with cars (any of A B C D E F)",
    )
    parser.add_argument(
        "--count", type=int, default=5,
        help="number of extra random cars to spawn outside the selected rows (default 5)",
    )
    args = parser.parse_intermixed_args()
    if args.count < 1:
        parser.error("--count must be at least 1")
    full_rows = set(args.rows)
    invalid_rows = full_rows - set("ABCDEF")
    if invalid_rows:
        parser.error(f"Choose row letters A through F. Invalid rows {', '.join(sorted(invalid_rows))}.")

    try:
        host, port = load_connection_config()
        client = carla.Client(host, port)
        client.set_timeout(10.0)
        success = respawn_vehicles(client.get_world(), args.count, full_rows)
    except (OSError, RuntimeError, ValueError) as error:
        print(f"Could not refresh test vehicles. {error}", file=sys.stderr)
        return 1
    return int(not success)


if __name__ == "__main__":
    raise SystemExit(main())
