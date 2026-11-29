import carla
import time
from parking.navigation_controller import NavigationController
from parking.setup import setup
from parking.controller import Controller
from parking.target import get_parking_target

def main():
    # call setup script and get necessary actor references
    try:
        client, world, ego, spectator, spawned_vehicles = setup()
    except Exception as e:
        print(f"Setup failed: {e}")
        return

    world.wait_for_tick()
    navigation_controller = NavigationController(ego, world)

    first_target = get_parking_target()
    if first_target is None:
        raise RuntimeError("No open parking target for the first ego")
    first_slot_id = first_target["slot_id"]

    world.wait_for_tick()

    # navigation logic loop
    try:
        while True:
            if(navigation_controller.control()):
                break # transition to parking controller
            world.wait_for_tick()   
    except KeyboardInterrupt:
        print("Stopping...")
        # destroy actors, stop navigation script
        ego.destroy()
        for vehicle in spawned_vehicles:
            vehicle.destroy()
        print("Actors destroyed")
    
    
    parking_controller = Controller(ego, world)
    world.wait_for_tick()

    # parking logic loop
    try:
        while True:
            if(parking_controller.control()):
                break # transition to next stage or end
            world.wait_for_tick()
    except KeyboardInterrupt:
        print("Stopping...")
        # destroy actors, stop parking script
        ego.destroy()
        for vehicle in spawned_vehicles:
            vehicle.destroy()
        print("Actors destroyed")


    # wait for the parking monitor to register the first occupied spot - spawn ego vehicle 2
    deadline = time.monotonic() + 15.0
    while True:
        world.wait_for_tick()
        next_target = get_parking_target()

        if next_target is None:
            print("No open parking target remains.")
            return
        if next_target["slot_id"] != first_slot_id:
            break
        if time.monotonic() >= deadline:
            raise TimeoutError("Monitor did not report the first parking spot occupied")

    ego_bp = world.get_blueprint_library().find("vehicle.tesla.model3")
    ego_bp.set_attribute("role_name", "hero_2")
    start_transform = carla.Transform(
        carla.Location(x=12, y=-12.4, z=0.5),
        carla.Rotation(yaw=180),
    )
    ego2 = world.try_spawn_actor(ego_bp, start_transform)
    if ego2 is None:
        raise RuntimeError("Could not spawn the second ego at the starting area")

    navigation_controller = NavigationController(ego2, world)
    while not navigation_controller.control():
        world.wait_for_tick()

    parking_controller = Controller(ego2, world)
    while not parking_controller.control():
        world.wait_for_tick()

# run main loop when file is executed directly
if __name__ == "__main__":
    main()
