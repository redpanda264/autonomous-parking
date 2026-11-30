import carla

client = carla.Client("localhost", 2000)
client.set_timeout(10.0)

world = client.get_world()

# Get all vehicles
vehicles = world.get_actors().filter("vehicle.*")

print(f"Found {len(vehicles)} vehicles")

# Delete all vehicles
for vehicle in vehicles:
    vehicle.destroy()

print("All vehicles deleted.")