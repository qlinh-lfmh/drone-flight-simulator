import asyncio
from mavsdk import System


async def get_armed(drone):
    async for armed in drone.telemetry.armed():
        return armed


async def get_in_air(drone):
    async for in_air in drone.telemetry.in_air():
        return in_air


async def get_flight_mode(drone):
    async for mode in drone.telemetry.flight_mode():
        return mode


async def run():
    drone = System()

    print("--- CONNECTION ---")

    print("Connecting...")
    await drone.connect(system_address="udp://:14540")

    print("Waiting for drone...")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Drone connected!")
            break

    print("\nCommands:")
    print("a : Arm")
    print("t : Takeoff")
    print("l : Land")
    print("s : Status")
    print("q : Quit")

    while True:

        command = input("\nCommand > ").strip().lower()

        match command:

            # ARM
            case "a":

                armed = await get_armed(drone)

                if armed:
                    print("Drone is already armed!")
                    continue

                print("Arming...")
                await drone.action.arm()
                print("Arm successful!")

            # TAKEOFF
            case "t":

                armed = await get_armed(drone)

                if not armed:
                    print("Drone is not armed!")
                    continue

                in_air = await get_in_air(drone)

                if in_air:
                    print("Drone is already flying!")
                    continue

                print("Taking off...")
                await drone.action.takeoff()
                print("Takeoff command sent!")

            # LAND
            case "l":

                in_air = await get_in_air(drone)

                if not in_air:
                    print("Drone is already on ground!")
                    continue

                print("Landing...")
                await drone.action.land()
                print("Land command sent!")

            # STATUS
            case "s":

                armed = await get_armed(drone)
                in_air = await get_in_air(drone)
                mode = await get_flight_mode(drone)

                print("\n--- STATUS ---")
                print(f"Armed      : {armed}")
                print(f"In Air     : {in_air}")
                print(f"FlightMode : {mode}")

            # QUIT
            case "q":

                print("Program end.")
                break

            case _:
                print("Unknown command!")


if __name__ == "__main__":
    asyncio.run(run())