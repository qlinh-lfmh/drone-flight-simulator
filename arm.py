import asyncio
from mavsdk import System


async def run():
    drone = System()
    await drone.connect(system_address="udp://:14540")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Connected")
            break

    print("Arming...")
    await drone.action.arm()
    print("Armed")


if __name__ == "__main__":
    asyncio.run(run())
