import asyncio
from mavsdk import System


async def run():
    drone = System()
    await drone.connect(system_address="udp://:14540")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Connected")
            break

    # Kiem tra drone du dieu kien bay: da co vi tri GPS va da chot diem home
    async for health in drone.telemetry.health():
        print("GPS:", health.is_global_position_ok)
        print("Home:", health.is_home_position_ok)
        break


if __name__ == "__main__":
    asyncio.run(run())
