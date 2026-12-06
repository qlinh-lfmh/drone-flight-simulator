import asyncio
from mavsdk import System


async def run():
    drone = System()
    await drone.connect(system_address="udp://:14540")

    async for state in drone.core.connection_state():
        if state.is_connected:
            print("Connected")
            break

    print("Waiting for GPS and home position...")
    async for health in drone.telemetry.health():
        if health.is_global_position_ok and health.is_home_position_ok:
            print("Ready to fly")
            break

    print("Arming...")
    await drone.action.arm()

    print("Taking off...")
    await drone.action.takeoff()

    # Giu chuong trinh chay de quan sat drone bay len do cao MIS_TAKEOFF_ALT
    await asyncio.sleep(10)
    print("Takeoff done")


if __name__ == "__main__":
    asyncio.run(run())
