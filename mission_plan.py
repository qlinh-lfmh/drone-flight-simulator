import logging
import asyncio
from mavsdk import System
from mavsdk.action import ActionError
from mavsdk.mission import MissionItem, MissionPlan, MissionError

CONNECT_TIMEOUT_S = 30
HEALTH_TIMEOUT_S = 60
ARM_TIMEOUT_S = 10
TAKEOFF_TIMEOUT_S = 30
MISSION_TIMEOUT_S = 300
SAFE_STOP_TIMEOUT_S = 10

logging.basicConfig(level=logging.INFO, 
                    filename="drone_log.log", 
                    filemode="w", 
                    format="%(filename)s - %(asctime)s - %(levelname)s - %(message)s"
                    )

"""
***-----MISSION ITEMS-----***
mavsdk.mission.MissionItem(latitude_deg, longitude_deg, relative_altitude_m, speed_m_s, is_fly_through, gimbal_pitch_deg, gimbal_yaw_deg, camera_action, loiter_time_s, camera_photo_interval_s, acceptance_radius_m, yaw_deg, camera_photo_distance_m, vehicle_action)

Parameters:
latitude_deg (double) - Latitude in degrees (range: -90 to +90)
longitude_deg (double) - Longitude in degrees (range: -180 to +180)
relative_altitude_m (float) - Altitude relative to takeoff altitude in metres
speed_m_s (float) - Speed to use after this mission item (in metres/second)
is_fly_through (bool) - True will make the drone fly through without stopping, while false will make the drone stop on the waypoint
gimbal_pitch_deg (float) - Gimbal pitch (in degrees)
gimbal_yaw_deg (float) - Gimbal yaw (in degrees)
camera_action (CameraAction) - Camera action to trigger at this mission item
loiter_time_s (float) - Loiter time (in seconds)
camera_photo_interval_s (double) - Camera photo interval to use after this mission item (in seconds)
acceptance_radius_m (float) - Radius for completing a mission item (in metres)
yaw_deg (float) - Absolute yaw angle (in degrees)
camera_photo_distance_m (float) - Camera photo distance to use after this mission item (in meters)
vehicle_action (VehicleAction) - Vehicle action to trigger at this mission item.
"""

mission_items = []
mission_items.append(
        MissionItem(
            47.398039859999997,
            8.5455725400000002,
            25,
            10,
            True,
            float("nan"),
            float("nan"),
            MissionItem.CameraAction.NONE,
            float("nan"),
            float("nan"),
            float("nan"),
            float("nan"),
            float("nan"),
            MissionItem.VehicleAction.NONE,
        )
    )
mission_items.append(
        MissionItem(
            47.398036222362471,
            8.5450146439425509,
            25,
            10,
            True,
            float("nan"),
            float("nan"),
            MissionItem.CameraAction.NONE,
            float("nan"),
            float("nan"),
            float("nan"),
            float("nan"),
            float("nan"),
            MissionItem.VehicleAction.NONE,
        )
    )
mission_items.append(
        MissionItem(
            47.397825620791885,
            8.5450092830163271,
            25,
            10,
            True,
            float("nan"),
            float("nan"),
            MissionItem.CameraAction.NONE,
            float("nan"),
            float("nan"),
            float("nan"),
            float("nan"),
            float("nan"),
            MissionItem.VehicleAction.NONE,
        )
    )



async def connect(drone):
    print("***-----CONNECT-----***")
    await drone.connect(system_address="udpin://0.0.0.0:14540")
    print("Waiting...")
    try:
        async with asyncio.timeout(CONNECT_TIMEOUT_S):
            async for state in drone.core.connection_state():
                if state.is_connected:
                    print("Connected Successfully!")
                    logging.info("Connected Successfully!")
                    break
    except TimeoutError:
        raise TimeoutError(f"Could not connect to drone after {CONNECT_TIMEOUT_S}s") from None



async def arm(drone):
    print("***-----ARM-----***")

    print("Waiting...")
    await drone.action.arm()
    try:
        async with asyncio.timeout(ARM_TIMEOUT_S):
            async for is_armed in drone.telemetry.armed():
                if is_armed:
                    print("Armed Successfully!")
                    logging.info("Drone armed successfully!")
                    break
    except TimeoutError:
        raise TimeoutError(f"Drone did not report armed after {ARM_TIMEOUT_S}s") from None



async def disarm(drone):
    print("***-----DISARM-----***")

    print("Waiting...")
    await drone.action.disarm()
    print("Disarmed Successfully!")
    logging.info("Drone disarmed successfully!")



async def checking_health(drone):
    print("***-----CHECKING HEALTH-----***")

    print("Waiting...")
    health = None
    try:
        async with asyncio.timeout(HEALTH_TIMEOUT_S):
            async for health in drone.telemetry.health():
                if health.is_global_position_ok and health.is_home_position_ok and health.is_armable:
                    print("Drone Health Is Good!")
                    logging.info("Drone health is good!")
                    break
    except TimeoutError:
        raise TimeoutError(f"Drone health check failed after {HEALTH_TIMEOUT_S}s (last health: {health})") from None



async def upload_mission(drone, mission_items):
    print("***-----UPLOAD MISSION-----***")

    print("Waiting...")

    mission_plan = MissionPlan(mission_items)
    await drone.mission.set_return_to_launch_after_mission(True)
    await drone.mission.upload_mission(mission_plan)    

    print("Return to Launch Enabled")
    logging.info("Return to launch enabled after mission.")

    print("Mission Uploaded Successfully!")
    logging.info("Mission uploaded successfully!")



async def print_mission_progress(drone):
    async for mission_progress in drone.mission.mission_progress():
        print(f"Mission progress: {mission_progress.current}/{mission_progress.total}")



async def wait_for_takeoff(drone):
    try:
        async with asyncio.timeout(TAKEOFF_TIMEOUT_S):
            async for is_in_air in drone.telemetry.in_air():
                if is_in_air:
                    print("Drone Took Off!")
                    logging.info("Drone took off!")
                    break
    except TimeoutError:
        raise TimeoutError(f"Drone did not take off after {TAKEOFF_TIMEOUT_S}s") from None



async def wait_for_landing(drone):
    try:
        async with asyncio.timeout(MISSION_TIMEOUT_S):
            async for is_in_air in drone.telemetry.in_air():
                if not is_in_air:
                    print("Drone Landed!")
                    logging.info("Drone landed!")
                    break
    except TimeoutError:
        raise TimeoutError(f"Drone did not land after {MISSION_TIMEOUT_S}s") from None



async def safe_stop(drone):
    """Brings the drone to a safe state after an error:
    return to launch if flying, disarm if armed on the ground"""

    print("***-----SAFE STOP-----***")
    try:
        # Read the current in-air and armed state once
        async with asyncio.timeout(SAFE_STOP_TIMEOUT_S):
            async for is_in_air in drone.telemetry.in_air():
                break
            async for is_armed in drone.telemetry.armed():
                break

        if is_in_air:
            # Never disarm in the air - that would cut the motors
            await drone.action.return_to_launch()
            print("Returning To Launch!")
            logging.warning("Safe stop: drone is in air, returning to launch.")
        elif is_armed:
            await disarm(drone)
        else:
            print("Drone is on the ground and disarmed.")
            logging.info("Safe stop: drone already on the ground and disarmed.")
    except (ActionError, TimeoutError) as error:
        print(f"SAFE STOP FAILED: {error} - CHECK THE DRONE MANUALLY!")
        logging.critical(f"Safe stop failed: {error}")



async def run():

    drone = System()
    connected = False
    print_mission_progress_task = None

    try:
        await connect(drone)
        connected = True
        await checking_health(drone)
        await upload_mission(drone, mission_items)
        await arm(drone)

        print_mission_progress_task = asyncio.create_task(print_mission_progress(drone))

        print("***-----STARTING MISSION-----***")
        await drone.mission.start_mission()
        await wait_for_takeoff(drone)
        await wait_for_landing(drone)

        print("Mission Completed Successfully!")
        logging.info("Mission completed successfully!")

    except (ActionError, MissionError, TimeoutError) as error:
        print(f"ERROR: {type(error).__name__}: {error}")
        logging.error(f"{type(error).__name__}: {error}")
        if connected:
            await safe_stop(drone)

    finally:
        if print_mission_progress_task is not None:
            print_mission_progress_task.cancel()
            try:
                await print_mission_progress_task
            except asyncio.CancelledError:
                pass

    

if __name__ == "__main__":
    asyncio.run(run())