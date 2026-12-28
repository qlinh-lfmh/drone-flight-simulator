import os
import math
import logging
import asyncio
from datetime import datetime
from mavsdk import System
from mavsdk.action import ActionError
from mavsdk.mission import MissionItem, MissionPlan, MissionError

CONNECT_TIMEOUT_S = 30
HEALTH_TIMEOUT_S = 60
ARM_TIMEOUT_S = 10
TAKEOFF_TIMEOUT_S = 30
MISSION_TIMEOUT_S = 300
SAFE_STOP_TIMEOUT_S = 10
READ_TIMEOUT_S = 10

# Moi lan chay ghi ra mot file log rieng trong thu muc logs/ de giu lai ket qua cac lan do
LOG_DIR = "logs"
os.makedirs(LOG_DIR, exist_ok=True)
LOG_FILE = os.path.join(LOG_DIR, datetime.now().strftime("mission_%Y%m%d_%H%M%S.log"))
logging.basicConfig(level=logging.INFO,
                    filename=LOG_FILE,
                    filemode="w",
                    format="%(filename)s - %(asctime)s - %(levelname)s - %(message)s"
                    )

# ***-----MISSION ITEMS-----***
# Waypoint khai bao bang do lech (met) so voi diem home: (huong Bac, huong Dong).
# Khi chay, toa do lat/lon duoc tinh tu vi tri home thuc te cua drone,
# nen doi PX4_HOME_LAT/LON hay doi world thi lo trinh van giu nguyen hinh dang.
WAYPOINTS_NE_M = [
    (33, -2),
    (33, -44),
    (9, -44),
]
ALTITUDE_M = 25     # do cao so voi diem cat canh
SPEED_M_S = 10

EARTH_RADIUS_M = 6378137.0


def offset_to_latlon(home_lat, home_lon, north_m, east_m):
    """Doi do lech (met) so voi home sang lat/lon.
    Dung xap xi mat phang, du chinh xac voi khoang cach vai tram met."""
    lat = home_lat + math.degrees(north_m / EARTH_RADIUS_M)
    lon = home_lon + math.degrees(east_m / (EARTH_RADIUS_M * math.cos(math.radians(home_lat))))
    return lat, lon


def distance_m(lat1, lon1, lat2, lon2):
    """Khoang cach ngang (met) giua hai diem lat/lon, cung xap xi mat phang."""
    north = math.radians(lat2 - lat1) * EARTH_RADIUS_M
    east = math.radians(lon2 - lon1) * EARTH_RADIUS_M * math.cos(math.radians(lat1))
    return math.hypot(north, east)


def make_waypoint(lat, lon, altitude_m=ALTITUDE_M, speed_m_s=SPEED_M_S):
    """Tao MissionItem chi bay qua diem, khong dung camera/gimbal.
    Cac tham so de NaN thi PX4 dung gia tri mac dinh."""
    return MissionItem(
        lat,                            # latitude_deg
        lon,                            # longitude_deg
        altitude_m,                     # relative_altitude_m
        speed_m_s,                      # speed_m_s
        True,                           # is_fly_through: bay qua, khong dung lai
        float("nan"),                   # gimbal_pitch_deg
        float("nan"),                   # gimbal_yaw_deg
        MissionItem.CameraAction.NONE,  # camera_action
        float("nan"),                   # loiter_time_s
        float("nan"),                   # camera_photo_interval_s
        float("nan"),                   # acceptance_radius_m
        float("nan"),                   # yaw_deg
        float("nan"),                   # camera_photo_distance_m
        MissionItem.VehicleAction.NONE, # vehicle_action
    )


def build_mission_items(home):
    mission_items = []
    for i, (north_m, east_m) in enumerate(WAYPOINTS_NE_M, start=1):
        lat, lon = offset_to_latlon(home.latitude_deg, home.longitude_deg, north_m, east_m)
        mission_items.append(make_waypoint(lat, lon))
        logging.info(f"Waypoint {i}: N={north_m} m, E={east_m} m -> lat={lat:.7f}, lon={lon:.7f}, alt={ALTITUDE_M} m")
    return mission_items



async def connect(drone):
    print("***-----CONNECT-----***")
    print("Waiting...")
    try:
        async with asyncio.timeout(CONNECT_TIMEOUT_S):
            await drone.connect(system_address="udpin://0.0.0.0:14540")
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



async def get_home(drone):
    """Doc vi tri home mot lan."""
    try:
        async with asyncio.timeout(READ_TIMEOUT_S):
            async for home in drone.telemetry.home():
                print(f"Home: lat={home.latitude_deg:.7f}, lon={home.longitude_deg:.7f}")
                logging.info(f"Home: lat={home.latitude_deg:.7f}, lon={home.longitude_deg:.7f}, "
                             f"abs_alt={home.absolute_altitude_m:.2f} m")
                return home
    except TimeoutError:
        raise TimeoutError(f"Could not read home position after {READ_TIMEOUT_S}s") from None



async def get_position(drone):
    """Doc vi tri hien tai mot lan."""
    try:
        async with asyncio.timeout(READ_TIMEOUT_S):
            async for position in drone.telemetry.position():
                return position
    except TimeoutError:
        raise TimeoutError(f"Could not read position after {READ_TIMEOUT_S}s") from None



async def upload_mission(drone, mission_items):
    print("***-----UPLOAD MISSION-----***")

    print("Waiting...")

    mission_plan = MissionPlan(mission_items)
    await drone.mission.set_return_to_launch_after_mission(True)
    await drone.mission.upload_mission(mission_plan)

    print("Return to Launch Enabled")
    logging.info("Return to launch enabled after mission.")

    print("Mission Uploaded Successfully!")
    logging.info(f"Mission uploaded successfully! ({len(mission_items)} waypoints)")



async def track_mission_progress(drone, progress):
    """In va ghi log tien do mission. Danh dau progress["finished"] = True
    khi drone da bay het moi waypoint (current == total)."""
    async for mission_progress in drone.mission.mission_progress():
        progress["current"] = mission_progress.current
        progress["total"] = mission_progress.total
        print(f"Mission progress: {mission_progress.current}/{mission_progress.total}")
        logging.info(f"Mission progress: {mission_progress.current}/{mission_progress.total}")
        if mission_progress.total > 0 and mission_progress.current == mission_progress.total:
            progress["finished"] = True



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



async def report_landing(drone, home):
    """Ghi lai khoang cach tu diem ha canh toi home (tieu chi <= 2 m)."""
    position = await get_position(drone)
    dist = distance_m(home.latitude_deg, home.longitude_deg,
                      position.latitude_deg, position.longitude_deg)
    print(f"Landing distance from home: {dist:.2f} m")
    logging.info(f"Landing position: lat={position.latitude_deg:.7f}, lon={position.longitude_deg:.7f}")
    logging.info(f"Landing distance from home: {dist:.2f} m")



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
    progress_task = None
    progress = {"current": 0, "total": 0, "finished": False}

    print(f"Log file: {LOG_FILE}")

    try:
        await connect(drone)
        connected = True
        await checking_health(drone)
        home = await get_home(drone)
        mission_items = build_mission_items(home)
        await upload_mission(drone, mission_items)
        await arm(drone)

        progress_task = asyncio.create_task(track_mission_progress(drone, progress))

        print("***-----STARTING MISSION-----***")
        await drone.mission.start_mission()
        await wait_for_takeoff(drone)
        await wait_for_landing(drone)
        await report_landing(drone, home)

        # Ha canh chua chac la xong mission: failsafe, geofence hay lenh RTL tu QGC
        # cung lam drone ha canh. Chi bao thanh cong khi da bay het cac waypoint.
        if progress["finished"]:
            print("Mission Completed Successfully!")
            logging.info("Mission completed successfully!")
        else:
            print(f"MISSION ABORTED: landed after waypoint {progress['current']}/{progress['total']}")
            logging.error(f"Mission aborted: landed after waypoint {progress['current']}/{progress['total']}")

    except (ActionError, MissionError, TimeoutError) as error:
        print(f"ERROR: {type(error).__name__}: {error}")
        logging.error(f"{type(error).__name__}: {error}")
        if connected:
            await safe_stop(drone)

    finally:
        if progress_task is not None:
            progress_task.cancel()
            try:
                await progress_task
            except asyncio.CancelledError:
                pass



if __name__ == "__main__":
    asyncio.run(run())
