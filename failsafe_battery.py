# Kịch bản pin yếu: cho pin ảo tụt dần để xem PX4 có tự quay về điểm cất cánh không
# Chạy: python3 failsafe_battery.py (PX4 và Gazebo phải mở trước)
import os
import csv
import math
import time
import asyncio
from mavsdk import System
from mavsdk.action import ActionError
from mavsdk.offboard import OffboardError, PositionNedYaw
from mavsdk.telemetry import FlightMode

CONNECT_TIMEOUT_S = 30
READY_TIMEOUT_S = 60
TAKEOFF_TIMEOUT_S = 30
FLY_TIMEOUT_S = 60
BATTERY_TIMEOUT_S = 90
RETURN_TIMEOUT_S = 20
LANDING_TIMEOUT_S = 120
SAVE_WAIT_S = 3

FLY_NORTH_M = 30        # bay ra xa bao nhiêu mét về hướng Bắc
FLY_ALTITUDE_M = 10     # độ cao so với điểm cất cánh

CRITICAL_PERCENT = 7    # ngưỡng nguy cấp của PX4 (BAT_CRIT_THR), xuống dưới là tự quay về
# Pin ảo tụt tới mức này thì dừng. Phải trên 5%, vì dưới 5% PX4 hạ cánh tại chỗ luôn
LOWEST_PERCENT = 6
DEFAULT_LOWEST_PERCENT = 50

MAX_LANDING_DISTANCE_M = 2      # tiêu chí đạt: hạ cánh cách điểm cất cánh không quá 2 m
RESULT_FILE = "logs/failsafe_battery.csv"


async def connect(drone):
    print("Connecting...")
    async with asyncio.timeout(CONNECT_TIMEOUT_S):
        await drone.connect(system_address="udpin://0.0.0.0:14540")
        async for state in drone.core.connection_state():
            if state.is_connected:
                print("Connected")
                break


async def wait_until_ready(drone):
    print("Waiting for GPS and home position...")
    async with asyncio.timeout(READY_TIMEOUT_S):
        async for health in drone.telemetry.health():
            if health.is_global_position_ok and health.is_home_position_ok and health.is_armable:
                print("Ready to fly")
                break


async def get_position(drone):
    async for data in drone.telemetry.position_velocity_ned():
        return data.position


async def takeoff(drone):
    print("Taking off...")
    altitude = await drone.action.get_takeoff_altitude()
    await drone.action.arm()
    await drone.action.takeoff()
    async with asyncio.timeout(TAKEOFF_TIMEOUT_S):
        async for position in drone.telemetry.position():
            # lên được 90% độ cao là coi như xong, vì drone ít khi đứng đúng y độ cao đặt
            if position.relative_altitude_m > altitude * 0.9:
                print(f"Reached {position.relative_altitude_m:.1f} m")
                break


async def fly_away(drone):
    print(f"Flying {FLY_NORTH_M} m north...")
    # Bắc, Đông, xuống, hướng mũi. Trục thứ 3 hướng xuống nên bay lên phải là số âm
    target = PositionNedYaw(FLY_NORTH_M, 0, -FLY_ALTITUDE_M, 0)
    await drone.offboard.set_position_ned(target)
    await drone.offboard.start()
    async with asyncio.timeout(FLY_TIMEOUT_S):
        async for data in drone.telemetry.position_velocity_ned():
            north = data.position.north_m
            altitude = -data.position.down_m
            if north > FLY_NORTH_M - 1 and altitude > FLY_ALTITUDE_M - 1:
                print(f"Now {north:.1f} m north, altitude {altitude:.1f} m")
                break
    # tới nơi thì thôi offboard, PX4 tự giữ drone đứng yên tại chỗ
    await drone.offboard.stop()


async def wait_for_low_battery(drone):
    print("Waiting for low battery...")
    async with asyncio.timeout(BATTERY_TIMEOUT_S):
        async for battery in drone.telemetry.battery():
            print(f"Battery: {battery.remaining_percent:.0f}%")
            if battery.remaining_percent < CRITICAL_PERCENT:
                break


async def wait_for_return(drone):
    print("Waiting for PX4 to return by itself...")
    async with asyncio.timeout(RETURN_TIMEOUT_S):
        async for mode in drone.telemetry.flight_mode():
            if mode == FlightMode.RETURN_TO_LAUNCH:
                print("PX4 is returning to launch")
                break


async def wait_for_landing(drone):
    print("Waiting for landing...")
    async with asyncio.timeout(LANDING_TIMEOUT_S):
        async for is_armed in drone.telemetry.armed():
            # chạm đất xong PX4 tự khóa động cơ
            if not is_armed:
                print("Landed")
                break


def save_result(reaction_s, distance_m, passed):
    os.makedirs("logs", exist_ok=True)
    is_new_file = not os.path.exists(RESULT_FILE)
    # mở kiểu "a" để ghi nối thêm, chạy 5 lần thì tệp có 5 dòng
    with open(RESULT_FILE, "a", newline="") as file:
        writer = csv.writer(file)
        if is_new_file:
            writer.writerow(["reaction_s", "landing_distance_m", "passed"])
        if reaction_s is None:
            # lần bay hỏng thì để trống số đo, nhưng vẫn ghi lại là không đạt
            writer.writerow(["", "", passed])
        else:
            writer.writerow([f"{reaction_s:.1f}", f"{distance_m:.2f}", passed])
    print(f"Saved to {RESULT_FILE}")


async def low_battery_test(drone, start):
    await drone.param.set_param_float("SIM_BAT_MIN_PCT", LOWEST_PERCENT)
    try:
        await wait_for_low_battery(drone)
        low_battery_time = time.time()
        await wait_for_return(drone)
        reaction_s = time.time() - low_battery_time
        await wait_for_landing(drone)
    except TimeoutError:
        save_result(None, None, False)
        raise
    finally:
        # PX4 nhớ luôn tham số này, không trả lại thì lần bay sau pin cũng tụt tới 6%
        await drone.param.set_param_float("SIM_BAT_MIN_PCT", DEFAULT_LOWEST_PERCENT)
        # PX4 đổi xong một lúc mới lưu xuống ổ đĩa, tắt PX4 ngay lúc này là mất
        await asyncio.sleep(SAVE_WAIT_S)

    end = await get_position(drone)
    distance_m = math.hypot(end.north_m - start.north_m, end.east_m - start.east_m)
    passed = distance_m <= MAX_LANDING_DISTANCE_M
    print(f"Reaction time: {reaction_s:.1f} s")
    print(f"Landing distance: {distance_m:.2f} m")
    print("PASSED" if passed else "FAILED")
    save_result(reaction_s, distance_m, passed)


async def run():
    drone = System()
    try:
        await connect(drone)
        await wait_until_ready(drone)
        start = await get_position(drone)
        await takeoff(drone)
        await fly_away(drone)
        await low_battery_test(drone, start)
    except TimeoutError:
        # bước nào cũng in tên trước khi làm nên nhìn dòng cuối là biết kẹt ở đâu
        print("Timeout at the step above")
    except (ActionError, OffboardError) as error:
        print(f"PX4 refused the command: {error}")


if __name__ == "__main__":
    asyncio.run(run())
