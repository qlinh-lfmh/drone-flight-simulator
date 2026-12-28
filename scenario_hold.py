# Kịch bản giữ vị trí cho nhóm N01: bay lên 1.2 m, đứng yên 30 giây rồi hạ cánh
# Chạy: python3 scenario_hold.py (mở Gazebo với sàn vân và PX4 với gz_x500_flow trước)
import os
import csv
import asyncio
import numpy as np
from pyulog import ULog
from mavsdk import System
from mavsdk.action import ActionError
from mavsdk.offboard import OffboardError
from offboard_control_mavsdk import (
    state, setpoint, connect, checking_health, arm, land, wait_until_landed, wait_until_reached,
    position_loop, attitude_loop, set_target, start_setpoint_stream, stop_setpoint_stream)
from failsafe_link_loss import get_px4_time, wait_for_log

HOLD_ALTITUDE_M = 1.2
SETTLE_S = 8            # chờ drone đứng yên hẳn rồi mới đo
HOLD_S = 30
ARM_TIMEOUT_S = 20
SENSOR_TIMEOUT_S = 10
HOLD_TIMEOUT_S = 180     # máy yếu thì mô phỏng chạy chậm hơn giờ thật, nên phải chờ lâu hơn 30 giây

# tiêu chí của N01: lệch không quá 0.5 m, độ cao từ 1 đến 1.5 m
MAX_DISTANCE_M = 0.5
MIN_ALTITUDE_M = 1.0
MAX_ALTITUDE_M = 1.5
RESULT_FILE = "logs/scenario_hold.csv"


async def get_distance(drone):
    # khoảng cách từ drone xuống sàn, đo bằng cảm biến gắn dưới bụng
    async with asyncio.timeout(SENSOR_TIMEOUT_S):
        async for sensor in drone.telemetry.distance_sensor():
            return sensor.current_distance_m


async def arm_when_ready(drone):
    # mới kết nối thì PX4 chưa đủ dữ liệu nên từ chối mở khóa, mỗi giây thử lại một lần
    async with asyncio.timeout(ARM_TIMEOUT_S):
        while True:
            try:
                await arm(drone)
                return
            except ActionError:
                print("PX4 is not ready to arm, trying again...")
                await asyncio.sleep(1)


async def climb(drone):
    """Bay lên 1.2 m rồi bù độ cao. Trả về độ cao đã ra lệnh (hướng xuống là dương) và hướng mũi."""
    # hướng xuống là dương nên bay lên 1.2 m là -1.2
    set_target(0, 0, -HOLD_ALTITUDE_M, 0)
    await drone.offboard.set_position_ned(setpoint["target"])
    ground_distance = await get_distance(drone)
    # vào offboard trước rồi mới mở khóa, vì drone này không có GPS nên không dùng được takeoff
    await drone.offboard.start()
    await arm_when_ready(drone)
    # giữ nguyên hướng mũi lúc nằm dưới đất, vì vừa rời đất mà xoay thì drone bị trôi
    yaw = state["yaw_deg"]
    set_target(0, 0, -HOLD_ALTITUDE_M, yaw)
    reached, _ = await wait_until_reached(0, 0, -HOLD_ALTITUDE_M, yaw)
    if not reached:
        raise RuntimeError("Drone did not reach the hold position")

    await asyncio.sleep(SETTLE_S)
    # PX4 tính độ cao bị lệch từ lúc còn ở dưới đất nên drone lên chưa đủ,
    # so số đo của cảm biến lúc này với lúc ở dưới đất để biết còn thiếu bao nhiêu
    altitude = await get_distance(drone) - ground_distance
    missing = HOLD_ALTITUDE_M - altitude
    print(f"Real altitude: {altitude:.2f} m, correcting by {missing:+.2f} m")
    down = -(HOLD_ALTITUDE_M + missing)
    set_target(0, 0, down, yaw)
    await asyncio.sleep(SETTLE_S)
    return down, yaw


async def stay_still(drone):
    """Đứng yên 30 giây. Trả về giờ PX4 lúc bắt đầu và lúc kết thúc."""
    start_time = await get_px4_time(drone)
    print(f"Holding position for {HOLD_S} s...")
    # đếm theo giờ của PX4 chứ không theo đồng hồ máy tính
    end_time = start_time
    async with asyncio.timeout(HOLD_TIMEOUT_S):
        while end_time - start_time < HOLD_S:
            await asyncio.sleep(0.5)
            end_time = await get_px4_time(drone)
    return start_time, end_time


async def land_and_stop(drone, stream):
    await land(drone)
    await stop_setpoint_stream(stream)
    await wait_until_landed(drone)


async def hold(drone):
    stream = start_setpoint_stream(drone)
    try:
        await climb(drone)
        return await stay_still(drone)
    finally:
        # có lỗi giữa chừng thì vẫn phải hạ cánh
        await land_and_stop(drone, stream)


def read_hold(log_file, start_time, end_time):
    truth = ULog(log_file).get_dataset("vehicle_local_position_groundtruth").data
    time = truth["timestamp"] / 1e6
    is_holding = (time >= start_time) & (time <= end_time)

    # khoảng cách tới điểm cất cánh, vì drone được lệnh đứng ngay phía trên điểm đó
    north = truth["x"] - truth["x"][0]
    east = truth["y"] - truth["y"][0]
    altitude = truth["z"][0] - truth["z"]
    distance = np.hypot(north, east)
    return distance[is_holding], altitude[is_holding]


def check_result(distance, altitude):
    print(f"Max distance: {distance.max():.2f} m, mean distance: {distance.mean():.2f} m")
    print(f"Altitude: {altitude.min():.2f} to {altitude.max():.2f} m")
    return bool(distance.max() <= MAX_DISTANCE_M
                and altitude.min() >= MIN_ALTITUDE_M and altitude.max() <= MAX_ALTITUDE_M)


def save_result(distance, altitude, passed, log_file):
    os.makedirs("logs", exist_ok=True)
    is_new_file = not os.path.exists(RESULT_FILE)
    with open(RESULT_FILE, "a", newline="") as file:
        writer = csv.writer(file)
        if is_new_file:
            writer.writerow(["max_distance_m", "mean_distance_m", "min_altitude_m", "max_altitude_m", "passed", "log_file"])
        writer.writerow([f"{distance.max():.2f}", f"{distance.mean():.2f}",
                         f"{altitude.min():.2f}", f"{altitude.max():.2f}", passed, os.path.basename(log_file)])
    print(f"Saved to {RESULT_FILE}")


async def run():
    drone = System()
    background = []
    try:
        await connect(drone)
        await checking_health(drone)
        background = [asyncio.create_task(position_loop(drone)), asyncio.create_task(attitude_loop(drone))]
        start_time, end_time = await hold(drone)
        log_file = await wait_for_log()
    except TimeoutError:
        print("Timeout at the step above")
        return
    except (RuntimeError, ActionError, OffboardError) as error:
        print(f"Flight failed: {error}")
        return
    finally:
        for task in background:
            task.cancel()

    distance, altitude = read_hold(log_file, start_time, end_time)
    passed = check_result(distance, altitude)
    print("PASSED" if passed else "FAILED")
    save_result(distance, altitude, passed, log_file)


if __name__ == "__main__":
    asyncio.run(run())
