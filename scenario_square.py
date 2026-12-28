# Kịch bản hình vuông cho nhóm N01: bay hình vuông 2 x 2 m ở độ cao 1.2 m, không dùng GPS
# Chạy: python3 scenario_square.py (mở Gazebo với sàn vân và PX4 với gz_x500_flow trước)
import os
import csv
import math
import asyncio
import numpy as np
from pyulog import ULog
from mavsdk import System
from mavsdk.action import ActionError
from mavsdk.offboard import OffboardError
from offboard_control_mavsdk import (
    connect, checking_health, wait_until_reached, position_loop, attitude_loop, set_target, start_setpoint_stream)
from failsafe_link_loss import get_px4_time, wait_for_log
from scenario_hold import climb, land_and_stop, MAX_DISTANCE_M, MIN_ALTITUDE_M, MAX_ALTITUDE_M

# bốn góc (Bắc, Đông) tính bằng mét, điểm cuối là chỗ cất cánh
CORNERS = [(2, 0), (2, 2), (0, 2), (0, 0)]
SPEED_M_S = 0.5
PAUSE_S = 3     # đứng lại ở mỗi góc một chút rồi mới bay tiếp
RESULT_FILE = "logs/scenario_square.csv"


async def move_slowly(drone, start, end, down, yaw):
    """Dời điểm đặt từ từ tới góc tiếp theo. Đặt thẳng vào góc thì drone lao đi, phanh gấp và bị trôi."""
    distance = math.hypot(end[0] - start[0], end[1] - start[1])
    start_time = None
    # tính theo giờ của PX4, vì mô phỏng chạy chậm mà theo đồng hồ máy tính thì điểm đặt đi quá nhanh
    async for odometry in drone.telemetry.odometry():
        time_s = odometry.time_usec / 1e6
        if start_time is None:
            start_time = time_s
        moved = min((time_s - start_time) * SPEED_M_S / distance, 1)
        north = start[0] + (end[0] - start[0]) * moved
        east = start[1] + (end[1] - start[1]) * moved
        set_target(north, east, down, yaw)
        if moved == 1:
            return


async def fly_square(drone):
    """Bay qua bốn góc. Trả về giờ PX4 lúc bắt đầu và lúc rời từng góc."""
    stream = start_setpoint_stream(drone)
    try:
        down, yaw = await climb(drone)
        times = [await get_px4_time(drone)]
        start = (0, 0)
        for north, east in CORNERS:
            print(f"Flying to corner ({north}, {east})...")
            # không xoay mũi ở góc như Tuần 7, vì drone không có GPS xoay nhanh dễ bị trôi
            await move_slowly(drone, start, (north, east), down, yaw)
            reached, _ = await wait_until_reached(north, east, down, yaw)
            if not reached:
                raise RuntimeError(f"Drone did not reach corner ({north}, {east})")
            await asyncio.sleep(PAUSE_S)
            times.append(await get_px4_time(drone))
            start = (north, east)
        return times
    finally:
        await land_and_stop(drone, stream)


def read_square(log_file, times):
    truth = ULog(log_file).get_dataset("vehicle_local_position_groundtruth").data
    time = truth["timestamp"] / 1e6
    north = truth["x"] - truth["x"][0]
    east = truth["y"] - truth["y"][0]
    altitude = truth["z"][0] - truth["z"]

    edge_errors = []
    corner_errors = []
    for i, (corner_north, corner_east) in enumerate(CORNERS):
        on_edge = (time >= times[i]) & (time <= times[i + 1])
        # cạnh 1 và 3 bay dọc hướng Bắc - Nam nên lệch khỏi cạnh là lệch theo hướng Đông
        if i % 2 == 0:
            edge_errors.append(abs(east[on_edge] - corner_east).max())
        else:
            edge_errors.append(abs(north[on_edge] - corner_north).max())
        # lúc sắp rời góc thì drone còn cách góc bao xa
        corner_errors.append(np.hypot(north[on_edge][-1] - corner_north, east[on_edge][-1] - corner_east))

    in_square = (time >= times[0]) & (time <= times[-1])
    return max(edge_errors), max(corner_errors), altitude[in_square]


def check_result(edge_error, corner_error, altitude):
    print(f"Max distance from the edge: {edge_error:.2f} m")
    print(f"Max distance from the corners: {corner_error:.2f} m")
    print(f"Altitude: {altitude.min():.2f} to {altitude.max():.2f} m")
    return bool(edge_error <= MAX_DISTANCE_M and corner_error <= MAX_DISTANCE_M
                and altitude.min() >= MIN_ALTITUDE_M and altitude.max() <= MAX_ALTITUDE_M)


def save_result(edge_error, corner_error, altitude, passed, log_file):
    os.makedirs("logs", exist_ok=True)
    is_new_file = not os.path.exists(RESULT_FILE)
    with open(RESULT_FILE, "a", newline="") as file:
        writer = csv.writer(file)
        if is_new_file:
            writer.writerow(["edge_error_m", "corner_error_m", "min_altitude_m", "max_altitude_m", "passed", "log_file"])
        writer.writerow([f"{edge_error:.2f}", f"{corner_error:.2f}",
                         f"{altitude.min():.2f}", f"{altitude.max():.2f}", passed, os.path.basename(log_file)])
    print(f"Saved to {RESULT_FILE}")


async def run():
    drone = System()
    background = []
    try:
        await connect(drone)
        await checking_health(drone)
        background = [asyncio.create_task(position_loop(drone)), asyncio.create_task(attitude_loop(drone))]
        times = await fly_square(drone)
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

    edge_error, corner_error, altitude = read_square(log_file, times)
    passed = check_result(edge_error, corner_error, altitude)
    print("PASSED" if passed else "FAILED")
    save_result(edge_error, corner_error, altitude, passed, log_file)


if __name__ == "__main__":
    asyncio.run(run())
