# Kịch bản 1: cất cánh, giữ độ cao 30 giây rồi hạ cánh
# Chạy: python3 scenario_altitude.py (PX4 và Gazebo phải mở trước, dùng gz_x500)
import os
import csv
import asyncio
from mavsdk import System
from mavsdk.action import ActionError
from failsafe_battery import connect, wait_until_ready, takeoff, wait_for_landing
from failsafe_link_loss import wait_for_log
from scenario_hold import stay_still, read_hold, SETTLE_S

MAX_ERROR_M = 0.5       # tiêu chí đạt: độ cao lệch không quá 0.5 m so với độ cao đặt
RESULT_FILE = "logs/scenario_altitude.csv"


def save_result(target, altitude, error, passed, log_file):
    os.makedirs("logs", exist_ok=True)
    is_new_file = not os.path.exists(RESULT_FILE)
    with open(RESULT_FILE, "a", newline="") as file:
        writer = csv.writer(file)
        if is_new_file:
            writer.writerow(["target_m", "min_altitude_m", "max_altitude_m", "max_error_m", "passed", "log_file"])
        writer.writerow([f"{target:.2f}", f"{altitude.min():.2f}", f"{altitude.max():.2f}",
                         f"{error:.2f}", passed, os.path.basename(log_file)])
    print(f"Saved to {RESULT_FILE}")


async def run():
    drone = System()
    try:
        await connect(drone)
        await wait_until_ready(drone)
        target = await drone.action.get_takeoff_altitude()
        await takeoff(drone)
        await asyncio.sleep(SETTLE_S)
        start_time, end_time = await stay_still(drone)
        await drone.action.land()
        await wait_for_landing(drone)
        log_file = await wait_for_log()
    except TimeoutError:
        print("Timeout at the step above")
        return
    except ActionError as error:
        print(f"PX4 refused the command: {error}")
        return

    # chấm bằng độ cao thật trong Gazebo, không dùng độ cao PX4 tự tính
    _, altitude = read_hold(log_file, start_time, end_time)
    error = abs(altitude - target).max()
    passed = bool(error <= MAX_ERROR_M)
    print(f"Altitude: {altitude.min():.2f} to {altitude.max():.2f} m (target {target:.2f} m)")
    print(f"Max error: {error:.2f} m")
    print("PASSED" if passed else "FAILED")
    save_result(target, altitude, error, passed, log_file)


if __name__ == "__main__":
    asyncio.run(run())
