# Kịch bản mất liên lạc: ngắt liên lạc giữa chừng để xem PX4 có tự quay về điểm cất cánh không
# Chạy: python3 failsafe_link_loss.py (PX4 và Gazebo phải mở trước)
# Phải đóng QGroundControl, vì nó cũng gửi nhịp tim nên PX4 sẽ tưởng vẫn còn liên lạc
import os
import csv
import glob
import math
import asyncio
import subprocess
from pyulog import ULog
from mavsdk import System
from mavsdk.action import ActionError
from mavsdk.offboard import OffboardError
from failsafe_battery import connect, wait_until_ready, takeoff, fly_away

HOVER_S = 3     # đứng yên một chút cho drone phanh hẳn rồi mới ngắt
LANDING_TIMEOUT_S = 180

LOG_DIR = os.path.expanduser("~/DroneProject/PX4-Autopilot/build/px4_sitl_default/rootfs/log")
NAV_STATE_RETURN = 5    # số mà PX4 ghi trong nhật ký khi đang tự quay về

CONFIGURED_S = 10 + 5   # COM_DL_LOSS_T (chờ mất liên lạc) + COM_FAIL_ACT_T (đứng yên)
# PX4 còn cho nhịp tim đến muộn tối đa 2.5 s rồi mới bắt đầu đếm (HEARTBEAT_TIMEOUT_US)
EXPECTED_S = CONFIGURED_S + 2.5
MAX_ERROR_S = 1                 # tiêu chí đạt: lệch không quá 1 s
MAX_LANDING_DISTANCE_M = 2      # tiêu chí đạt: hạ cánh cách điểm cất cánh không quá 2 m
RESULT_FILE = "logs/failsafe_link_loss.csv"


async def get_px4_time(drone):
    # giờ của PX4, tính bằng giây từ lúc PX4 khởi động, cùng loại giờ với nhật ký bay
    async for odometry in drone.telemetry.odometry():
        return odometry.time_usec / 1e6


async def cut_link(drone):
    await asyncio.sleep(HOVER_S)
    cut_time = await get_px4_time(drone)
    # mavsdk_server là bên gửi nhịp tim, tắt nó đi là PX4 mất liên lạc
    subprocess.run(["pkill", "-KILL", "-x", "mavsdk_server"])
    print(f"Link cut at {cut_time:.2f} s (PX4 time)")
    return cut_time


async def wait_for_log():
    print("Waiting for landing...")
    logs = glob.glob(f"{LOG_DIR}/*/*.ulg")
    log_file = max(logs, key=os.path.getmtime)
    old_size = -1
    async with asyncio.timeout(LANDING_TIMEOUT_S):
        # hạ cánh xong PX4 ngừng ghi, nên tệp không to thêm nữa là biết bay xong
        while os.path.getsize(log_file) != old_size:
            old_size = os.path.getsize(log_file)
            await asyncio.sleep(5)
    print(f"Log file: {log_file}")
    return log_file


def read_log(log_file, cut_time):
    ulog = ULog(log_file)
    status = ulog.get_dataset("vehicle_status").data
    truth = ulog.get_dataset("vehicle_local_position_groundtruth").data

    # lần đầu tiên PX4 chuyển sang chế độ quay về
    is_returning = status["nav_state"] == NAV_STATE_RETURN
    if not is_returning.any():
        return None, None
    return_time = status["timestamp"][is_returning][0] / 1e6
    reaction_s = return_time - cut_time

    # [0] là lúc chưa cất cánh, [-1] là lúc đã hạ cánh
    distance_m = math.hypot(truth["x"][-1] - truth["x"][0], truth["y"][-1] - truth["y"][0])
    return reaction_s, distance_m


def check_result(reaction_s, distance_m):
    if reaction_s is None:
        print("PX4 did not return by itself")
        return False
    error_s = reaction_s - EXPECTED_S
    print(f"Returned after {reaction_s:.2f} s")
    print(f"Error: {error_s:+.2f} s (expected {EXPECTED_S} s), {reaction_s - CONFIGURED_S:+.2f} s (configured {CONFIGURED_S} s)")
    print(f"Landing distance: {distance_m:.2f} m")
    return bool(abs(error_s) <= MAX_ERROR_S and distance_m <= MAX_LANDING_DISTANCE_M)


def save_result(reaction_s, distance_m, passed, log_file):
    os.makedirs("logs", exist_ok=True)
    is_new_file = not os.path.exists(RESULT_FILE)
    with open(RESULT_FILE, "a", newline="") as file:
        writer = csv.writer(file)
        if is_new_file:
            writer.writerow(["reaction_s", "landing_distance_m", "passed", "log_file"])
        if reaction_s is None:
            # không quay về thì để trống số đo, nhưng vẫn ghi lại là lần này không đạt
            writer.writerow(["", "", passed, os.path.basename(log_file)])
        else:
            writer.writerow([f"{reaction_s:.2f}", f"{distance_m:.2f}", passed, os.path.basename(log_file)])
    print(f"Saved to {RESULT_FILE}")


async def run():
    drone = System()
    try:
        await connect(drone)
        await wait_until_ready(drone)
        await takeoff(drone)
        await fly_away(drone)
        cut_time = await cut_link(drone)
        log_file = await wait_for_log()
    except TimeoutError:
        print("Timeout at the step above")
        return
    except (ActionError, OffboardError) as error:
        print(f"PX4 refused the command: {error}")
        return

    reaction_s, distance_m = read_log(log_file, cut_time)
    passed = check_result(reaction_s, distance_m)
    print("PASSED" if passed else "FAILED")
    save_result(reaction_s, distance_m, passed, log_file)


if __name__ == "__main__":
    asyncio.run(run())
