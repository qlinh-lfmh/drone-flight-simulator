# Kịch bản 2: bay qua các waypoint rồi về điểm cất cánh
# Phần bay dùng nguyên mission_plan.py của Tuần 6, ở đây chỉ thêm phần đo và chấm
# Chạy: python3 scenario_waypoints.py (PX4 và Gazebo phải mở trước, dùng gz_x500)
import os
import csv
import asyncio
import numpy as np
from pyulog import ULog
import mission_plan
from mission_plan import WAYPOINTS_NE_M
from failsafe_link_loss import wait_for_log, MAX_LANDING_DISTANCE_M

RESULT_FILE = "logs/scenario_waypoints.csv"


def read_mission(log_file):
    ulog = ULog(log_file)
    truth = ulog.get_dataset("vehicle_local_position_groundtruth").data
    north = truth["x"] - truth["x"][0]
    east = truth["y"] - truth["y"][0]

    # PX4 chỉ báo finished khi đã qua hết các waypoint (vào trong bán kính 2 m)
    finished = bool(ulog.get_dataset("mission_result").data["finished"].any())

    # tìm lúc drone ở gần từng waypoint nhất: còn cách bao nhiêu mét và vào thời điểm nào
    closest = []
    order = []
    for waypoint_north, waypoint_east in WAYPOINTS_NE_M:
        distance = np.hypot(north - waypoint_north, east - waypoint_east)
        closest.append(distance.min())
        order.append(int(distance.argmin()))
    # thời điểm tăng dần nghĩa là bay đúng thứ tự
    in_order = order == sorted(order)

    landing_distance = np.hypot(north[-1], east[-1])
    return finished, in_order, closest, landing_distance


def save_result(finished, in_order, closest, landing_distance, passed, log_file):
    os.makedirs("logs", exist_ok=True)
    is_new_file = not os.path.exists(RESULT_FILE)
    with open(RESULT_FILE, "a", newline="") as file:
        writer = csv.writer(file)
        if is_new_file:
            writer.writerow(["finished", "in_order", "max_closest_distance_m", "landing_distance_m", "passed", "log_file"])
        writer.writerow([finished, in_order, f"{max(closest):.2f}", f"{landing_distance:.2f}",
                         passed, os.path.basename(log_file)])
    print(f"Saved to {RESULT_FILE}")


async def run():
    # mission_plan.run() tự bắt lỗi và tự cho drone quay về, nên chỉ cần xem nhật ký là biết bay có đủ không
    await mission_plan.run()
    try:
        log_file = await wait_for_log()
    except TimeoutError:
        print("Timeout at the step above")
        return

    finished, in_order, closest, landing_distance = read_mission(log_file)
    passed = bool(finished and in_order and landing_distance <= MAX_LANDING_DISTANCE_M)
    print(f"All waypoints reached: {finished}, in order: {in_order}")
    print("Closest distance to each waypoint:", ", ".join(f"{d:.2f} m" for d in closest))
    print(f"Landing distance: {landing_distance:.2f} m")
    print("PASSED" if passed else "FAILED")
    save_result(finished, in_order, closest, landing_distance, passed, log_file)


if __name__ == "__main__":
    asyncio.run(run())
