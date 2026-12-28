# Vẽ đồ thị chuyến bay từ nhật ký của PX4 (tệp .ulg)
# hoặc từ tệp .csv của bài bay hình vuông (offboard_control_mavsdk.py)
# Chạy trong Ubuntu, dùng python3 của hệ thống vì đã có pyulog + matplotlib:
#   python3 plot_log.py đường_dẫn_tới_tệp.ulg
#   python3 plot_log.py logs/offboard_....csv
import os
import sys
import numpy as np
import matplotlib
matplotlib.use("Agg")  # chỉ lưu ảnh, không mở cửa sổ
import matplotlib.pyplot as plt
from pyulog import ULog

ARMING_STATE_ARMED = 2  # số mà PX4 ghi khi động cơ đã mở khóa
CRITICAL_PERCENT = 7    # ngưỡng pin nguy cấp, xuống dưới là PX4 tự quay về
NAV_STATE_RETURN = 5    # số mà PX4 ghi trong nhật ký khi đang tự quay về
OUT_COLOR = "#257de0"
RETURN_COLOR = "#f47230"


def read_flight(ulog):
    status = ulog.get_dataset("vehicle_status").data
    truth = ulog.get_dataset("vehicle_local_position_groundtruth").data

    # lấy chỗ cất cánh làm gốc, trục z của PX4 hướng xuống nên đổi dấu để ra độ cao
    north = truth["x"] - truth["x"][0]
    east = truth["y"] - truth["y"][0]
    altitude = truth["z"][0] - truth["z"]

    is_returning = status["nav_state"] == NAV_STATE_RETURN
    if not is_returning.any():
        sys.exit("PX4 did not return in this flight")
    return_time = status["timestamp"][is_returning][0]
    after = truth["timestamp"] >= return_time
    return north, east, altitude, after


def plot_path(north, east, altitude, after, image_file):
    fig, (top, side) = plt.subplots(1, 2, figsize=(11, 5))

    # nhìn từ trên xuống
    top.plot(east[~after], north[~after], color=OUT_COLOR, lw=4, label="Before return")
    top.plot(east[after], north[after], color=RETURN_COLOR, lw=1.5, label="After return")
    top.set_title("Top view")
    top.set_xlabel("East (m)")
    top.set_ylabel("North (m)")
    top.set_xlim(-20, 20)
    top.set_aspect("equal")

    # nhìn từ bên hông
    side.plot(north[~after], altitude[~after], color=OUT_COLOR, lw=2, label="Before return")
    side.plot(north[after], altitude[after], color=RETURN_COLOR, lw=2, label="After return")
    side.set_title("Side view")
    side.set_xlabel("North (m)")
    side.set_ylabel("Altitude (m)")

    for ax in (top, side):
        ax.plot(0, 0, "k^", ms=9, label="Takeoff point")
        ax.grid(alpha=0.3)
    side.legend()

    fig.tight_layout()
    fig.savefig(image_file, dpi=200)
    print(f"Saved to {image_file}")


def plot_time(ulog, image_file):
    status = ulog.get_dataset("vehicle_status").data
    truth = ulog.get_dataset("vehicle_local_position_groundtruth").data
    battery = ulog.get_dataset("battery_status").data

    # giây thứ 0 là lúc mở khóa động cơ
    arm_time = status["timestamp"][status["arming_state"] == ARMING_STATE_ARMED][0] / 1e6
    return_time = status["timestamp"][status["nav_state"] == NAV_STATE_RETURN][0] / 1e6 - arm_time

    # hai đại lượng khác đơn vị nên vẽ hai khung, dùng chung trục thời gian
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(10, 6), sharex=True)
    top.plot(truth["timestamp"] / 1e6 - arm_time, truth["z"][0] - truth["z"], color=OUT_COLOR, lw=2)
    top.set_ylabel("Altitude (m)")

    bottom.plot(battery["timestamp"] / 1e6 - arm_time, battery["remaining"] * 100, color=OUT_COLOR, lw=2)
    bottom.axhline(CRITICAL_PERCENT, color="gray", ls="--", label=f"Critical level ({CRITICAL_PERCENT}%)")
    bottom.set_ylabel("Battery (%)")
    bottom.set_ylim(0, 105)
    bottom.set_xlabel("Time since arming (s)")

    for ax in (top, bottom):
        ax.axvline(return_time, color=RETURN_COLOR, lw=2, label=f"PX4 starts returning ({return_time:.1f} s)")
        ax.grid(alpha=0.3)
        ax.legend()

    fig.tight_layout()
    fig.savefig(image_file, dpi=200)
    print(f"Saved to {image_file}")


def plot_square(csv_file, image_file):
    data = np.genfromtxt(csv_file, delimiter=",", names=True)
    # corner = 0 là lúc cất cánh hoặc hạ cánh, chưa bay hình vuông
    data = data[data["corner"] > 0]
    north, east = data["north_m"], data["east_m"]

    # cạnh 1 và 3 bay dọc hướng Bắc - Nam nên lệch khỏi cạnh là lệch theo hướng Đông,
    # cạnh 2 và 4 thì ngược lại
    is_north_edge = (data["corner"] == 1) | (data["corner"] == 3)
    error = np.where(is_north_edge, abs(east - data["target_east_m"]), abs(north - data["target_north_m"]))
    print(f"Max error: {error.max():.2f} m, mean error: {error.mean():.2f} m")

    side = data["target_north_m"].max()
    fig, (left, right) = plt.subplots(1, 2, figsize=(11, 5))
    left.plot([0, 0, side, side, 0], [0, side, side, 0, 0], color="gray", ls="--", label="Ideal square")
    left.plot(east, north, color=OUT_COLOR, lw=2, label="Flown path")
    left.plot(0, 0, "k^", ms=9, label="Start")
    left.set_title("Top view")
    left.set_xlabel("East (m)")
    left.set_ylabel("North (m)")
    left.set_aspect("equal")
    left.legend(loc="center")

    right.plot(data["time_s"] - data["time_s"][0], error, color=OUT_COLOR, lw=2)
    right.set_title("Distance from the edge")
    right.set_xlabel("Time (s)")
    right.set_ylabel("Error (m)")

    for ax in (left, right):
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(image_file, dpi=200)
    print(f"Saved to {image_file}")


if __name__ == "__main__":
    log_file = sys.argv[1]
    name = os.path.splitext(os.path.basename(log_file))[0]
    os.makedirs("logs", exist_ok=True)
    if log_file.endswith(".csv"):
        plot_square(log_file, f"logs/{name}.png")
    else:
        ulog = ULog(log_file)
        plot_path(*read_flight(ulog), f"logs/{name}_path.png")
        plot_time(ulog, f"logs/{name}_time.png")
