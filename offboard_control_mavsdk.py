import os
import csv
import time
import math
import asyncio
from datetime import datetime
from mavsdk import System
from mavsdk.action import ActionError
from mavsdk.offboard import PositionNedYaw, OffboardError

CONNECT_TIMEOUT = 30
HEALTH_TIMEOUT = 30
IN_AIR_TIMEOUT = 30
LANDED_TIMEOUT = 60

SETPOINT_RATE_HZ = 20          # Hz gửi setpoint liên tục tới PX4 (PX4 yêu cầu tối thiểu ~2 Hz)
ARRIVAL_RADIUS_M = 0.3         # (m) sai số vị trí chấp nhận được để coi là "đã đến"
ARRIVAL_YAW_DEG = 5.0          # (degree) sai số góc yaw chấp nhận được
WAYPOINT_TIMEOUT = 60          # (s) thời gian tối đa cho mỗi chặng bay
TAKEOFF_DOWN_NED = -5.0        # (m) giá trị "down" trong hệ NED — ÂM nghĩa là đang ở trên mặt đất, càng âm càng bay cao
LOG_RATE_HZ = 10               # Hz ghi vị trí ra file CSV

# Mỗi lần chạy ghi quỹ đạo ra một file CSV riêng trong thư mục logs/
LOG_DIR = "logs"


async def connect(drone):
    print("----------CONNECT----------")

    async def _wait_connected():
        await drone.connect(system_address="udpin://0.0.0.0:14540")
        async for state in drone.core.connection_state():
            if state.is_connected:
                print("Connected!")
                break

    try:
        await asyncio.wait_for(_wait_connected(), timeout=CONNECT_TIMEOUT)
    except asyncio.TimeoutError:
        raise RuntimeError(
            f"Không kết nối được tới drone sau {CONNECT_TIMEOUT}s. "
            "Kiểm tra lại SITL đã chạy chưa và port 14540."
        )


async def checking_health(drone):
    """Offboard bay theo tọa độ cục bộ NED (mét) nên chỉ cần vị trí cục bộ, KHÔNG cần GPS.
    Nhờ vậy chạy được cả trên gz_x500 (GPS) lẫn gz_x500_flow (optical flow, không GPS).
    Không dùng is_armable: cờ này xét theo chế độ hiện tại (Hold), mà Hold cần GPS,
    nên khi không có GPS nó luôn False dù drone vẫn arm được ở chế độ Offboard."""
    print("----------CHECKING HEALTH----------")
    last = None

    async def _wait_healthy():
        nonlocal last
        async for health in drone.telemetry.health():
            last = health
            if health.is_local_position_ok:
                print("Drone Health Is Good!")
                if not health.is_global_position_ok:
                    print("(Không có GPS - bay bằng vị trí cục bộ)")
                break

    try:
        await asyncio.wait_for(_wait_healthy(), timeout=HEALTH_TIMEOUT)
    except asyncio.TimeoutError:
        raise RuntimeError(f"Health check không đạt sau {HEALTH_TIMEOUT}s (health cuối: {last}).")


async def arm(drone):
    print("----------ARM----------")
    await drone.action.arm()
    print("Armed!")


async def disarm(drone):
    print("----------DISARM----------")
    # PX4 thường tự disarm vài giây sau khi hạ cánh (COM_DISARM_LAND), khi đó không cần gửi lệnh nữa
    async for is_armed in drone.telemetry.armed():
        break
    if is_armed:
        await drone.action.disarm()
    print("Disarmed!")


async def is_armed_now(drone):
    """Đọc trạng thái arm một lần."""
    async for is_armed in drone.telemetry.armed():
        return is_armed


async def wait_until_in_air(drone):
    async def _wait_in_air():
        async for is_in_air in drone.telemetry.in_air():
            if is_in_air:
                print("Drone is in the air!")
                break

    try:
        await asyncio.wait_for(_wait_in_air(), timeout=IN_AIR_TIMEOUT)
    except asyncio.TimeoutError:
        raise RuntimeError(f"Drone không cất cánh được sau {IN_AIR_TIMEOUT}s.")


async def land(drone):
    print("----------LAND----------")
    await drone.action.land()
    print("Land command sent!")


async def wait_until_landed(drone):
    async def _wait_landed():
        async for is_in_air in drone.telemetry.in_air():
            if not is_in_air:
                print("Drone has landed!")
                break

    try:
        await asyncio.wait_for(_wait_landed(), timeout=LANDED_TIMEOUT)
    except asyncio.TimeoutError:
        raise RuntimeError(
            f"Drone chưa hạ cánh xong sau {LANDED_TIMEOUT}s. "
            "KHÔNG disarm — kiểm tra thủ công qua QGroundControl."
        )


# ===================== TELEMETRY =====================
# Hai task nền đọc liên tục vị trí NED và góc yaw, lưu giá trị mới nhất vào "state".
# Các hàm khác (kiểm tra tới góc, ghi log) chỉ đọc "state", không mở thêm luồng telemetry.
state = {
    "position": None,   # PositionNed mới nhất (north_m, east_m, down_m)
    "yaw_deg": None,    # góc yaw mới nhất (độ)
}


async def position_loop(drone):
    async for pos_vel in drone.telemetry.position_velocity_ned():
        state["position"] = pos_vel.position


async def attitude_loop(drone):
    async for att in drone.telemetry.attitude_euler():
        state["yaw_deg"] = att.yaw_deg


# ===================== SETPOINT STREAM =====================
# mavsdk_server đã tự gửi lại setpoint cuối cùng ~20 Hz sau khi offboard.start().
# Task nền dưới đây là lớp bảo vệ thêm: chủ động gửi setpoint mới nhất ở tần suất cố định,
# phần chính của chương trình chỉ cần đổi điểm đến qua set_target().

# Biến dùng chung giữa các hàm:
# - "target": điểm đến hiện tại mà task nền sẽ gửi liên tục cho PX4
# - "running": True thì task nền tiếp tục gửi, False thì task nền dừng lại
# - "corner": số thứ tự góc đang bay tới (0 = chưa bay hình vuông), dùng để ghi log
setpoint = {
    "target": PositionNedYaw(0.0, 0.0, TAKEOFF_DOWN_NED, 0.0),
    "running": False,
    "corner": 0,
}


def set_target(north, east, down, yaw_deg):
    """Đổi điểm đến mới. Task nền sẽ tự gửi điểm mới này ở lần gửi tiếp theo."""
    setpoint["target"] = PositionNedYaw(north, east, down, yaw_deg)


async def setpoint_loop(drone):
    """Vòng lặp gửi setpoint liên tục tới PX4 cho tới khi running = False."""
    period = 1.0 / SETPOINT_RATE_HZ  # thời gian nghỉ giữa 2 lần gửi (giây)

    while setpoint["running"]:
        try:
            await drone.offboard.set_position_ned(setpoint["target"])
        except OffboardError as e:
            print(f"[Streamer] set_position_ned lỗi: {e}")
        await asyncio.sleep(period)


def start_setpoint_stream(drone):
    """Bắt đầu chạy task nền gửi setpoint. Trả về task để sau này dừng."""
    setpoint["running"] = True
    task = asyncio.create_task(setpoint_loop(drone))
    return task


async def stop_setpoint_stream(task):
    """Dừng task nền gửi setpoint và chờ nó kết thúc hẳn."""
    setpoint["running"] = False
    # return_exceptions: nếu mavsdk_server đã tắt (Ctrl+C) thì task nền kết thúc bằng lỗi gRPC, bỏ qua lỗi đó
    await asyncio.gather(task, return_exceptions=True)


# ===================== GHI LOG CSV =====================
async def log_loop(path):
    """Ghi vị trí thực tế và điểm đến hiện tại ra file CSV, LOG_RATE_HZ dòng mỗi giây."""
    period = 1.0 / LOG_RATE_HZ
    t0 = time.monotonic()
    with open(path, "w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time_s", "north_m", "east_m", "down_m", "yaw_deg",
                         "target_north_m", "target_east_m", "target_down_m", "target_yaw_deg", "corner"])
        while True:
            p, yaw = state["position"], state["yaw_deg"]
            if p is not None and yaw is not None:
                t = setpoint["target"]
                writer.writerow([f"{time.monotonic() - t0:.2f}",
                                 f"{p.north_m:.3f}", f"{p.east_m:.3f}", f"{p.down_m:.3f}", f"{yaw:.1f}",
                                 t.north_m, t.east_m, t.down_m, t.yaw_deg, setpoint["corner"]])
                f.flush()
            await asyncio.sleep(period)


async def wait_until_reached(north, east, down, yaw_deg):
    """Đợi drone tới gần waypoint (vị trí + yaw) trong giới hạn sai số cho phép.
    Trả về (đã tới hay chưa, thời gian bay chặng này tính bằng giây)."""
    t0 = time.monotonic()
    while time.monotonic() - t0 < WAYPOINT_TIMEOUT:
        p, yaw = state["position"], state["yaw_deg"]
        if p is not None and yaw is not None:
            # Khoảng cách từ vị trí hiện tại tới điểm đến
            dist = math.sqrt(
                (p.north_m - north) ** 2 +
                (p.east_m - east) ** 2 +
                (p.down_m - down) ** 2
            )
            # Độ lệch yaw, quy về khoảng [-180, 180] để 350° và 10° chỉ lệch 20°
            yaw_diff = abs((yaw - yaw_deg + 180) % 360 - 180)
            if dist <= ARRIVAL_RADIUS_M and yaw_diff <= ARRIVAL_YAW_DEG:
                return True, time.monotonic() - t0
        await asyncio.sleep(0.05)

    print(f"[Cảnh báo] Chưa tới waypoint ({north:.1f}, {east:.1f}) sau {WAYPOINT_TIMEOUT}s, bỏ qua và tiếp tục.")
    return False, time.monotonic() - t0


async def fly_square(drone, side_length):
    """Bay hình vuông bằng offboard. Trả về số góc đã tới được."""
    down = TAKEOFF_DOWN_NED
    L = side_length

    # 4 góc hình vuông trong hệ NED, yaw = hướng bay của cạnh đó
    # (0,0)->(L,0): hướng Bắc, yaw 0
    # (L,0)->(L,L): hướng Đông, yaw 90
    # (L,L)->(0,L): hướng Nam, yaw 180
    # (0,L)->(0,0): hướng Tây, yaw 270
    waypoints = [
        (L, 0.0, down, 0.0),
        (L, L, down, 90.0),
        (0.0, L, down, 180.0),
        (0.0, 0.0, down, 270.0),
    ]

    # Vào offboard NGAY KHI CÒN Ở MẶT ĐẤT rồi mới arm (giống ví dụ offboard của PX4).
    # Không dùng action.takeoff(): sau takeoff PX4 tự về Hold, mà Hold cần GPS
    # nên không chạy được trên gz_x500_flow. Ở Offboard, arm xong drone tự bay lên setpoint đầu tiên.
    # PX4 bắt buộc phải có setpoint trước khi chuyển sang offboard.
    set_target(0.0, 0.0, down, 0.0)
    await drone.offboard.set_position_ned(setpoint["target"])
    stream_task = start_setpoint_stream(drone)  # bắt đầu stream setpoint nền liên tục ở tần suất cố định
    reached_count = 0

    try:
        try:
            await drone.offboard.start()
            print("Offboard started successfully!")
        except OffboardError as e:
            print(f"Starting offboard failed: {e}")
            return 0

        await arm(drone)
        await wait_until_in_air(drone)

        print(f"\n--- Climbing to {-down:.1f} m ---")
        reached, elapsed = await wait_until_reached(0.0, 0.0, down, 0.0)
        if not reached:
            # Không lên được độ cao cất cánh thì bay tiếp cũng vô nghĩa: hạ cánh luôn (khối finally)
            print(f"Takeoff altitude NOT reached ({elapsed:.1f} s) - hủy bay hình vuông, hạ cánh.")
            return 0
        print(f"Reached takeoff altitude in {elapsed:.1f} s")

        for i, (north, east, d, yaw) in enumerate(waypoints, start=1):
            print(f"\n--- Flying to corner {i}: N={north:.1f} E={east:.1f} yaw={yaw}° ---")
            setpoint["corner"] = i
            set_target(north, east, d, yaw)
            reached, elapsed = await wait_until_reached(north, east, d, yaw)
            if reached:
                reached_count += 1
                print(f"Reached corner {i} in {elapsed:.1f} s")
            else:
                print(f"Corner {i} NOT reached ({elapsed:.1f} s)")
    finally:
        # Dù bay xong hay lỗi giữa chừng: nếu đang arm thì chuyển thẳng sang Land
        # (Land không cần GPS). Không gọi offboard.stop() vì lệnh đó đưa drone về Hold.
        setpoint["corner"] = 0
        try:
            armed = await is_armed_now(drone)
            if armed:
                await land(drone)
        except Exception as e:
            # Thường gặp khi bấm Ctrl+C: Ctrl+C tắt luôn mavsdk_server nên không gửi lệnh được nữa
            armed = False
            print(f"[Cảnh báo] Không gửi được lệnh hạ cánh ({type(e).__name__}). "
                  "PX4 sẽ tự failsafe khi mất setpoint offboard - theo dõi drone trên QGroundControl.")
        await stop_setpoint_stream(stream_task)
        if armed:
            await wait_until_landed(drone)
            await disarm(drone)

    return reached_count


async def fly(drone, side_length):
    await connect(drone)
    await checking_health(drone)

    os.makedirs(LOG_DIR, exist_ok=True)
    log_path = os.path.join(LOG_DIR, datetime.now().strftime("offboard_%Y%m%d_%H%M%S.csv"))
    print(f"Log file: {log_path}")
    background = [
        asyncio.create_task(position_loop(drone)),
        asyncio.create_task(attitude_loop(drone)),
        asyncio.create_task(log_loop(log_path)),
    ]

    try:
        reached_count = await fly_square(drone, side_length)
        if reached_count == 4:
            print("\nSquare completed: 4/4 corners reached")
            print("[ COMPLETE ]")
        else:
            print(f"\nSQUARE INCOMPLETE: {reached_count}/4 corners reached")
            print("[ INCOMPLETE ]")
    finally:
        for task in background:
            task.cancel()
        await asyncio.gather(*background, return_exceptions=True)


async def run():
    print("[ OFFBOARD CONTROL DRONE FLYING SQUARE SHAPE ]")
    side_length = float(input("- Type the side length (m): "))
    if side_length <= 0:
        print("[LỖI] Độ dài cạnh phải lớn hơn 0.")
        return

    drone = System()
    # Bắt lỗi NGAY TRONG run() (không để lọt ra asyncio.run): nếu lỗi lọt ra ngoài,
    # traceback giữ lại đối tượng drone, mavsdk_server không được tắt và chương trình treo khi thoát.
    try:
        await fly(drone, side_length)
    except (RuntimeError, ActionError, OffboardError) as e:
        print(f"[LỖI] {type(e).__name__}: {e}")


if __name__ == "__main__":
    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        print("\n[DỪNG] Chương trình bị ngắt bằng Ctrl+C. Nếu drone đang bay, PX4 mất setpoint offboard "
              "và tự failsafe (RTL/Land) - theo dõi trên QGroundControl.")
