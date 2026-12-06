import asyncio
import math
from mavsdk import System
from mavsdk.offboard import PositionNedYaw, OffboardError

CONNECT_TIMEOUT = 30
HEALTH_TIMEOUT = 30
IN_AIR_TIMEOUT = 30
LANDED_TIMEOUT = 60

SETPOINT_RATE_HZ = 20          # Hz gửi setpoint liên tục tới PX4; phải đều đặn để tránh PX4 timeout offboard (>500ms không nhận setpoint -> failsafe/giật)
ARRIVAL_RADIUS_M = 0.3         # (m) sai số vị trí chấp nhận được để coi là "đã đến"
ARRIVAL_YAW_DEG = 5.0          # (degree) sai số góc yaw chấp nhận được
WAYPOINT_TIMEOUT = 60          # (s) sai số tối đa cho mỗi chặng bay
TAKEOFF_DOWN_NED = -5.0        # (m) giá trị "down" trong hệ NED — ÂM nghĩa là đang ở trên mặt đất, càng âm càng bay cao


async def connect(drone):
    print("----------CONNECT----------")
    await drone.connect(system_address="udp://:14540")

    async def _wait_connected():
        async for state in drone.core.connection_state():
            if state.is_connected:
                print("Connected!")
                break

    try:
        await asyncio.wait_for(_wait_connected(), timeout=CONNECT_TIMEOUT)
    except asyncio.TimeoutError:
        raise RuntimeError(
            f"Không kết nối được tới drone sau {CONNECT_TIMEOUT}s. "
            "Kiểm tra lại SITL đã chạy chưa và port udp://:14540."
        )


async def checking_health(drone):
    print("----------CHECKING HEALTH----------")

    async def _wait_healthy():
        async for health in drone.telemetry.health():
            if health.is_global_position_ok and health.is_home_position_ok:
                print("Drone Health Is Good!")
                break

    try:
        await asyncio.wait_for(_wait_healthy(), timeout=HEALTH_TIMEOUT)
    except asyncio.TimeoutError:
        raise RuntimeError(f"Health check không đạt sau {HEALTH_TIMEOUT}s.")


async def arm(drone):
    print("----------ARM----------")
    await drone.action.arm()
    print("Armed!")


async def disarm(drone):
    print("----------DISARM----------")
    await drone.action.disarm()
    print("Disarmed!")


async def takeoff(drone):
    print("----------TAKE OFF----------")
    await drone.action.takeoff()
    print("Take off command sent!")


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


# ===================== SETPOINT STREAM =====================
# Task nền chạy độc lập, liên tục gửi setpoint mới nhất tới PX4 ở tần suất cố định.
# Tách rời khỏi logic "chờ đến điểm" để tránh việc jitter của vòng lặp chính
# (do WSL/Gazebo tải nặng) làm gián đoạn luồng setpoint và kích hoạt failsafe offboard.

# Biến dùng chung giữa các hàm:
# - "target": điểm đến hiện tại mà task nền sẽ gửi liên tục cho PX4
# - "running": True thì task nền tiếp tục gửi, False thì task nền dừng lại
setpoint = {
    "target": PositionNedYaw(0.0, 0.0, TAKEOFF_DOWN_NED, 0.0),
    "running": False,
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
    await task


async def wait_until_reached(drone, north, east, down, yaw_deg):
    """Đợi drone tới gần waypoint (vị trí + yaw) trong giới hạn sai số cho phép."""

    async def _wait():
        async for pos_vel in drone.telemetry.position_velocity_ned():
            p = pos_vel.position
            """Tính khoảng cách từ điểm hiện tại so với điểm đến"""
            dist = math.sqrt(
                (p.north_m - north) ** 2 +
                (p.east_m - east) ** 2 +
                (p.down_m - down) ** 2
            )

            """Tính độ lệch góc từ góc hiện tại so với góc cần quay"""
            async for att in drone.telemetry.attitude_euler():
                yaw_diff = abs((att.yaw_deg - yaw_deg + 180) % 360 - 180)
                break

            if dist <= ARRIVAL_RADIUS_M and yaw_diff <= ARRIVAL_YAW_DEG:
                break

    try:
        await asyncio.wait_for(_wait(), timeout=WAYPOINT_TIMEOUT)
    except asyncio.TimeoutError:
        print(f"[Cảnh báo] Chưa tới waypoint ({north:.1f}, {east:.1f}) sau {WAYPOINT_TIMEOUT}s, bỏ qua và tiếp tục.")


async def run():
    drone = System()
    print("[ OFFBOARD CONTROL DRONE FLYING SQUARE SHAPE ]")

    side_length = float(input("- Type the side length (m): "))

    await connect(drone)
    await checking_health(drone)
    await arm(drone)
    await takeoff(drone)
    await wait_until_in_air(drone)

    print("Waiting 3 seconds for stabilization...")
    await asyncio.sleep(3)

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

    # Setpoint ban đầu bắt buộc trước khi start offboard (yêu cầu của PX4)
    set_target(0.0, 0.0, down, 0.0)
    await drone.offboard.set_position_ned(setpoint["target"])

    try:
        await drone.offboard.start()
        print("Offboard started successfully!")
    except OffboardError as e:
        print(f"Starting offboard failed: {e}")
        await land(drone)
        await wait_until_landed(drone)
        await disarm(drone)
        return

    stream_task = start_setpoint_stream(drone)  # bắt đầu stream setpoint nền liên tục ở tần suất cố định

    try:
        for i, (north, east, d, yaw) in enumerate(waypoints, start=1):
            print(f"\n--- Flying to corner {i}: N={north:.1f} E={east:.1f} yaw={yaw}° ---")
            set_target(north, east, d, yaw)
            await wait_until_reached(drone, north, east, d, yaw)

        print("\nSquare mission completed. Stopping offboard...")
    finally:
        await stop_setpoint_stream(stream_task)
        try:
            await drone.offboard.stop()
        except OffboardError as e:
            print(f"Stopping offboard failed: {e}")

        await land(drone)
        await wait_until_landed(drone)
        await disarm(drone)

    print("[ COMPLETE ]")


if __name__ == "__main__":
    try:
        asyncio.run(run())
    except KeyboardInterrupt:
        print("Program interrupted.")
    except RuntimeError as e:
        print(f"[LỖI] {e}")