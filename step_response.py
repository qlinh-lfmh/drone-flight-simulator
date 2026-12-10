# Tuần 8 - thí nghiệm đáp ứng bậc thang (step response) cho bộ điều khiển xếp tầng của PX4
#
# Cách chạy (trong Ubuntu, đứng ở thư mục src, dùng môi trường mavsdk_env):
#   python step_response.py --test R
#   python step_response.py --test R --set MC_ROLLRATE_P=0.30 MC_PITCHRATE_P=0.30
#   python step_response.py --test P --set MPC_XY_P=1.5 --repeat 3
#
# 4 loại bậc thang, mỗi loại kiểm tra 1 tầng:
#   R: tốc độ xoay roll +60 độ/s trong 0.5s rồi -60 độ/s trong 0.5s  -> tầng 4
#   A: góc roll 0 -> 10 độ, giữ 2s                                       -> tầng 3
#   V: vận tốc hướng Đông 0 -> 2 m/s, giữ 4s                            -> tầng 2
#   P: vị trí hướng Đông 0 -> 2 m, giữ 6s                                -> tầng 1
#
# Mỗi lần bay PX4 tự ghi 1 file .ulg (từ lúc arm tới lúc disarm).
# Script ghi thêm 1 dòng vào logs/experiments.csv để biết file .ulg nào là thí nghiệm gì.
#
# An toàn: nếu drone nghiêng quá MAX_TILT độ (gain xấu làm mất ổn định) thì dừng thí nghiệm,
# trả tham số cũ rồi hạ cánh. Hạ cánh không được (drone đã lật) thì tắt động cơ khẩn cấp.

import os
import csv
import time
import asyncio
import argparse
from datetime import datetime

from mavsdk import System
from mavsdk.action import ActionError
from mavsdk.offboard import PositionNedYaw, VelocityNedYaw, Attitude, AttitudeRate, OffboardError

# dùng lại mấy hàm đã viết ở tuần 7
from offboard_control_mavsdk import (connect, checking_health, arm, land, disarm,
                                     is_armed_now, wait_until_in_air, wait_until_landed)

HEIGHT = 5.0          # (m) độ cao bay thí nghiệm
HOVER_TIME = 5        # (s) đứng yên trước khi tạo bậc thang
HOVER_THRUST = 0.60   # lực đẩy cho bậc R và A (bằng MPC_THR_HOVER), vì 2 loại này PX4 không tự giữ độ cao
MAX_TILT = 60         # (độ) nghiêng quá góc này thì coi như mất ổn định, dừng thí nghiệm
LOG_DIR = "logs"

# góc nghiêng lớn nhất (roll hoặc pitch) đọc được gần nhất, task nền tilt_loop cập nhật liên tục
tilt = {"deg": 0.0}


class TiltError(Exception):
    """Lỗi riêng cho trường hợp drone nghiêng quá MAX_TILT, để phân biệt với lỗi khác."""
    pass


def parse_set(items):
    """Đổi ['MC_ROLLRATE_P=0.30', ...] thành {'MC_ROLLRATE_P': 0.30, ...}"""
    params = {}
    for item in items:
        name, value = item.split("=")
        params[name.strip()] = float(value)
    return params


async def tilt_loop(drone):
    """Chạy nền: đọc góc roll, pitch liên tục, lưu góc lớn hơn (trị tuyệt đối)."""
    async for att in drone.telemetry.attitude_euler():
        tilt["deg"] = max(abs(att.roll_deg), abs(att.pitch_deg))


async def wait(seconds):
    """Giống asyncio.sleep nhưng cứ 0.05s kiểm tra góc nghiêng 1 lần, nghiêng quá thì báo TiltError."""
    end = time.monotonic() + seconds
    while time.monotonic() < end:
        if tilt["deg"] > MAX_TILT:
            raise TiltError(f"nghieng {tilt['deg']:.0f} do (gioi han {MAX_TILT} do)")
        await asyncio.sleep(min(0.05, end - time.monotonic()))


async def restore(drone, old):
    """Trả các tham số về giá trị cũ."""
    for name, value in old.items():
        await drone.param.set_param_float(name, value)
        print(f"Đã trả {name} về {value}")


async def get_position(drone):
    """Đọc vị trí NED hiện tại 1 lần."""
    async for pv in drone.telemetry.position_velocity_ned():
        return pv.position


async def climb(drone):
    """Vào offboard ở mặt đất, arm rồi bay thẳng lên HEIGHT mét ngay trên chỗ đang đứng.
    Trả về vị trí lúc cất cánh để bậc thang P tính từ chỗ này."""
    # cất cánh tại chỗ, không bay về gốc (0, 0): lần bay trước có thể đã hạ cánh ở chỗ khác
    start = await get_position(drone)
    # PX4 bắt buộc phải có setpoint trước khi start offboard
    await drone.offboard.set_position_ned(PositionNedYaw(start.north_m, start.east_m, -HEIGHT, 0.0))
    await drone.offboard.start()
    await arm(drone)
    await wait_until_in_air(drone)

    # chờ lên gần đủ độ cao, tối đa 30s
    for _ in range(300):
        p = await get_position(drone)
        if abs(p.down_m + HEIGHT) < 0.3:
            break
        await wait(0.1)
    print(f"Đã lên {HEIGHT} m, đứng yên {HOVER_TIME}s cho ổn định")
    await wait(HOVER_TIME)
    return start


async def do_step(drone, test, start):
    """Tạo bậc thang theo loại thí nghiệm. mavsdk tự gửi lại setpoint cuối liên tục nên chỉ cần set rồi chờ."""
    print(f"----------STEP {test}----------")

    if test == "R":
        await drone.offboard.set_attitude_rate(AttitudeRate(60.0, 0.0, 0.0, HOVER_THRUST))
        await wait(0.5)
        await drone.offboard.set_attitude_rate(AttitudeRate(-60.0, 0.0, 0.0, HOVER_THRUST))
        await wait(0.5)
        await drone.offboard.set_attitude_rate(AttitudeRate(0.0, 0.0, 0.0, HOVER_THRUST))
        await wait(0.5)

    elif test == "A":
        await drone.offboard.set_attitude(Attitude(10.0, 0.0, 0.0, HOVER_THRUST))
        await wait(2)
        await drone.offboard.set_attitude(Attitude(0.0, 0.0, 0.0, HOVER_THRUST))
        await wait(1)

    elif test == "V":
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0.0, 2.0, 0.0, 0.0))
        await wait(4)
        await drone.offboard.set_velocity_ned(VelocityNedYaw(0.0, 0.0, 0.0, 0.0))
        await wait(3)

    elif test == "P":
        # dịch 2 m về hướng Đông tính từ chỗ cất cánh, rồi quay về chỗ đó
        n, e = start.north_m, start.east_m
        await drone.offboard.set_position_ned(PositionNedYaw(n, e + 2.0, -HEIGHT, 0.0))
        await wait(6)
        await drone.offboard.set_position_ned(PositionNedYaw(n, e, -HEIGHT, 0.0))
        await wait(6)

    # R, A, V xong thì giữ vị trí ngay chỗ đang đứng (R và A có thể bị tụt độ cao một chút)
    if test != "P":
        p = await get_position(drone)
        await drone.offboard.set_position_ned(PositionNedYaw(p.north_m, p.east_m, -HEIGHT, 0.0))
        await wait(3)


async def fly_once(drone, test, old):
    """Bay 1 lần: lên cao -> bậc thang -> hạ cánh. Trả về kết quả để ghi vào experiments.csv."""
    result = "ok"
    try:
        start = await climb(drone)
        await do_step(drone, test, start)
    except TiltError as e:
        result = f"mat on dinh: {e}"
        print(f"[DỪNG] {e} -> trả tham số cũ rồi hạ cánh")
        # trả tham số ngay để lúc hạ cánh drone dùng gain cũ, ổn định hơn
        await restore(drone, old)
    except (OffboardError, RuntimeError, ActionError) as e:
        result = f"loi: {e}"
        print(f"[LỖI] {e}")
        if "COMMAND_DENIED" in str(e):
            # PX4 từ chối arm, hay gặp khi mô phỏng trục trặc (vd: "Battery unhealthy" trong cửa sổ PX4)
            print("PX4 không cho bật động cơ -> xem lý do trong cửa sổ PX4, thường khởi động lại PX4 là được")
    finally:
        # bay xong hay lỗi đều hạ cánh (không gọi offboard.stop vì nó đưa về Hold)
        if await is_armed_now(drone):
            await land(drone)
            try:
                await wait_until_landed(drone)
                await disarm(drone)
            except (RuntimeError, ActionError):
                # thường là drone đã lật, không bao giờ báo "chạm đất" được -> tắt động cơ luôn
                print("[KHẨN CẤP] Không hạ cánh được, tắt động cơ (kill)")
                await drone.action.kill()
                result += " | kill"
    return result


def write_experiment(test, params, run, result):
    """Ghi 1 dòng vào logs/experiments.csv. Giờ ở đây dùng để ghép với tên file .ulg."""
    os.makedirs(LOG_DIR, exist_ok=True)
    path = os.path.join(LOG_DIR, "experiments.csv")
    new_file = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        writer = csv.writer(f)
        if new_file:
            writer.writerow(["time", "test", "params", "run", "result"])
        text = " ".join(f"{k}={v}" for k, v in params.items()) or "default"
        writer.writerow([datetime.now().strftime("%Y-%m-%d %H:%M:%S"), test, text, run, result])


async def experiment(drone, test, params, repeat):
    await connect(drone)
    await checking_health(drone)

    profile = await drone.param.get_param_int("SDLOG_PROFILE")
    if profile != 147:
        print(f"[Chú ý] SDLOG_PROFILE = {profile}, nên đặt 147 để log tốc độ cao")

    # đọc giá trị cũ để lát trả lại
    old = {}
    for name in params:
        old[name] = await drone.param.get_param_float(name)
    if old:
        print("Giá trị cũ (nếu script chết giữa chừng thì gõ các lệnh này trong cửa sổ PX4):")
        for name, value in old.items():
            print(f"  param set {name} {value}")

    watcher = asyncio.create_task(tilt_loop(drone))
    try:
        # đặt giá trị mới rồi đọc lại cho chắc
        for name, value in params.items():
            await drone.param.set_param_float(name, value)
            check = await drone.param.get_param_float(name)
            print(f"{name}: {old[name]} -> {check}")

        for i in range(1, repeat + 1):
            print(f"\n===== Lần {i}/{repeat} - test {test} =====")
            result = await fly_once(drone, test, old)
            write_experiment(test, params, i, result)
            print(f"Kết quả: {result}")
            if result != "ok":
                # lần này hỏng thì các lần sau cũng sẽ hỏng y vậy, không bay nữa
                print("Lần này không bay xong, dừng các lần còn lại")
                break
            await asyncio.sleep(3)  # đợi PX4 đóng file log xong rồi mới bay lần sau
    finally:
        # luôn trả tham số về như cũ, kể cả khi có lỗi
        await restore(drone, old)
        watcher.cancel()
        await asyncio.gather(watcher, return_exceptions=True)


async def run(test, params, repeat):
    drone = System()
    # bắt lỗi ngay trong run (giống tuần 7): để lỗi lọt ra asyncio.run thì chương trình bị treo khi thoát
    try:
        await experiment(drone, test, params, repeat)
    except (RuntimeError, ActionError, OffboardError) as e:
        print(f"[LỖI] {type(e).__name__}: {e}")


def main():
    parser = argparse.ArgumentParser(description="Thí nghiệm bậc thang tuần 8")
    parser.add_argument("--test", required=True, choices=["R", "A", "V", "P"])
    parser.add_argument("--set", nargs="*", default=[], help="vd: MC_ROLLRATE_P=0.30")
    parser.add_argument("--repeat", type=int, default=1)
    args = parser.parse_args()

    try:
        asyncio.run(run(args.test, parse_set(args.set), args.repeat))
    except KeyboardInterrupt:
        print("\n[DỪNG] Ctrl+C. Nếu chưa thấy dòng 'Đã trả ... về ...' thì gõ các lệnh 'param set' "
              "đã in ở đầu vào cửa sổ PX4, rồi kiểm tra drone trong Gazebo.")


if __name__ == "__main__":
    main()
