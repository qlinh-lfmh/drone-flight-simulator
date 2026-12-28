# Tự bay mỗi kịch bản nhiều lần và ghi lại đạt hay không, kể cả những lần bay lỗi
# Chạy: python3 run_scenarios.py 5                 (mọi kịch bản, mỗi kịch bản 5 lần)
#       python3 run_scenarios.py 1 square hold     (chỉ các kịch bản có tên, mỗi cái 1 lần)
# Phải đóng PX4, Gazebo và QGroundControl trước khi chạy
import os
import sys
import csv
import glob
import time
import signal
import subprocess

SRC_DIR = os.path.dirname(os.path.abspath(__file__))
BUILD_DIR = os.path.expanduser("~/DroneProject/PX4-Autopilot/build/px4_sitl_default")
LOG_DIR = f"{BUILD_DIR}/rootfs/log"
RESULT_FILE = "logs/scenario_runs.csv"
PX4_LOG = "logs/px4_console.txt"

START_TIMEOUT_S = 60
FLIGHT_TIMEOUT_S = 420      # đủ cho chuyến dài nhất, quá lâu thì coi như bị treo

# tên kịch bản: (tệp cần chạy, mẫu drone)
SCENARIOS = {
    "altitude": ("scenario_altitude.py", "gz_x500"),
    "waypoints": ("scenario_waypoints.py", "gz_x500"),
    "battery": ("failsafe_battery.py", "gz_x500"),
    "link_loss": ("failsafe_link_loss.py", "gz_x500"),
    "hold": ("scenario_hold.py", "gz_x500_flow"),
    "square": ("scenario_square.py", "gz_x500_flow"),
}


def start_program(command, folder, output, env):
    # start_new_session để lúc tắt thì tắt được cả các chương trình con
    return subprocess.Popen(["bash", "-c", command], cwd=folder, env=env, stdin=subprocess.DEVNULL,
                            stdout=output, stderr=subprocess.STDOUT, start_new_session=True)


def start_simulation(model, output):
    env = dict(os.environ, HEADLESS="1", PX4_SIM_MODEL=model)
    programs = []
    if model == "gz_x500_flow":
        # drone không GPS cần sàn vân nên phải mở Gazebo riêng trước
        world = f"{SRC_DIR}/worlds/n02_san_van.sdf"
        programs.append(start_program(f". ./gz_env.sh && exec gz sim -r -s '{world}'", f"{BUILD_DIR}/rootfs",
                                      subprocess.DEVNULL, env))
        env.update(PX4_GZ_STANDALONE="1", PX4_GZ_WORLD="n02_san_van")
        time.sleep(4)
    programs.append(start_program("exec ./bin/px4 -d", BUILD_DIR, output, env))
    return programs


def wait_until_started():
    for _ in range(START_TIMEOUT_S):
        with open(PX4_LOG, errors="ignore") as file:
            if "Startup script returned successfully" in file.read():
                return True
        time.sleep(1)
    return False


def stop_simulation(programs):
    # tắt PX4 trước rồi mới tắt Gazebo
    for program in reversed(programs):
        for stop_signal in (signal.SIGTERM, signal.SIGKILL):
            try:
                os.killpg(program.pid, stop_signal)
            except ProcessLookupError:
                break
            time.sleep(2)
        program.wait()


def fly(script):
    """Chạy một kịch bản. Trả về kết quả và dòng cuối nó in ra."""
    try:
        done = subprocess.run([sys.executable, "-u", script], cwd=SRC_DIR, timeout=FLIGHT_TIMEOUT_S,
                              stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    except subprocess.TimeoutExpired:
        return "ERROR", "Scenario took too long"
    lines = done.stdout.strip().splitlines() or ["No output"]
    print("\n".join("    " + line for line in lines))
    for result in ("PASSED", "FAILED"):
        if result in lines:
            return result, ""
    # không in PASSED hay FAILED nghĩa là lỗi giữa chừng, ghi dòng cuối để biết kẹt ở đâu
    return "ERROR", lines[-1]


def newest_log():
    logs = glob.glob(f"{LOG_DIR}/*/*.ulg")
    return max(logs, key=os.path.getmtime) if logs else ""


def save_run(name, number, result, reason, log_file):
    is_new_file = not os.path.exists(RESULT_FILE)
    with open(RESULT_FILE, "a", newline="") as file:
        writer = csv.writer(file)
        if is_new_file:
            writer.writerow(["scenario", "run", "result", "reason", "log_file"])
        writer.writerow([name, number, result, reason, os.path.basename(log_file)])


def run_once(name, number):
    script, model = SCENARIOS[name]
    old_log = newest_log()
    with open(PX4_LOG, "w") as output:
        programs = start_simulation(model, output)
        try:
            if wait_until_started():
                result, reason = fly(script)
            else:
                result, reason = "ERROR", "PX4 did not start"
        finally:
            stop_simulation(programs)
    log_file = newest_log()
    save_run(name, number, result, reason, "" if log_file == old_log else log_file)
    return result


def main():
    if subprocess.run(["pgrep", "-x", "px4"], stdout=subprocess.DEVNULL).returncode == 0:
        print("PX4 is already running, please close it first")
        return
    runs = int(sys.argv[1])
    names = sys.argv[2:] or list(SCENARIOS)
    os.chdir(SRC_DIR)
    os.makedirs("logs", exist_ok=True)

    summary = {}
    for name in names:
        results = []
        for number in range(1, runs + 1):
            print(f"=== {name}: run {number}/{runs} ===", flush=True)
            results.append(run_once(name, number))
            print(f"=== {name}: run {number}/{runs} {results[-1]} ===", flush=True)
        summary[name] = results.count("PASSED")

    print("\nSummary")
    for name, passed in summary.items():
        print(f"  {name}: {passed}/{runs} passed")
    print(f"Saved to {RESULT_FILE}")


if __name__ == "__main__":
    main()
