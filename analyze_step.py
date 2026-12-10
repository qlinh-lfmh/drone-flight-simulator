# Cách chạy (trong Ubuntu, dùng python3 của hệ thống vì đã có pyulog + matplotlib):
#   python3 analyze_step.py --test R a.ulg
#   python3 analyze_step.py --test R a.ulg b.ulg c.ulg --label "P=0.08" "P=0.15" "P=0.30"
#
# Chỉ số:
#   t_r  : thời gian đi từ 10% tới 90% bước nhảy
#   %OS  : (đỉnh - giá trị mong muốn) / bước nhảy * 100
#   t_s  : thời gian để vào dải +-5% bước nhảy và ở luôn trong đó
#   ess  : sai số trung bình (trị tuyệt đối) ở đoạn cuối
#   rms  : sai số trung bình bình phương trên cả đoạn

import os
import csv
import math
import argparse

import numpy as np
import matplotlib
matplotlib.use("Agg")  # chỉ lưu ảnh, không mở cửa sổ
import matplotlib.pyplot as plt
from pyulog import ULog

# với mỗi loại thí nghiệm: bảng mong muốn, cột, bảng thực tế, cột, đơn vị,
# biên độ bước nhảy, thời gian giữ bậc (s), độ dài đoạn cuối để tính ess (s)
TESTS = {
    "R": ("vehicle_rates_setpoint", "roll", "vehicle_angular_velocity", "xyz[0]", "độ/s", 60, 0.5, 0.1),
    "A": ("vehicle_attitude_setpoint", "q_d", "vehicle_attitude", "q", "độ", 10, 2.0, 0.5),
    "V": ("vehicle_local_position_setpoint", "vy", "vehicle_local_position", "vy", "m/s", 2, 4.0, 1.0),
    "P": ("vehicle_local_position_setpoint", "y", "vehicle_local_position", "y", "m", 2, 6.0, 1.0),
}

LOG_DIR = "logs"


def quat_to_roll(q0, q1, q2, q3):
    """Đổi quaternion ra góc roll (độ)."""
    return np.degrees(np.arctan2(2 * (q0 * q1 + q2 * q3), 1 - 2 * (q1 * q1 + q2 * q2)))


def read_topic(ulog, topic, field, test):
    """Lấy (thời gian, giá trị) của 1 cột trong 1 bảng. Thời gian tính bằng giây."""
    d = ulog.get_dataset(topic).data
    t = (d["timestamp"] - ulog.start_timestamp) / 1e6

    if test == "A":
        y = quat_to_roll(d[field + "[0]"], d[field + "[1]"], d[field + "[2]"], d[field + "[3]"])
    else:
        y = d[field].astype(float)
        if test == "R":
            y = np.degrees(y)  # PX4 lưu rad/s

    # bỏ các dòng hỏng (NaN, thời gian âm) hay gặp ở đầu bảng setpoint
    ok = np.isfinite(y) & (t >= 0) & (t < 1e5)
    return t[ok], y[ok]


def find_step(t_sp, sp, amp, after=None):
    """Thời điểm lệnh nhảy bậc = lần đầu tiên setpoint đổi đột ngột hơn nửa biên độ giữa 2 mẫu liền nhau.
    Xét bước nhảy chứ không xét giá trị, vì drone có thể cất cánh ở chỗ khác 0 (loại P)."""
    # bỏ qua 5s đầu (lúc arm, cất cánh setpoint có thể nhảy), bậc thang thật luôn ở sau đoạn đứng yên
    if after is None:
        after = t_sp[0] + 5
    jump = (np.abs(np.diff(sp)) > amp / 2) & (t_sp[1:] > after)
    for i in np.where(jump)[0]:
        t = t_sp[i + 1]
        # lúc mới chuyển mode, setpoint cũ và mới chen nhau nên có gai 1 mẫu
        # -> bậc thật phải khác mức 0.1s trước, và giữ ở mức mới suốt 0.1s sau
        win = sp[(t_sp >= t - 0.1) & (t_sp < t)]
        before = np.median(win) if len(win) > 0 else sp[i]  # topic ghi thưa thì lấy mẫu liền trước
        after = sp[(t_sp >= t) & (t_sp < t + 0.1)]
        if np.all(np.abs(after - before) > amp / 2):
            return t
    return None


def analyze(path, test):
    sp_topic, sp_field, act_topic, act_field, unit, amp, hold, tail = TESTS[test]
    ulog = ULog(path, [sp_topic, act_topic])

    t_sp, sp = read_topic(ulog, sp_topic, sp_field, test)
    t_act, act = read_topic(ulog, act_topic, act_field, test)

    t0 = find_step(t_sp, sp, amp)
    if t0 is None:
        print(f"{path}: không tìm thấy bậc thang")
        return None
    if test == "R":
        # nửa đầu +60 bị cắt ngắn không đều do PX4 chuyển mode trễ -> đo ở cạnh đảo chiều +60 -> -60
        t0 = find_step(t_sp, sp, amp, after=t0 + 0.05)
        if t0 is None:
            print(f"{path}: không tìm thấy cạnh đảo chiều")
            return None

    # giá trị mong muốn trước và sau lúc nhảy
    win = sp[(t_sp >= t0 - 0.1) & (t_sp < t0)]
    sp_old = np.median(win) if len(win) > 0 else sp[t_sp < t0][-1]
    sp_new = np.median(sp[(t_sp >= t0) & (t_sp < t0 + hold)])
    step = sp_new - sp_old

    # đoạn giữ bậc kết thúc khi lệnh rời mức mới (loại A drone vào mode chậm nên giữ thật ngắn hơn hold)
    leave = np.where((t_sp > t0) & (np.abs(sp - sp_new) > abs(step) / 2))[0]
    t_end = min(t0 + hold, t_sp[leave[0]]) if len(leave) > 0 else t0 + hold
    hold = t_end - t0 - 0.1  # bỏ 0.1s cuối cho khỏi dính lúc lệnh đổi
    m = (t_act >= t0) & (t_act < t0 + hold)
    tt = t_act[m] - t0
    y = act[m]
    e = sp_new - y

    # t_r: 10% -> 90%
    y10 = sp_old + 0.1 * step
    y90 = sp_old + 0.9 * step
    i10 = np.argmax((y - y10) * np.sign(step) >= 0)
    i90 = np.argmax((y - y90) * np.sign(step) >= 0)
    t_r = tt[i90] - tt[i10] if i90 > i10 else float("nan")

    # %OS
    peak = y.max() if step > 0 else y.min()
    os_pct = max(0.0, (peak - sp_new) / step * 100)

    # t_s: lần cuối cùng còn nằm ngoài dải 5%
    outside = np.where(np.abs(e) > 0.05 * abs(step))[0]
    if len(outside) == 0:
        t_s = 0.0
    elif outside[-1] == len(tt) - 1:
        t_s = float("nan")  # tới cuối đoạn vẫn chưa vào dải
    else:
        t_s = tt[outside[-1] + 1]

    ess = np.mean(np.abs(e[tt > hold - tail]))
    rms = math.sqrt(np.mean(e ** 2))

    return {
        "file": os.path.basename(path), "test": test, "t_step": t0,
        "t_r": t_r, "os": os_pct, "t_s": t_s, "ess": ess, "rms": rms,
        # để vẽ: trừ đi giá trị trước lúc nhảy để mọi lần bay đều bắt đầu từ 0 (loại P cất cánh mỗi lần 1 chỗ)
        "plot_sp": (t_sp - t0, sp - sp_old), "plot_act": (t_act - t0, act - sp_old),
        "unit": unit, "hold": hold,
    }


def save_results(results, labels):
    os.makedirs(LOG_DIR, exist_ok=True)
    path = os.path.join(LOG_DIR, "results.csv")
    new_file = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        writer = csv.writer(f)
        if new_file:
            writer.writerow(["file", "label", "test", "t_r_s", "os_pct", "t_s_s", "ess", "rms"])
        for r, lb in zip(results, labels):
            writer.writerow([r["file"], lb, r["test"], f"{r['t_r']:.3f}", f"{r['os']:.1f}",
                             f"{r['t_s']:.3f}", f"{r['ess']:.4f}", f"{r['rms']:.4f}"])


def plot(results, labels, test):
    fig, ax = plt.subplots(figsize=(10, 5))
    unit, hold = results[0]["unit"], results[0]["hold"]

    for i, (r, lb) in enumerate(zip(results, labels)):
        t, y = r["plot_act"]
        m = (t > -1) & (t < hold + 2)
        ax.plot(t[m], y[m], color=f"C{i}", lw=1.8, label=f"{lb} (thực tế)")
    # setpoint giống nhau giữa các lần nên vẽ 1 lần là đủ
    t, y = results[0]["plot_sp"]
    m = (t > -1) & (t < hold + 2)
    ax.step(t[m], y[m], "k--", where="post", lw=1.2, label="mong muốn")

    ax.set_xlabel("thời gian tính từ lúc nhảy bậc (s)")
    ax.set_ylabel(f"thay đổi so với lúc trước bậc thang ({unit})")
    ax.set_title(f"Đáp ứng bậc thang - loại {test}")
    ax.grid(alpha=0.3)
    ax.legend()

    os.makedirs(os.path.join(LOG_DIR, "plots"), exist_ok=True)
    name = "step_" + test + "_" + "_".join(lb.replace("=", "").replace(" ", "") for lb in labels) + ".png"
    out = os.path.join(LOG_DIR, "plots", name)
    fig.tight_layout()
    fig.savefig(out, dpi=200)
    print(f"\nĐã lưu đồ thị: {out}")


def main():
    parser = argparse.ArgumentParser(description="Phân tích log bậc thang tuần 8")
    parser.add_argument("--test", required=True, choices=list(TESTS))
    parser.add_argument("files", nargs="+")
    parser.add_argument("--label", nargs="*", default=None)
    args = parser.parse_args()

    labels = args.label if args.label else [os.path.basename(f) for f in args.files]

    results, used_labels = [], []
    for f, lb in zip(args.files, labels):
        r = analyze(f, args.test)
        if r:
            results.append(r)
            used_labels.append(lb)

    if not results:
        return

    print(f"\n{'label':<20}{'t_r (s)':>10}{'%OS':>8}{'t_s (s)':>10}{'ess':>10}{'rms':>10}")
    for r, lb in zip(results, used_labels):
        print(f"{lb:<20}{r['t_r']:>10.3f}{r['os']:>8.1f}{r['t_s']:>10.3f}{r['ess']:>10.4f}{r['rms']:>10.4f}")

    save_results(results, used_labels)
    plot(results, used_labels, args.test)


if __name__ == "__main__":
    main()
