# Chương trình bay mô phỏng cho Drone

Môi trường bay mô phỏng và các kịch bản bay tự động cho drone bốn cánh quạt.
Đây là sản phẩm Đồ án 1 của nhóm N02, Khoa Kỹ thuật Máy tính, Trường Đại học Công nghệ Thông tin.

Phần mềm điều khiển bay PX4 chạy ngay trên máy tính, Gazebo mô phỏng chuyển động và cảm biến,
còn các chương trình Python ra lệnh bay, đọc file log và tự chấm đạt hay không đạt.

## Sáu kịch bản

| Tên | Drone làm gì | Đạt khi |
|---|---|---|
| `altitude` | Lên 2,5 m, đứng yên 30 giây, hạ cánh | Độ cao lệch không quá 0,5 m |
| `waypoints` | Bay qua 3 điểm rồi quay về | Qua đủ điểm, đúng thứ tự, hạ cánh lệch không quá 2 m |
| `battery` | Pin xuống dưới 7%, PX4 tự quay về | Hạ cánh lệch không quá 2 m |
| `link_loss` | Mất liên lạc, PX4 tự quay về | Quay về sau 17,5 ± 1 giây, hạ cánh lệch không quá 2 m |
| `hold` | Đứng yên 30 giây ở độ cao 1,2 m, không dùng GPS | Lệch ngang không quá 0,5 m, độ cao 1–1,5 m |
| `square` | Bay hình vuông 2 × 2 m, không dùng GPS | Lệch khỏi cạnh không quá 0,5 m, độ cao 1–1,5 m |

Mọi khoảng cách đều tính theo vị trí thật của drone trong Gazebo, không theo vị trí PX4 tự ước lượng.
Riêng `failsafe_battery.py` in khoảng cách theo vị trí PX4 ước lượng.

## Phiên bản

| Thành phần | Phiên bản |
|---|---|
| Hệ điều hành | Ubuntu 24.04, cài thẳng hoặc trong WSL2 trên Windows |
| PX4 | commit `4357049045` (v1.18.0-alpha1) |
| Gazebo | Harmonic, gz-sim 8.11.0 |
| Python | 3.12 |
| MAVSDK-Python | 3.15.3 |
| QGroundControl | 5.0.3 (không bắt buộc) |

Kho phần mềm của Gazebo chỉ giữ bản mới nhất, không còn 8.11.0. Vì vậy các file cài đặt của bản này
được để sẵn trong `setup/gazebo-8.11.0.tar`.

## Cách 1: chạy bằng Docker

Cách này nhanh gọn nhất nếu chỉ cần chạy kịch bản và lấy số liệu. Nó không hiện cửa sổ Gazebo.

```bash
git clone https://github.com/qlinh-lfmh/drone-flight-simulator.git
cd drone-flight-simulator
docker build -t drone-sim .

# một kịch bản, bay 1 lần
docker run --rm --init drone-sim python run_scenarios.py 1 altitude

# cả sáu kịch bản, mỗi kịch bản 1 lần
docker run --rm --init drone-sim
```

Nhớ giữ tham số `--init`, thiếu nó thì lệnh sẽ đứng yên mãi.

Không có card đồ họa thì camera của drone chạy chậm, mỗi chuyến `hold` và `square` mất khoảng 5 phút.
Trong WSL2, thêm các tham số sau để Docker dùng card đồ họa:

```bash
docker run --rm --init --device /dev/dxg -v /usr/lib/wsl:/usr/lib/wsl:ro \
    -e LD_LIBRARY_PATH=/usr/lib/wsl/lib -e GALLIUM_DRIVER=d3d12 \
    -e MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA \
    drone-sim python run_scenarios.py 1 square
```

Muốn giữ lại file kết quả thì đặt tên cho lần chạy rồi chép thư mục `logs` ra ngoài:

```bash
docker run --init --name lan1 drone-sim
docker cp lan1:/home/drone/DroneProject/drone-flight-simulator/logs ket_qua
docker rm lan1
```

## Cách 2: cài lên máy

Dùng cách này khi muốn xem drone bay trong Gazebo hoặc sửa chương trình.
Chương trình cài tải PX4, cài công cụ, cài Gazebo 8.11.0, cài thư viện Python, vá PX4 rồi biên dịch.

```bash
mkdir -p ~/DroneProject && cd ~/DroneProject
git clone https://github.com/qlinh-lfmh/drone-flight-simulator.git
bash drone-flight-simulator/setup/install.sh
```

Sau khi cài xong, thư mục làm việc phải như sau, vì các chương trình tìm file log theo đường dẫn này:

```
~/DroneProject/
├── PX4-Autopilot/
├── mavsdk_env/
└── drone-flight-simulator/
```

Nếu dùng WSL2, bật card đồ họa để Gazebo chạy nhanh hơn.
Máy dùng card hãng khác thì thay chữ `NVIDIA`:

```bash
echo 'export GALLIUM_DRIVER=d3d12' >> ~/.bashrc
echo 'export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA' >> ~/.bashrc
source ~/.bashrc
```

### Bay thử tự động

Đóng PX4, Gazebo và QGroundControl trước, vì chương trình này tự mở và tắt mô phỏng.

```bash
cd ~/DroneProject/drone-flight-simulator
source ../mavsdk_env/bin/activate
python run_scenarios.py 5                 # mọi kịch bản, mỗi kịch bản 5 lần
python run_scenarios.py 1 battery hold    # chỉ hai kịch bản, mỗi cái 1 lần
```

Cuối mỗi chuyến có một trong ba kết quả: `PASSED` là đạt, `FAILED` là bay xong nhưng số đo vượt giới hạn,
`ERROR` là không bay xong. Kết quả được ghi thêm vào `logs/scenario_runs.csv`.

### Bay có cửa sổ Gazebo

Bốn kịch bản đầu dùng drone có GPS:

```bash
# Cửa sổ 1
cd ~/DroneProject/PX4-Autopilot
make px4_sitl gz_x500

# Cửa sổ 2, chạy khi cửa sổ 1 hiện "Ready for takeoff!"
cd ~/DroneProject/drone-flight-simulator
source ../mavsdk_env/bin/activate
python failsafe_battery.py
```

Hai kịch bản `hold` và `square` cần mở sàn hoa văn trước:

```bash
# Cửa sổ 1
cd ~/DroneProject/PX4-Autopilot/build/px4_sitl_default/rootfs && . ./gz_env.sh
gz sim -r ~/DroneProject/drone-flight-simulator/worlds/n02_san_van.sdf

# Cửa sổ 2
cd ~/DroneProject/PX4-Autopilot
PX4_GZ_STANDALONE=1 PX4_GZ_WORLD=n02_san_van make px4_sitl gz_x500_flow

# Cửa sổ 3
cd ~/DroneProject/drone-flight-simulator
source ../mavsdk_env/bin/activate
python scenario_square.py
```

Khi chạy `failsafe_link_loss.py` phải đóng QGroundControl. Nó cũng gửi nhịp tim nên PX4 sẽ tưởng vẫn còn liên lạc.

## Dành cho nhóm N01

- Mẫu drone: `gz_x500_flow`, có camera nhìn xuống và cảm biến khoảng cách, đã tắt GPS.
- Sàn hoa văn: `worlds/n02_san_van.sdf`. Trên sàn xám mặc định drone sẽ trôi mà PX4 không biết.
- Vị trí thật có kèm thời gian nằm trong file log `.ulg`, tên `vehicle_local_position_groundtruth`:
  x là hướng Bắc, y là hướng Đông, z là hướng xuống. Vị trí PX4 ước lượng là `vehicle_local_position`.
- File log nằm ở `~/DroneProject/PX4-Autopilot/build/px4_sitl_default/rootfs/log`.
- Muốn thử thuật toán riêng thì xem `scenario_hold.py` và `scenario_square.py` để biết cách lấy và so vị trí thật.

```python
from pyulog import ULog

log = ULog("duong_dan.ulg", ["vehicle_local_position_groundtruth", "vehicle_local_position"])
real = log.get_dataset("vehicle_local_position_groundtruth").data
print(real["timestamp"], real["x"], real["y"], real["z"])
```

PX4 ước lượng độ cao cao hơn thật khoảng 0,3 m khi không có GPS. Hai kịch bản trên tự bù bằng cảm biến khoảng cách.

## Các file chính

| File | Công việc |
|---|---|
| `run_scenarios.py` | Tự bay mỗi kịch bản nhiều lần và ghi kết quả |
| `scenario_*.py`, `failsafe_*.py` | Sáu kịch bản |
| `simple_simulation.py` | Điều khiển từng bước bằng bàn phím |
| `mission_plan.py` | Tạo và bay nhiệm vụ qua các điểm |
| `offboard_control_mavsdk.py` | Bay hình vuông bằng cách gửi điểm đặt liên tục |
| `step_response.py`, `analyze_step.py` | Thí nghiệm tham số PID |
| `plot_log.py` | Vẽ đường bay, độ cao và mức pin từ file log |
| `drone_telemetry/` | Gói ROS 2 đọc số liệu bay và ghi ra file CSV |
| `worlds/` | Sàn hoa văn |
| `patches/` | Bản vá lỗi PX4 treo khi khởi động `gz_x500_flow` |
| `setup/` | Chương trình cài đặt và gói Gazebo 8.11.0 |

## Lỗi thường gặp

| Hiện tượng | Cách xử lý |
|---|---|
| Lệnh `make` hoặc `gz` không tìm thấy | Đóng cửa sổ lệnh rồi mở lại |
| Drone không lên dù động cơ đã quay | Gazebo của lần trước chưa tắt. Chạy `pkill -f "gz sim"` rồi mở lại |
| `gz_x500_flow` báo `ekf2 missing data` | Chưa áp dụng bản vá trong `patches/` |
| QGroundControl trên Windows không thấy drone trong WSL2 | Gõ `hostname -I` trong WSL2 để lấy địa chỉ đầu tiên. Trong QGroundControl tạo liên kết UDP tới địa chỉ đó, cổng 18570 |
| Gazebo trong WSL2 chạy rất chậm | Bật card đồ họa như ở Cách 2 |
| `PX4 is already running` | Tắt PX4 đang mở rồi chạy lại `run_scenarios.py` |
