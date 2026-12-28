# Bản đóng gói sẵn để chạy các kịch bản, không cần cài gì ngoài Docker
# Tạo:  docker build -t drone-sim .
# Chạy: docker run --rm --init drone-sim python run_scenarios.py 1 altitude
# Phải có --init, thiếu nó thì màn hình ảo không báo lại được và lệnh đứng yên mãi
FROM ubuntu:24.04

RUN apt-get update && apt-get install -y sudo lsb-release ca-certificates git wget xvfb \
    libgl1-mesa-dri libegl-mesa0 libglx-mesa0 procps
RUN useradd -m -s /bin/bash drone && echo "drone ALL=(ALL) NOPASSWD:ALL" > /etc/sudoers.d/drone
USER drone
WORKDIR /home/drone/DroneProject/drone-flight-simulator

# phần cài đặt lâu nên để riêng, sửa mã bay thì không phải cài lại
COPY --chown=drone setup setup
COPY --chown=drone patches patches
COPY --chown=drone requirements.txt .
RUN bash setup/install.sh

COPY --chown=drone . .
ENV PATH=/home/drone/DroneProject/mavsdk_env/bin:$PATH
# camera của drone cần có màn hình mới vẽ được, xvfb là màn hình ảo
ENTRYPOINT ["xvfb-run", "-a"]
CMD ["python", "run_scenarios.py", "1"]
