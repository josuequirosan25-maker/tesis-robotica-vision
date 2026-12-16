FROM osrf/ros:jazzy-desktop

ENV DEBIAN_FRONTEND=noninteractive
ENV PIP_BREAK_SYSTEM_PACKAGES=1

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-pip \
    python3-venv \
    python3-opencv \
    v4l-utils \
    usbutils \
    ros-jazzy-realsense2-camera \
    ros-jazzy-librealsense2* \
    ros-jazzy-ros2-control \
    ros-jazzy-ros2-controllers \
    ros-jazzy-moveit \
    && rm -rf /var/lib/apt/lists/*

RUN pip install --no-cache-dir --prefer-binary \
    "numpy==1.26.4" \
    torch torchvision --index-url https://download.pytorch.org/whl/cpu

RUN pip install --no-cache-dir --prefer-binary \
    "numpy==1.26.4" \
    pyrealsense2 \
    pyserial \
    ultralytics \
    huggingface-hub \
    safetensors \
    einops && \
    pip install --no-cache-dir --no-deps lerobot

RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc

WORKDIR /workspace
CMD ["bash"]
