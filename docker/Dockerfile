# Use the official ROS 2 Jazzy base image
FROM ros:jazzy-ros-base

# Set noninteractive frontend
ENV DEBIAN_FRONTEND=noninteractive

# Setup locales
RUN apt-get update && apt-get install -y locales \
    && locale-gen en_US en_US.UTF-8 \
    && update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8 \
    && export LANG=en_US.UTF-8

RUN apt-get update && apt-get install -y \
    git wget curl gnupg2 lsb-release \
    build-essential cmake udev sudo \
    software-properties-common \
    && rm -rf /var/lib/apt/lists/

# Add Intel RealSense package repository
#RUN apt-key adv --keyserver keyserver.ubuntu.com --recv-key F6E65AC044F831AC80A06380C8B3A55A6F3EFCDE && \
#    add-apt-repository "deb http://realsense-hw-public.s3.amazonaws.com/Debian/apt-repo $(lsb_release -cs) main"

# Install necessary packages
RUN apt-get update && apt-get install -y \
	build-essential \
	ros-jazzy-ros2controlcli \
	ros-jazzy-rqt \
	ros-jazzy-rqt-graph \
	ros-jazzy-ros2-control \
	ros-jazzy-controller-manager \
	ros-jazzy-rviz2 \
    ros-jazzy-pcl-ros \
    ros-jazzy-launch-ros \
    ros-jazzy-ros2launch \
    ros-jazzy-octomap-msgs \
    liboctomap-dev \
	python3-vcstool \
	libeigen3-dev \
	libopencv-dev \
	libboost-all-dev \
	libpcl-dev \
	vim \
	nano \
    usbutils \
	git \
	iputils-ping \
	python3-colcon-common-extensions \
	x11-apps \	
    ros-jazzy-realsense2-camera \
    ros-jazzy-image-tools \
    #ros-jazzy-apriltag-ros \
    ros-jazzy-image-transport \ 
    ros-jazzy-compressed-image-transport \
    ros-jazzy-compressed-depth-image-transport \
	&& rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y \
    python3-scipy \
    ros-jazzy-rmw-zenoh-cpp \
    ros-jazzy-pcl-conversions \
    ros-jazzy-rosbag2 \
    ros-jazzy-image-transport \ 
    ros-jazzy-compressed-image-transport \
    ros-jazzy-compressed-depth-image-transport \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y \
    ros-jazzy-octomap-server \
    ros-jazzy-octomap-rviz-plugins \
    ros-jazzy-joy \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y python3-pip && \
    pip3 install --break-system-packages ros2top \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get install -y \
    nlohmann-json3-dev

# ROS <-> vision glue + Python tooling
RUN apt-get update && apt-get install -y \
    python3-pip \
    python3-numpy \
    ros-jazzy-cv-bridge \
    ros-jazzy-vision-msgs \
    libgl1 \
    libglib2.0-0 \
    && rm -rf /var/lib/apt/lists/*

RUN apt-get update && apt-get upgrade -y && rm -rf /var/lib/apt/lists/*

# Download YOLO and CUDA correctly
# Remove any CPU-only torch that may already be present
RUN pip3 uninstall -y --break-system-packages torch torchvision || true
# CUDA 13 PyTorch wheels (work on Orin / JetPack 7.2, Python 3.12)
RUN pip3 install --no-cache-dir --break-system-packages \
    torch torchvision "numpy<2" \
    --index-url https://download.pytorch.org/whl/cu130 \
    --extra-index-url https://pypi.org/simple
# Libraries that JetPack does not ship but torch needs
RUN pip3 install --no-cache-dir --break-system-packages \
    nvidia-cudnn-cu13 nvidia-nccl-cu13 \
    nvidia-cusparselt-cu13 nvidia-nvshmem-cu13
# Ultralytics LAST so it keeps the CUDA torch
RUN pip3 install --no-cache-dir --break-system-packages \
    ultralytics-opencv-headless "numpy<2"

# Install Livox SDK
WORKDIR /root
RUN git clone https://github.com/Livox-SDK/Livox-SDK2.git && \
    mkdir -p Livox-SDK2/build 
    
RUN cd Livox-SDK2/build && \
    cmake .. && \
    make -j$(nproc) && \
    make install && \
    ldconfig

# Install DSL dependency required by DSP (D*+ planner). Its CMakeLists.txt forces -g -O, which would
# override the Release flags.
WORKDIR /root

RUN git clone https://github.com/jhu-asco/dsl.git && \
    cd dsl && \
    git checkout 61cf588668309e87de209cd95f03a0f792a16c33 && \
    sed -i \
        -e 's/assert(height > 0);/assert(height != nullptr);/' \
        -e 's/assert(width > 0);/assert(width != nullptr);/' \
        lib/utils.cc && \
    sed -i 's/ADD_DEFINITIONS(-g -O /ADD_DEFINITIONS(/' CMakeLists.txt && \
    mkdir -p build && \
    cd build && \
    cmake -DCMAKE_BUILD_TYPE=Release .. && \
    make -j2 && \
    make install && \
    ldconfig && \
    cd / && \
    rm -rf /root/dsl

# RUN   sed -i "s|size: 0.173|size: 0.69|g" /opt/ros/jazzy/share/apriltag_ros/cfg/tags_36h11.yaml

# Create workspace directory
WORKDIR /home/P7_drone_sit_awareness_ws/

# Automatically source ROS and workspace setups in bashrc
RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc && \
    echo "source /home/P7_drone_sit_awareness_ws/install/setup.bash" >> /root/.bashrc

SHELL ["/bin/bash", "-c"]
ENV ROS_DOMAIN_ID=42

#CMD ["bash", "-c", "source", "opt/ros/jazzy/setup.bash"] 
#CMD ["bash", "-c", "cd", "home/P5-Dual_Arm"]
#CMD ["bash", "-c", "source", "install/setup.bash"]
#ENTRYPOINT ["export", "ROS_DOMAIN_ID=69"]
