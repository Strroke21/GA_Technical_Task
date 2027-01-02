# Vision-Based, GNSS-Denied Terminal Guidance with Altitude-Aided Target-Relative Estimation and PID Control.

<p align="center">
  <img src="https://github.com/Strroke21/GA_Technical_Task/blob/main/kamikaze2.gif" alt="Terminal Guidance" width="500" />
</p>

## System Requirements 
```
Ubuntu 24.04 with ros2 Jazzy
Gazebo garden/harmonic

```

## Install ros2-Jazzy

```
# Install ros2 Jazzy
locale  # verify UTF-8

sudo apt update && sudo apt install -y locales
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

sudo apt install -y software-properties-common curl
sudo add-apt-repository universe -y

export ROS_APT_SOURCE_VERSION=$(curl -s https://github.com | grep -F "tag_name" | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com{ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.$(. /etc/os-release && echo ${UBUNTU_CODENAME:-${VERSION_CODENAME}})_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

sudo apt update
sudo apt upgrade -y
sudo apt install -y ros-jazzy-desktop

pip3 install opencv-python

```

## Install Opencv 4.10

```-
git clone https://github.com/opencv/opencv.git 
git clone https://github.com/opencv/opencv_contrib.git 
cd ~/opencv_contrib
git checkout 4.10.0

cd ~/opencv
git checkout 4.10.0

cmake -S . -B build \
  -D CMAKE_BUILD_TYPE=Release \
  -D CMAKE_INSTALL_PREFIX=/usr/local \
  -D OPENCV_EXTRA_MODULES_PATH=$HOME/opencv_contrib/modules \
  -D BUILD_opencv_tracking=ON \
  -D BUILD_opencv_python3=ON \
  -D WITH_GTK=ON \
  -D BUILD_TESTS=OFF \
  -D BUILD_PERF_TESTS=OFF

make-j$(nproc)
sudo make install

```

## Assumptions made for Terminal Guidance 

- True Height (drone altitude above ground) above ground is always known
- GNSS data is not available (not being used)
- Camera gimbal is locked at 15 deg Pitch, 0 deg Roll, 0 deg Yaw
- drone's max tilt angle is 45 deg in RPY.
- iris_arducopter is being used.

## Install and run

```

# Install and Source the Workspace

cd 

git clone https://github.com/Strroke21/GA_Technical_Task

cd ~/GA_Technical_Task/

colcon build

echo "source ~/GA_Technical_Task/install/setup.bash" >> ~/.bashrc

source ~/.bashrc

#clone this repo for exact world files of gazebo

https://github.com/Strroke21/Ardupilot-PX4-Gazebo

sudo apt update
sudo apt install -y \
    libgstreamer1.0-dev \
    libgstreamer-plugins-base1.0-dev

cd ~/Ardupilot-PX4-Gazebo.git/ardupilot_gazebo

mkdir build && cd build

cmake ..
make -j$(nproc)
sudo make install


echo 'export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/Ardupilot-PX4-Gazebo/ardupilot_gazebo/build:$GZ_SIM_SYSTEM_PLUGIN_PATH' >> ~/.bashrc
echo 'export GZ_SIM_RESOURCE_PATH=$GZ_SIM_RESOURCE_PATH:$HOME/Ardupilot-PX4-Gazebo/ardupilot_gazebo/worlds:$HOME/Ardupilot-PX4-Gazebo/ardupilot_gazebo/models:$HOME/Ardupilot-PX4-Gazebo/PX4-gazebo-models/worlds:$HOME/Ardupilot-PX4-Gazebo/PX4-gazebo-models/models' >> ~/.bashrc

# run gazebo 

gz sim -r -v4 anti_drone.sdf

# run ardupilot sitl 

sim_vehicle.py -v copter --model JSON -I1

# Run the node for gazebo camera using ros2 (in one terminal)

ros2 run sensor-bridge sensors

# Run Terminal guidance target tracking (another terminal) #cpp version

ros2 run sensor-bridge target_tracker

# for python version run (which serves same purpose)

python3 ~/GA_Technical_Task/src/csrt_tracker.py

```

## Terminal Guidance Control System

![alt text](https://github.com/Strroke21/GA_Technical_Task/blob/main/gnc-diagram.png)

## Results
- Target Position: (390, 140)
- Terminal Guidance starting altitude: 135 meters
- Final Altitude at impact: 10.23 meters
- Total Distance Travelled in Terminal Phase: 430.3 meters
- X_error: 3.54 meters
- Y_error: 2.15 meters

### Trajectory Plot (3D)

[Open Interactive 3D Trajectory Viewer](https://raw.githack.com/Strroke21/GA_Technical_Task/main/target_trajectory_20270101_214936.html)
![alt text](https://github.com/Strroke21/GA_Technical_Task/blob/main/3d_trajectory.png)

### Attitude (RPY)

![alt text](https://github.com/Strroke21/GA_Technical_Task/blob/main/uav_attitude_20270101_211355.png)




