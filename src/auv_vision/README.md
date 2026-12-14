# auv_vision

YOLO detector for the AUV. Publishes one topic per class + one combined topic:

| Topic | Contents |
|---|---|
| /vision/gate | Gate boxes |
| /vision/ball | ball boxes |
| /vision/drum | drum boxes |
| /vision/pole | pole boxes |
| /vision/detections | all of them (class name in each box) |

Input: `/camera/image_raw`. Message type: `vision_msgs/Detection2DArray`.
A class topic only publishes when that object is seen.

---

## Part 1 - on Windows (now)

1. Unzip `auv_vision.zip` somewhere, e.g. `C:\Users\<you>\auv_ws\src\auv_vision`
2. Unzip `gate_v1.zip` (from Colab) into `auv_vision\models\`
3. Rename inside `models\`:
   - `best.pt` -> `gate_v1.pt`
   - `best_ncnn_model` -> `gate_v1_ncnn_model`

## Part 2 - when the Pi is connected

In PowerShell on Windows (change user, IP and path):

```powershell
ssh devo@192.168.1.25 "mkdir -p ~/auv_ws/src"
scp -r "C:\Users\<you>\auv_ws\src\auv_vision" devo@192.168.1.25:~/auv_ws/src/
ssh devo@192.168.1.25
```

Now you are on the Pi. Install once:

```bash
sudo apt install ros-$ROS_DISTRO-vision-msgs ros-$ROS_DISTRO-cv-bridge ros-$ROS_DISTRO-usb-cam
pip install ultralytics==8.4.225 ncnn
pip install "numpy<2"
```
(Ubuntu 24.04: add `--break-system-packages` to the pip lines.
If 8.4.225 isn't available: `pip install "ultralytics>=8.4" ncnn`)

Build:

```bash
cd ~/auv_ws
colcon build --packages-select auv_vision
source install/setup.bash
```

Run camera + detector together:

```bash
ros2 launch auv_vision vision.launch.py
```

Check (second PowerShell window, ssh in, `source ~/auv_ws/install/setup.bash`):

```bash
ros2 topic list | grep vision
ros2 topic hz /camera/image_raw      # want 15 Hz or more
ros2 topic hz /vision/detections     # want 8 Hz or more with objects in view
ros2 topic echo /vision/gate
```

## Options

```bash
ros2 launch auv_vision vision.launch.py conf:=0.35            # catch more balls
ros2 launch auv_vision vision.launch.py imgsz:=416            # faster if under 8 Hz
ros2 launch auv_vision vision.launch.py video_device:=/dev/video2
ros2 launch auv_vision vision.launch.py model:=gate_v2_ncnn_model
```

Detector alone (no camera): `ros2 run auv_vision gate_detector`

## Adding a new model later (task 32)

Put `gate_v2.pt` and `gate_v2_ncnn_model/` in `models/`, copy to the Pi again,
rebuild, run with `model:=gate_v2_ncnn_model`. No need to edit setup.py.

## Fixes

- `No module named ultralytics` -> run the pip install again (no sudo)
- numpy / cv_bridge error -> `pip install "numpy<2"`
- `Package 'auv_vision' not found` -> `source ~/auv_ws/install/setup.bash`
- Camera not found -> `ls /dev/video*` and pass the right `video_device:=`
