# NISHCHAY AUV: Software

Software for **NISHCHAY**, the autonomous underwater vehicle (AUV) built by team **NISHCHAY** for **RoboFest Gujarat 6.0** (AUV challenge).

**Institute:** Gandhinagar Institute of Technology, Gandhinagar University  
**Mentor:** Dr Chandrakant Bhatia

| Member | Role |
|---|---|
| Patel Dev Amit | Team leader: hardware, overall integration |
| Sai Patel | Hardware, electronics, simulation, ROS 2 code |
| Shubham Jajadiya | Hardware, robot and thruster assembly |
| Nandani Solgama | Vision (YOLO) , ROS2 and mission autonomy |

---

## 1. Software stack

| Layer | What we use |
|---|---|
| Main computer | Raspberry Pi 5 (8 GB), Ubuntu 24.04, **ROS 2 Jazzy** |
| Microcontroller | Teensy 4.x with **micro-ROS** (thrusters, sensors) |
| Camera | Logitech C270 (front) via `usb_cam` |
| Sensors | BNO085 9-DOF IMU, Blue Robotics Bar02 depth sensor |
| Vision | **YOLO26n** (Ultralytics), trained on Google Colab, run on the Pi CPU with **NCNN** |
| Simulation | Stonefish |

## 2. How the parts talk to each other

```mermaid
flowchart LR
    CAM[usb_cam<br/>front camera] -->|/camera/image_raw| VIS[auv_vision<br/>YOLO detector]
    VIS -->|/vision/detections<br/>JSON| MIS[auv_mission<br/>state machine]
    VIS -->|/vision/debug_image| WEB[browser view<br/>web_video_server]
    IMU[IMU + depth<br/>Teensy micro-ROS] -->|/yaw, /depth| MIS
    MIS -->|/cmd/depth, /cmd/yaw<br/>/cmd/surge, /cmd/sway| CTRL[control node<br/>in progress]
    TEL[auv_teleop<br/>keyboard] -->|/thrusters/cmd| TEENSY[Teensy<br/>thrusters]
    CTRL --> TEENSY
```

## 3. What is in this repo

```
src/
  auv_vision/     ROS 2 package: YOLO gate detector + trained models
    models/       gate_v2.pt and two NCNN exports for the Pi
    launch/       vision.launch.py (camera + detector together)
  auv_mission/    mission_node.py: mission state machine (PoC run + final run)
  auv_teleop/     ROS 2 package: keyboard tele-operation of all thrusters
training/
  results.png     training curves of the gate model
  results.csv     loss and accuracy for every epoch
  train_args.yaml full training settings
```

## 4. Vision model: `gate_v2`

The AUV finds the gate with a YOLO object detector that we trained ourselves.

| Item | Value |
|---|---|
| Model | YOLO26n (nano), started from the pretrained `yolo26n.pt` |
| Framework | Ultralytics 8.4.228 |
| Classes | 1: `Gate` |
| Trained on | Google Colab, 6 Dec 2026 |
| Epochs | 100 max, early stop with patience 25, so it stopped at epoch 73 |
| Best epoch | 48 (this is the saved model) |
| Batch / image size | 16 / 640 |
| Optimizer | AdamW, lr0 = 0.002 |
| Augmentation | mosaic 0.5, scale 0.9, translate 0.2, rotate ±5°, left-right flip, HSV colour |
| Training time | about 55 minutes |

**Validation results (best epoch):**

| Precision | Recall | mAP50 | mAP50-95 |
|---|---|---|---|
| 0.995 | 1.000 | 0.998 | 0.875 |

![Training curves](training/results.png)

**Running on the robot:** the `.pt` model is exported to **NCNN** so it runs fast on the Raspberry Pi 5 CPU (no GPU). There are two sizes:

| File | Input size | Use |
|---|---|---|
| `gate_v2_480x640_ncnn_model` | 480 × 640 | default, more accurate |
| `gate_v2_384x512_ncnn_model` | 384 × 512 | faster, if the frame rate is too low |

**What the detector sends to the mission** (`/vision/detections`, every frame):

```json
{"objects":[{"label":"gate","cam":"front","cx":0.1,"cy":0.0,"w":0.4,"h":0.3,"conf":0.9}]}
```
`cx, cy` = box centre from −1 to +1 (0 = image centre), `w, h` = box size as a fraction of the image. The mission uses these numbers to centre the robot on the gate and to tell when it is close enough to pass through.

The detector also draws the boxes on the camera image (`/vision/debug_image`) and can record this video (`record:=true`).

## 5. Mission autonomy (`auv_mission`)

A plain Python state machine. It only reads topics and sends orders (depth, heading, forward/side effort). A separate control node turns these orders into thruster commands.

- **PoC run** (`mission:=poc`): wait for start, dive, hold depth, go out and back, pass the gate, look for targets, drop, surface.
- **Final run** (`mission:=finale`): gate forward and reverse (with U-turns), QR search, go to the green mat, scan drums (blue / pinger / red), drop the ball, return through the gate and surface.
- Safety: surfaces on a leak signal or on timeouts. Saves a log after each run and can draw a 2D map from it (`--plot`).

## 6. How to run (on the Pi)

```bash
# install once
sudo apt install ros-jazzy-vision-msgs ros-jazzy-cv-bridge ros-jazzy-usb-cam
pip install "ultralytics>=8.4" ncnn "numpy<2" --break-system-packages

# build
cd ~/auv_ws && colcon build && source install/setup.bash

# camera + gate detector
ros2 launch auv_vision vision.launch.py
ros2 launch auv_vision vision.launch.py model:=gate_v2_384x512_ncnn_model   # faster model

# keyboard control
ros2 run auv_teleop keyboard_teleop

# mission
python3 src/auv_mission/mission_node.py --ros-args -p mission:=poc
```

More details: [`src/auv_vision/README.md`](src/auv_vision/README.md), [`src/auv_teleop/README.md`](src/auv_teleop/README.md).

## 7. Status

**Done**
- ROS 2 Jazzy set up on the Raspberry Pi 5
- Keyboard tele-operation package with a thruster mixing matrix and unit tests
- Gate detection model trained (mAP50 0.998) and exported to NCNN for the Pi
- ROS 2 vision node: per-class topics, mission JSON, debug view, video recording
- Mission state machine for the PoC run and the final run

**Next**
- Control node (depth and heading hold) between the mission and the thrusters
- Set the teleop mixing matrix to our real 8-thruster layout
- Collect our own pool images and retrain (gate + drums)
- Green mat, QR and down-camera detection
- Testing in water
