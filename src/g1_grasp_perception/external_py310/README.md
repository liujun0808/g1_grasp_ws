# YOLO py310 Perception Worker

`yolo_grasp_perception.py` runs outside ROS2 in conda Python3.10. It does not import `rclpy`.

It performs:

```text
RealSense color/depth
  -> YOLO detection
  -> bbox center + depth median patch
  -> camera 3D point
  -> pelvis/base 3D point
  -> fixed downward grasp orientation
  -> TCP JSON to target_pose_bridge.py
```

## 1. Create Conda Environment

```bash
conda create -n g1_perception python=3.10 -y
conda activate g1_perception
python -m pip install -U pip
```

CPU/basic install:

```bash
pip install numpy scipy opencv-python ultralytics pyrealsense2
```

Headless machine:

```bash
pip uninstall -y opencv-python
pip install opencv-python-headless
```

Check imports:

```bash
python -c "import pyrealsense2 as rs; print('pyrealsense2 ok')"
python -c "from ultralytics import YOLO; print('ultralytics ok')"
```

If `pyrealsense2` has no wheel for your G1/aarch64 Python, build the RealSense Python wrapper from Intel `librealsense`, or use an already installed SDK binding.

## 2. Prepare YOLO Weights

Create a local model directory:

```bash
mkdir -p ~/liujun/g1_grasp_ws/models/yolo
```

You may either let Ultralytics auto-download the model on first run, or manually place weights here:

```text
~/liujun/g1_grasp_ws/models/yolo/yolo11n.pt
```

Suggested first tests:

```text
yolo11n.pt or yolov8n.pt  # fastest, good for pipeline test
yolo11s.pt or yolov8s.pt  # more robust, slower
```

## 3. Start ROS2 Bridge

In a ROS2 terminal:

```bash
cd ~/liujun/g1_grasp_ws
source /opt/ros/foxy/setup.bash
source ~/liujun/unitree_ros2-master/install/setup.bash
source install/setup.bash
export G1_PYROKI_PYTHON=$HOME/miniconda3/envs/g1_pyroki/bin/python

ros2 launch g1_grasp_bringup grasp_pipeline.launch.py \
  start_target_bridge:=true \
  dry_run:=true \
  enable_lowcmd:=false
```

## 4. Run One Detection

In a conda py310 terminal:

```bash
conda activate g1_perception
cd ~/liujun/g1_grasp_ws

python src/g1_grasp_perception/external_py310/yolo_grasp_perception.py \
  --once \
  --target-class apple \
  --model models/yolo/yolo11n.pt \
  --dry-run \
  --save-debug /tmp/g1_yolo_debug.jpg
```

After the printed pose looks reasonable, send to the ROS2 bridge:

```bash
python src/g1_grasp_perception/external_py310/yolo_grasp_perception.py \
  --once \
  --target-class apple \
  --model models/yolo/yolo11n.pt
```

## 5. Important Options

```text
--target-class apple          target class name from YOLO model
--conf 0.35                   minimum detection confidence
--selection-policy nearest_center | highest_confidence | nearest_depth
--depth-patch-size 11         median depth window around bbox center
--input-frame optical         RealSense deprojection is normally optical
--offset-x/y/z                manual grasp point offset in pelvis frame
--dry-run                     print JSON without sending TCP
--show                        show debug image if a display is available
```

## 6. Notes

Official YOLO weights can often detect common objects such as `apple`, but success is not guaranteed. If the robot must reliably grasp a specific kind of apple under your real lighting and camera angle, collect a small dataset and fine-tune later.

The script currently uses bbox center depth. For irregular objects, a segmentation model or object mask can improve 3D center estimation.
