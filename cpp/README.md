# 相机核心与独立调试工具

ROS 的 `camera_ros_node` 与独立程序共用 `radar_core`。车体检测器先选出车辆，装甲检测器再从每辆车的裁剪图中选择置信度最高的装甲板。多辆车共用一张画布，放不下的大车单独推理。

## 无相机回归

在仓库根目录进入 `cpp`，使用 OpenCV 4、yaml-cpp 和 C++17 编译器。所有独立程序默认从当前目录读取 `configs/config.yaml`，其中的 `paths.project_root` 默认为 `..`。

```bash
cd cpp
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release -DRADAR_WITH_TENSORRT=OFF
cmake --build build -j2
./build/yolo_bench
./build/radar_main --test --bench
```

第一条运行命令只测车体模型。第二条使用测试图跑完整流程，跳过预热帧，报告写入仓库下的 `outputs/bench/camera.md`。移除 `--bench` 可显示图像，按 Esc 或 q 退出。`--test` 优先读取配置的测试视频，视频路径为空时使用测试图。

## 接入设备

- CMake 默认查找海康 MVS（`/opt/MVS` 或 `MVS_ROOT`）。先用 `./build/hik_viewer configs/config.yaml hik` 检查取流，关闭预览后再启动识别。USB 相机使用 `video` 模式。
- OpenCV DNN 使用 FP32 ONNX，在仓库根目录执行 `python3 scripts/restore_assets.py models` 恢复权重。TensorRT 需要 CUDA、TensorRT 开发库和匹配本机的引擎。配置时添加 `-DRADAR_WITH_TENSORRT=ON`，运行配置中设置 `global.infer_backend: tensorrt`。显式启用而依赖缺失时构建会失败。
- 直连模式使用红蓝方各自的地面和高台单应矩阵。优先加载 `configs/calib_*.yaml`，失败后尝试 `resources/calibration` 中的 NPY。更换机位后需重新标定。可用 `python3 tools/export_calib_to_yaml.py ../resources/calibration/arrays_test_blue.npy -o /tmp/calib_blue.yaml` 导出并核对矩阵。

## ROS 图像输入

`camera_mode:=ros_image` 使用图像时间戳及光学坐标系。发布同时间戳、同光学坐标系的 CameraInfo，固定内参也可使用零时间戳。确保 TF 能在成像时刻从光学坐标系变换到 `field`。相机节点用车体框底边中心与地面求交，缺少内参或 TF 时仅保留二维检测。Gazebo 的 `/camera/image_raw` 带畸变，对应相机参数 `image_is_undistorted: false` 和融合参数 `image_is_distorted: true`。输入已去畸变的图像时两项同时反转，并让 K 与实际图像匹配。
