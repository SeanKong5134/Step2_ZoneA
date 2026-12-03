# Step 2 · A 区避障、L 型转弯与回线

> 完全独立工程：使用 OpenCV + 内置 CSerialPort/SerialLink；障碍物检测使用 Param 内参、畸变矫正和 PnP。

## 运行

```bash
cd Step2_ZoneA
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
./build/step2 --self-test
```

CLion：打开本文件夹，选 target `step2`，参数 `--self-test`。

## 文件

- `src/main.cpp`：A 区流程（循迹、避障、L 型转弯、Mock 位姿）；
- `include/obstacle.hpp` / `src/obstacle.cpp`：`Obstacle` 类（颜色、畸变矫正、PnP、标注、测试图）；
- `include/area_state_machine.hpp` / `src/area_state_machine.cpp`：循迹/避障/转弯状态机；
- `Param/forwardCam/Cam.yaml`：前视相机完整参数（内参 + 畸变系数 + 图像尺寸）；
- `include/protocol.hpp` / `src/protocol.cpp`：串口帧格式、CRC8、编码、流式 Parser；
- `include/serial_link.hpp` / `src/serial_link.cpp`：串口封装 `SerialLink`；
- `third_party/CSerialPort/`：CSerialPort 库源码（静态编译）；
- `CMakeLists.txt`：构建本项目，注册 `step2\_selftest`；
- 本 README。

## 目录

```text
Step2_ZoneA/
├── CMakeLists.txt
├── README.md
├── include/                 # 公共头文件
│   ├── area_state_machine.hpp
│   ├── obstacle.hpp
│   ├── protocol.hpp
│   └── serial_link.hpp
├── src/                     # 实现
│   ├── area_state_machine.cpp
│   ├── main.cpp
│   ├── obstacle.cpp
│   ├── protocol.cpp
│   └── serial_link.cpp
├── Param/forwardCam/Cam.yaml  # 相机内参/畸变
└── third_party/
    └── CSerialPort/         # 第三方串口库
```

## 使用串口

在 `main.cpp` 中直接：

```cpp
#include "serial_link.hpp"

SerialLink link;
std::string err;
if (!link.open("/dev/ttyUSB0", 115200, &err)) {
    std::cerr << err << std::endl;
}
```

`protocol.hpp` 里的 `proto::Frame`、`makeWheelMove()` 等构造/解析函数也一并可用。

## 障碍物与状态机

- `Obstacle::loadParam()` 读取 `Param/forwardCam/Cam.yaml`；
- 检测到方块后，用 `undistortPoints()` 做畸变矫正；
- 用 100mm 方块的 4 个角点做 `solvePnP()`，输出 `position_mm`（x/y/z）和 `distance_mm`（z）；
- 红色：左绕 250mm → 直行 500mm → 回线；
- 黄色：右绕 200mm → 直行 450mm → 回线；
- `AreaStateMachine` 管理：
  - `LINE_FOLLOW`
  - `AVOID_OBSTACLE`
  - `L_TURN`
  - `FINISHED`
- A 区终点丢线进入 `L_TURN`，左转 90° 后直行 300mm 进入 B 区。

## 距离检测验收配置

CLion 新增运行配置 **Step2-DistanceTest**，参数：

```text
--distance-test /dev/video4 --real-distance 900
```

- `--distance-test /dev/video4`：打开 Integrated Webcam（机器人前视）的 capture 节点；
- `--real-distance 900`：方块放在 900mm 处的真实距离，用于显示误差。

画面会显示：

```text
MEAS 897 mm  REAL 900 mm  ERR -3 mm
```

按 `s` 保存 `distance_test.png`，`q`/ESC 退出。

Integrated Webcam 最高 1280×720，而当前内参是 1920×1080；程序会按比例缩放内参并提示。若要精确验收，请用 1280×720 重新标定，并把 `--param` 指向新的 YAML。  
该模式默认使用 `Param/forwardCam/Cam.yaml`；如果相机实际分辨率与标定分辨率不同，会打印提示并按比例缩放。精确验收应使用同分辨率标定文件。

## 串口回环模式

电脑上插 USB 转串口并短接 RX/TX 后：

```bash
./build/step2 --serial /dev/ttyUSB0
```

流程：

1. 打开串口 115200 8N1；
2. 发送 `R_PI/TRACE`（8 路寻迹位图），由 RX/TX 回环读回并校验；
3. 根据寻迹位图计算误差；
4. 用合成图识别红/黄障碍物，得到绕行方向；
5. 发送 `WHEEL/MOVE`（红色 dir=64 左，黄色 dir=192 右），回读并校验；
6. 对 3 组寻迹位图各执行一次。

如果报 `access denied`，把当前用户加入 `dialout`：

```bash
sudo usermod -aG dialout $USER
```

然后注销重新登录（或 `newgrp dialout`），CLion 也要重开。

> 当前串口模式按 Step8 的 `R_PI/TRACE` 帧接收寻迹信息。  
> 如果寻迹模块是“裸 1 字节”协议而不是 `AA55` 帧，需要在 `SerialLink` 前加一层原始字节读取。

## 验收

`./build/step2 --self-test` 应输出 `13/13` 个 `[PASS]`，退出码 0。
