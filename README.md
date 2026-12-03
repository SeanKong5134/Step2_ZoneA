# Step 2 · A 区避障与回线

> 完全独立工程：使用 OpenCV；并内置一份 CSerialPort + SerialLink（从 Step8 拷贝），不链接其它 Step 的代码。

## 运行

```bash
cd Step2_ZoneA
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j$(nproc)
./build/step2 --self-test
```

CLion：打开本文件夹，选 target `step2`，参数 `--self-test`。

## 文件

- `src/main.cpp`：A 区流程（寻迹、绕行、Mock 位姿）；
- `include/obstacle.hpp` / `src/obstacle.cpp`：`Obstacle` 类（检测、标注、测试图）；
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
│   ├── obstacle.hpp
│   ├── protocol.hpp
│   └── serial_link.hpp
├── src/                     # 实现
│   ├── main.cpp
│   ├── obstacle.cpp
│   ├── protocol.cpp
│   └── serial_link.cpp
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

`./build/step2 --self-test` 应输出 `8/8` 个 `[PASS]`，退出码 0。
