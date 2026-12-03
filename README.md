# Step 2 · 摄像头验收测试

实时打开相机，拿着摄像头接近物块，窗口中显示：

- 物块框；
- 颜色（RED/YELLOW）；
- 测距距离；
- PnP 位置；
- 当前决策；
- 底部滚动日志（时间戳 + 帧内容）。

日志同时追加写入项目根目录的 `acceptance_log.txt`。

## 运行

CLion 选择 run configuration：

```text
Step2-Acceptance
```

**Program arguments 留空**。

参数在 `src/main.cpp` 顶部：

| 常量 | 默认值 | 作用 |
|---|---|---|
| `kCameraSource` | `/dev/video4` | 相机设备 |
| `kParamPath` | `Param/forwardCam/cameraCalib_1.yml` | 前视参数 |
| `kStopDistanceMm` | `200` | 小于该距离决策 STOP |
| `kAvoidDistanceMm` | `1200` | 大于该距离决策 FORWARD |
| `kLogEveryFrames` | `30` | 至少每 30 帧记一条日志 |
| `kWindowLogLines` | `5` | 窗口底部显示几行日志 |

## 决策

| 条件 | 决策 |
|---|---|
| 没有物块 | `NO_TARGET` |
| 距离 > 1200mm | `FORWARD` |
| 距离 ≤ 200mm | `STOP` |
| 红色，200~1200mm | `AVOID_LEFT` |
| 黄色，200~1200mm | `AVOID_RIGHT` |
| 颜色未知 | `HOLD` |

## 按键

- `q` / `ESC`：退出；
- `s`：保存 `acceptance_shot.png`。

## 参数

当前前视参数：

```text
Param/forwardCam/cameraCalib_1.yml
1280×720
```

相机必须是 `/dev/video4` 的 capture 节点；`/dev/video5` 是 metadata，不能用。

## 日志示例

```text
2026-12-03 17:40:12.123 frame=30 decision=FORWARD color=RED dist=1450mm box=(530,300,120,120) pnp=(10,80,1440)
2026-12-03 17:40:15.456 frame=90 decision=AVOID_LEFT color=RED dist=880mm box=(560,310,160,160) pnp=(12,90,870)
```
