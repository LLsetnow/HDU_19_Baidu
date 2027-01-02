# HDU_19_Baidu

> 杭州电子科技大学（HDU）第十九届全国大学生智能汽车竞赛 · **百度完全模型组** 参赛代码——基于百度 EdgeBoard 的「传统图像巡线 + YOLOv3 目标检测」双通道智能车方案。

![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C?logo=cplusplus&logoColor=white)
![CMake](https://img.shields.io/badge/build-CMake%20%E2%89%A5%203.5.1-064F8C?logo=cmake&logoColor=white)
![Platform](https://img.shields.io/badge/platform-Baidu%20EdgeBoard-2932E1)
![Contest](https://img.shields.io/badge/%E7%AC%AC%E5%8D%81%E4%B9%9D%E5%B1%8A%E6%99%BA%E8%83%BD%E8%BD%A6%E7%AB%9E%E8%B5%9B-%E7%99%BE%E5%BA%A6%E5%AE%8C%E5%85%A8%E6%A8%A1%E5%9E%8B%E7%BB%84-FF6A00)
![License](https://img.shields.io/badge/%E4%BB%85%E4%BE%9B%E5%AD%A6%E4%B9%A0%E4%BA%A4%E6%B5%81-%E8%AF%B7%E5%8B%BF%E5%95%86%E7%94%A8-lightgrey)

## What the car sees

For the 19th National University Students Intelligent Car Race, our team at Hangzhou Dianzi University ran two vision tasks on a Baidu EdgeBoard. In the public **6.4** code, one loop follows the track edges, while a separate thread runs YOLOv3 to identify course elements. This lets the car update its steering while inference is still running.

By August, we had added separate handling for different roundabout sizes and vehicle classes. Our team kept two builds labeled **0818**. One controlled the car. The other let us step through stored frames on the EdgeBoard with steering disabled, so we could examine how the lane estimate changed near an obstacle.

### How does an obstacle change the lane estimate?

| Clear lane | Cone | Dark obstacle |
| --- | --- | --- |
| ![A straight red centerline runs between the edges of the white track.](docs/media/diag-clear.webp) | ![A yellow box marks a cone. The red centerline bends left near it.](docs/media/diag-cone.webp) | ![A dark block cuts into the right edge of the white lane. The red line curves to its left.](docs/media/diag-obstacle.webp) |

Each column is a single image from our team’s **0818** debugging archive. The top shows an annotated camera crop. The bottom shows the binary mask and lane boundaries. The red line marks the estimated center of the lane. Both panels retain the original program annotations.

On the clear stretch the estimate runs straight. Near the cone it bends left. In the last example, the dark obstacle blends into the background of the mask, making the track appear narrower. These independent examples document perception only. They cannot tell us how closely the car followed the estimated line.

**版本与图示说明**　本仓库保留 6.4 源码。团队后续在 0818 工程中区分了不同尺寸的环岛与不同车辆类别，并可在关闭舵机输出的板端环境中逐帧检查存图。上排保留程序绘制的状态和读数，下排为原始算法输出。红线为估计中线，不能据此推断实车行驶轨迹。

### Full competition run

[![The model car on the competition course](docs/media/competition-run.webp)](docs/media/competition-run.mp4)

[Watch the full run (MP4, 25 s)](docs/media/competition-run.mp4) · [Portfolio player](https://portfolio.akai.ink/#competition-run)

The car completes its run at the 19th National University Students Intelligent Car Race. The clip keeps all the original frames at their original pace. The public version is silent and applies localized blur to spectator faces.

### Track tests filmed from the sidelines

| Linked turns | Hairpin turn | S-bends from above |
| --- | --- | --- |
| [![The car rounds the near bend and continues through the turns farther back.](docs/media/multi-turn.webp)](docs/media/multi-turn.mp4) | [![The car approaches on the straight, rounds the hairpin and continues along the return straight.](docs/media/hairpin.webp)](docs/media/hairpin.mp4) | [![An overhead view shows the car winding through a tight S-shaped section.](docs/media/s-bends.webp)](docs/media/s-bends.mp4) |
| [Play MP4](docs/media/multi-turn.mp4) | [Play MP4](docs/media/hairpin.mp4) | [Play MP4](docs/media/s-bends.mp4) |

Each silent clip shows a continuous excerpt at the source playback rate. [Play the clips in the portfolio](https://portfolio.akai.ink/#smartcar).

### Dataset stills

We collected these separate [dataset images](SmartCC%2B%2B%206.4/res/samples/output_video2.mp4) to develop the vision pipeline. Frame numbers start at zero.

| Striped line | Right bend | Cone section |
| --- | --- | --- |
| ![Front wheels in the foreground and a striped line across the track](docs/media/track-20.webp) | ![The white lane curves right across the camera view](docs/media/track-99.webp) | ![Yellow cones mark a path across the blue floor](docs/media/track-910.webp) |
| Frame 20 | Frame 99 | Frame 910 |

### From a camera crop to a binary mask

| Camera range reference | Cropped view | Binary mask |
| --- | --- | --- |
| ![Onboard view with the original distance annotations beside the lane](docs/media/track-range.webp) | ![The pale track contains a dark patch near the right edge](docs/media/track-crop.webp) | ![White track pixels surround a black gap where the dark patch appears](docs/media/track-mask.webp) |

The dark patch creates an extra black-to-white transition. A scan across this row can find the patch before the actual track boundary. The track pipeline resizes the crop to 186 × 70 pixels and clamps Otsu’s threshold to the range 90–110. Compare the [archived calibration images](SmartCC%2B%2B%206.4/camera%20range) with the preprocessing code in [ImageProcess.cpp](SmartCC%2B%2B%206.4/ImageProcess.cpp#L293-L321). These are separate calibration examples.

**素材说明**　实车片段为场外视角，按原播放速度连续截取。标定图、裁剪图和二值图分别来自 `camera range` 下的 `3.jpg`、`1.jpg` 和 `2.bmp`。下文第八节介绍离线回放的配置方法。

---

## 一、赛事背景

第十九届全国大学生智能汽车竞赛百度完全模型组的主题为「**城市反恐**」：模拟特种智能车在城市中执行巡逻任务，需要自主行驶完成常规赛道，并根据沿途出现的任务元素驶入对应的特殊区域，按指定方式通过。

| 项目 | 说明 |
|:-----|:-----|
| 车模 | I 型车模 |
| 计算平台 | 百度 EdgeBoard 计算卡（智能汽车赛事版） |
| 特殊路段 | 危险区、救援区、坡道、追逐区 |
| 常规元素 | 直道、弯道、十字、环岛、斑马线 |

上位机（EdgeBoard）负责图像处理、AI 推理与路径规划，通过 USB 转串口把「路段类型 + 方向误差」下发给下位机单片机，由下位机完成闭环速度与舵机控制。

---

## 二、功能特性

- **双通道感知**：传统二值化扫线负责循迹与几何元素，YOLOv3 目标检测负责任务标志物识别，两者在主循环中融合。
- **多线程架构**：图像处理主线程、模型推理线程、串口接收线程并行，用 `mutex` + `condition_variable` 共享帧与预测结果，避免推理阻塞控制周期。
- **元素状态机**：危险区、救援区、坡道各自封装为独立类（`BombDetection` / `RescueDetection` / `RampDetection`），拥有独立的触发—执行—复位状态流转。
- **元素表约束**：按赛道元素出现顺序预设「元素表」，每帧只匹配当前应当出现的元素，大幅抑制模型误检。
- **场景化前瞻**：常规赛道、坡道、危险区、环岛使用不同的前瞻锚点，兼顾直道速度与元素稳定性。
- **离线回放调试**：无需上车，直接用录制视频跑完整算法链路，并可分层导出原图 / 二值化图 / 补线图 / 模型打框图。

---

## 三、目录结构

> ⚠️ **注意**：顶层目录名为 `SmartCC++ 6.4`，其中**包含空格和 `+` 号**。在命令行中操作时务必加引号，例如 `cd "SmartCC++ 6.4"`，否则 shell 会把路径拆成两段。

```
SmartCC++ 6.4/
├── CMakeLists.txt          # 唯一构建入口，生成可执行文件 SmartCar
├── main.cpp                # 主程序：读配置 → 串口初始化 → 摄像头 → 多线程 → 主循环
├── ImageProcess.cpp        # 核心图像处理 / 循迹实现（约 67 KB，队伍自研主体）
├── config.json             # 运行期参数：元素表、前瞻、阈值、模型路径、存图开关
├── check_buffer_size.c     # 小工具：ioctl 查询 /dev/ttyUSB0 收发队列长度
├── include/
│   ├── ImageProcess.hpp    # 图像处理函数声明 + 全局变量
│   ├── detection.hpp       # 目标检测封装（PPNC + ONNX Runtime）
│   ├── common.hpp          # AI 标签宏、roadType 枚举、PredictResult / ConeResult
│   ├── MyUart.hpp          # 串口通信驱动（基于 LibSerial）
│   ├── V4L2_use.hpp / stop_watch.hpp / json.hpp
│   └── Detection/          # 队伍自研元素状态机
│       ├── bomb.hpp        #   危险区
│       ├── rescue.hpp      #   救援区
│       └── ramp.hpp        #   坡道
├── src/
│   ├── core/               # capture / display / multi_channel_camera（参与编译）
│   ├── utils/              # multi_channel_camera_util、blocking_queue、json
│   ├── config/             # config_ppncnna.json、config_ppncnms.json（PPNC 推理配置）
│   ├── detection/          # bridge/danger/parking/racing/rescue.cpp —— 官方示例，未参与编译
│   ├── recognition/        # crossroad/ring/tracking.cpp —— 官方示例，未参与编译
│   └── old/                # 早期版本备份
├── res/
│   ├── model/              # 4 个模型版本：yv3_320_0505 / 0513 / 0514 / _s
│   └── samples/            # 6 段离线调试视频（block_scene.mp4、sample.mp4 等）
├── driver/                 # ch341 USB 转串口内核驱动源码 + Makefile
├── camera range/           # 摄像头视野标定参考图
└── sasu_intelligentcar_edgeboard_c++/   # SASU 官方完整例程存档（约 50 MB），仅作参考
```

`src/detection/`、`src/recognition/` 中的 `.cpp` **未被 `CMakeLists.txt` 引用**，保留它们是为了对照官方实现思路，真正生效的元素逻辑在 `include/Detection/` 中。

---

## 四、技术方案

### 4.1 主流程

`main.cpp` 启动后依次完成：读取 `../config.json` → 元素表初始化 `Gram_init()` → 创建存图目录 → 打开串口 → 打开摄像头 → 拉起两个后台线程 → 进入主循环。

```
        ┌──────────── 主线程（控制周期） ────────────┐
摄像头 → VideoCapture → 裁剪 → 缩放 186×70 → OTSU 二值化 → int ImageArray[70][186]
                │                                          │
                │ _Frame（mtx1）                            ↓
                ↓                                    传统巡线 + 元素状态机
        Detection_Thread                                    │
        Detection::inference                                ↓
        （PPNC + ONNX，320×320）                     carControl(路段类型, 误差)
                │ predictmember_tran（mtx2）                 ↓
                └───────────────→ 主线程融合            /dev/ttyUSB0 → 下位机
                                                            ↑
                                             Recive_Thread（Driver::receive_runner）
```

- 摄像头按 **MJPG / 320×240** 打开（`camera_set()`），常规赛道用 `Tail_PhotoForTraditionalTrack()` 裁剪出 `Range(15,145) × Range(10,310)`，危险区切换为 `Tail_PhotoForDanger()` 的 `Range(45,175) × Range(10,310)`——两者都是 300×130，危险区只是把窗口整体下移 30 行，以便看清近处的锥桶与路障。
- 裁剪结果统一用 `INTER_AREA` 缩放到 **186×70**（`PWIDTH 186` / `PHIGH 70`），大津法二值化后由 `Photo2Array()` 转成 `int ImageArray[70][186]`，后续所有几何运算都在这个数组上进行。

### 4.2 感知一：传统图像循迹

`ImageProcess.cpp` 中的经典扫线链路：

```
Mid_Horizontal_line()   水平扫线
  → Get_Longest_column()  最长白列
  → Mid_Vertical_line()   沿最长白列垂直扫线
  → Get_midline()         求中线与路宽
  → Get_Miss_Line()       统计左右丢线行数
  → 元素判断 + 补线
  → Get_err() / Err_Filter()   误差计算与滤波
```

元素识别覆盖：

| 元素 | 关键函数 |
|:-----|:---------|
| 十字 | `Crossroad_Judge()`、`Oblique_Crossroad()`（斜入十字）、`Find_leftup_point()` 等四拐点搜索、`Crossroad_repairline()` |
| 环岛 | `Island_judge()`、`Island_state_change()`、`Island_find_points()`、`Island_repairLine()` |
| 斑马线 | `Zebra_judge()` |
| 坡道 | `Podao_Judge()` |
| 直道判定 | `Variance_Calculation()` / `wwlVariance_Calculation()` 偏方差，配合 `Least_square_method()` 最小二乘拟合斜率，用于出弯加速 |

控制误差取自「前瞻锚点」`ErrArray[Anchor]`，不同场景切换不同锚点：`Anchor_Now`(38)、`Anchor_Bridge`(3)、`Anchor_Blocks`(8)、`Anchor_Roundabout`(40)。

### 4.3 感知二：AI 目标检测

- **模型**：YOLOv3-MobileNetV1，输入 `1×3×320×320`、NCHW、float32（见各模型目录下 `io_paddle.json`）。
- **推理链路**：EdgeBoard **PPNC**（`PPNCPredictor`，`config_ppncnna.json` 走 NNA 加速、`config_ppncnms.json` 走 NMS）+ **ONNX Runtime** 执行后处理 `post.onnx`。模型目录含 `deploy_paddle.params/.ro/.so/.tar`、`nms.tar`/`nms.tar.so`、`label_list.txt`。
- 构造 `Detection` 时会调用 `buildNms()`，在运行目录解包 `nms.tar` 并用 `g++ -shared -fPIC` 现场编译出 `nms.tar.so`，因此**板子上必须有可用的 g++**。
- 预处理：BGR→RGB、resize 到 320×320、归一化到 [0,1] 后按 ImageNet 均值方差标准化。
- 后处理 `render()` 按类别阈值过滤，并额外剔除过低（`y > 170`）、过大或位置异常的框；`drawBox()` 负责可视化。检测框坐标在 `printResults()` 中被映射回 186×70 坐标系供决策使用。

> ⚠️ **坐标系 180° 反向**：`printResults()` 的映射是 `x_center = 186 - (x+w/2)*186/320`、`y_center = 70 - (y+h/2)*70/240`，**两个轴都取了反向**。根源在 `Photo2Array()`：它以 `array[i][j] = ptmp[Image_H-1-i][Image_W-1-j]` 填充，因此 `ImageArray` 相对摄像头画面整体旋转了 180°（第 0 行是画面最下方即车头最近处，第 0 列是画面最右侧），检测框必须做同样的反向才能和扫线坐标对齐。而存补线图时 `Array2Mat()` / `TArray2Mat()` 结尾又会 `flip(img, img, -1)` 转回人眼视角。**结论：所有存图都是人眼视角，只有 `ImageArray` 的下标是颠倒的**——对着存图调行号、列号阈值时极易踩坑，务必换算。

模型标签（`label_list.txt` 顺序，同时对应 `common.hpp` 中的 `LABEL_*` 宏）：

| ID | label | 含义 | 触发的场景 |
|:--:|:------|:-----|:-----------|
| 0 | `bomb` | 爆炸物 | 危险区 |
| 1 | `bridge` | 坡道 | 坡道 |
| 2 | `evil` | 恐怖分子 | 救援区（右转） |
| 3 | `patient` | 伤员 | 救援区（左转） |
| 4 | `thief` | 盗贼 | 救援区（右转） |
| 5 | `tumble` | 跌倒 | 救援区（左转） |

> `config.json` 的 `thresholds` 里还保留了 `safety / cone / crosswalk / danger / block / prop / spy` 等官方 13 类标签的字段，本方案未使用，统一置为 `1.00` 相当于关闭。

### 4.4 决策：元素状态机

| 类 | 文件 | 说明 |
|:---|:-----|:-----|
| `BombDetection` | `include/Detection/bomb.hpp` | 危险区。检测到 `bomb` 标志后使能，`bomb_judge()` 更新状态、`bomb_plan()` 做路径规划；内部含锥桶 HSV 滤波、`find_block()` 找路障、`Bezier_Curve()` 贝塞尔曲线绕障补线 |
| `RescueDetection` | `include/Detection/rescue.hpp` | 救援区。由 `evil`/`thief`（右转）或 `patient`/`tumble`（左转）触发；`Cone_Filter()` 做 HSV 锥桶滤波（hue 25~70）、`findConeRegions()` 搜索锥桶区域；停车阶段等待下位机回传 `Rescue_finish_flag` 完成握手 |
| `RampDetection` | `include/Detection/ramp.hpp` | 坡道。`ramp_judge()` / `ramp_plan()`，区分上坡 `Ramp` 与下坡加速 `Ramp_fly` 两态，通过场次计数 `ramp_step` 控制驶出时机 |

**元素表机制**：`config.json` 的 `element_chart` 按赛道元素出现顺序预设一串编号，`Gram_init()` 将其逆序压入 `element_number_list`，主循环只用 `element_number_list.back()`（即当前应当出现的元素）去匹配模型输出，元素通过后 `pop_back()` 推进到下一个。

> 元素表编号与模型标签 ID **不是同一套编号**，它对应 `ImageProcess.cpp` 中的 `list_name[7]`：
> `0=bomb`、`1=evil`、`2=thief`、`3=patient`、`4=tumble`、`5=Roundabout`、`6=Ramp`。

### 4.5 控制：下位机通信

- 设备 `/dev/ttyUSB0`，**115200** 波特率，8N1 无流控，基于 LibSerial 实现（`include/MyUart.hpp`）。
- 发送帧固定 8 字节，由 `carControl(type, servoErr)` 下发：

  | 字节 | 0 | 1 | 2–3 | 4–5 | 6 | 7 |
  |:-----|:--|:--|:----|:----|:--|:--|
  | 含义 | 帧头 `0x42` | 地址 `0x01` | 方向误差(int16) | 路段类型(int16) | 校验和（字节 2–5 累加） | 帧尾 `0x10` |

- 接收线程 `receive_runner()` 解析下位机回传：`0x02` 复位、`0x05` 实时速度、`0x06` 救援区停车完成、`0x08` 发车按键。

路段类型即 `common.hpp` 中的 `roadType` 枚举：

| 枚举值 | 含义 | 枚举值 | 含义 |
|:-------|:-----|:-------|:-----|
| `BaseHandle` | 弯道 / 短直道 | `BigRCurve` | 小曲率弯 |
| `BaseHandle_speedup` | 中长直道加速 | `Ramp` | 坡道 |
| `BaseHandle_down` | 减速 | `Ramp_fly` | 下坡加速 |
| `BaseHandle_wan` | 大误差过弯 | `ZebraCrossing` | 斑马线 |
| `Stop` | 停车 | `RescueScene` | 救援区 |
| `RuHuan` | 入环 | `RescueHandle_L` / `RescueHandle_R` | 救援区左 / 右转 |
| `HuanZhong` | 环中 | `DangerScene` | 危险区 |
| `ChuHuan` | 出环 | `RacingScene` | 追逐区 |

---

## 五、环境依赖

| 依赖 | 说明 |
|:-----|:-----|
| 硬件 | 百度 EdgeBoard 计算卡（智能汽车赛事版）+ I 型车模 + USB 摄像头 + CH340/CH341 USB 转串口 |
| 编译器 | 支持 C++17 的 g++（运行期也需要 g++ 编译 NMS 动态库） |
| CMake | ≥ 3.5.1 |
| OpenCV | 组件 `videoio` `highgui` `imgproc` `imgcodecs` `ml` `video` |
| glib-2.0 / libserial / ppnc / onnx | 均通过 `pkg_search_module` 查找，其中 `ppnc` 为 EdgeBoard 板载推理框架 |
| pthread | 多线程 |

> 代码依赖 EdgeBoard 板载的 `ppnc` 与 `predictor_api.h`，**必须在板子上编译运行**，PC 端无法直接构建。

---

## 六、编译与运行

```bash
# 注意目录名含空格，务必加引号
cd "SmartCC++ 6.4"
mkdir -p build && cd build
cmake .. && make -j4
./SmartCar
```

程序中的资源路径均为相对路径（`../config.json`、`../res/...`、`../src/config/...`、`../photo/...`），**必须在 `build/` 目录内执行二进制**，否则会找不到配置与模型。

### 串口驱动（首次使用 CH340/CH341 时）

```bash
cd "SmartCC++ 6.4/driver"
make            # 编译 ch341.ko
sudo make install   # 卸载旧模块 → 插入新模块 → 安装到内核模块目录 → depmod
```

`Makefile` 中 `KERNELDIR` 默认指向 `/linux-4.14.98`，请按板子实际的内核源码路径修改。另有 `make load` / `make unload` / `make uninstall` 可用。

如需排查串口收发是否堆积，可编译根目录下的小工具：

```bash
gcc check_buffer_size.c -o check_buffer_size && ./check_buffer_size
```

---

## 七、配置说明（`config.json`）

| 字段 | 说明 |
|:-----|:-----|
| `element_chart` | 元素表，按赛道元素出现顺序填写编号（`0=bomb 1=evil 2=thief 3=patient 4=tumble 5=Roundabout 6=Ramp`） |
| `Anchor_Now` | 常规赛道前瞻锚点（误差数组索引），默认 38 |
| `Anchor_Bridge` | 坡道前瞻，默认 3 |
| `Anchor_Blocks` | 障碍/危险区前瞻，默认 8 |
| `Anchor_Roundabout` | 环岛前瞻，默认 40 |
| `ramp_step` | 坡道场次计数阈值，决定何时判定驶出坡道 |
| `ramp_sec` | 坡道标志累计帧数，达到后才确认坡道 |
| `Ramp_point` | 坡道标志物纵坐标触发线（186×70 坐标系） |
| `NearestConeBeginDaoJiao` | 救援区最近锥桶开始打角的位置阈值 |
| `bomp_location` | ⚠️ 仅存在于 `config.json`，`read_json()` 未读取，全仓库无任何引用，属历史遗留字段，**改动无效** |
| `thresholds` | 各类别置信度阈值，置 `1.00` 等价于关闭该类别 |
| `model_path` | 模型目录，默认 `../res/model/yv3_320_0514` |
| `debug_video` | `1` 用本地视频代替摄像头，`0` 用 `/dev/video0` |
| `video_path` | 离线视频路径，如 `../res/samples/block_scene.mp4` |

存图与日志开关（`1` 开 `0` 关，输出到 `../photo/` 下对应子目录）：

| 字段 | 输出目录 | 内容 |
|:-----|:---------|:-----|
| `yuan_photo_flag` | `photo/yuan_photo/` | 摄像头原图 |
| `erzhi_photo_flag` | `photo/erzhi_photo/` | 二值化图 |
| `cone_photo_flag` | `photo/cone_photo/` | 锥桶 HSV 滤波图 |
| `image_AfterBuxian_flag` | `photo/AfterBuxian_photo/` | 补线 + 边线上色可视化图 |
| `image_resize_rgb` | `photo/resizeRGB_photo/` | 186×70 彩图 |
| `BBoxImage_SaveFlag` | `photo/model_photo/` | 模型打框图 |
| `note_flag` | `photo/note/` | 逐帧 debug 文本日志 |

---

## 八、调试技巧

1. **离线回放**：把 `debug_video` 置 1、`video_path` 指向 `res/samples/*.mp4`，即可脱离摄像头和赛道复现整条算法链路，配合存图开关逐帧比对补线效果。
2. **只调某一个元素**：把 `element_chart` 填成该元素的重复编号（仓库当前默认就是 `[6,6,6,...]`，即只测坡道），避免元素表推进干扰单点调试。
3. **模型误检排查**：开 `BBoxImage_SaveFlag` 看打框图，再回到 `thresholds` 单独调该类别阈值；`render()` 中还有基于位置与框尺寸的硬过滤规则，必要时一并调整。
4. **补线可视化**：`image_AfterBuxian_flag` 输出的图中，左边线、中线、右边线会被 `ImgVisul()` 着色，最直观地定位十字/环岛补线异常。
5. **串口堵塞**：`Show_BufferSize()` 与 `clean_inputBuffer()` 可用于观察和清理接收缓冲区，配合 `check_buffer_size` 工具定位丢帧问题。
6. **摄像头视野标定**：参考 `camera range/` 下的标定图调整摄像头俯仰角，视野变化会直接影响所有前瞻锚点的取值。
7. 存图会明显拖慢帧率，**正式跑车前请把所有存图开关和 `note_flag` 关掉**。

---

## 九、致谢与免责声明

- `src/detection/`、`src/recognition/` 以及 `sasu_intelligentcar_edgeboard_c++/` 中的代码源自 **SASU 北京赛曙科技有限公司**（<https://bjsstech.com>）提供的官方示例代码，版权归其所有，文件头明确注明「**开源学习，请勿商用**」。本仓库完整保留其版权声明，在此致谢。
- 感谢全国大学生智能汽车竞赛组委会与百度 EdgeBoard 团队提供的赛事平台与技术支持。
- 本仓库**未附带任何开源许可证文件**。其余由队伍自行编写的代码同样**仅供学习与技术交流使用，请勿用于商业用途**。参考、引用本仓库内容时请注明出处。
