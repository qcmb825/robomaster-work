# 10.26-11.8 任务：静态图片装甲板检测

> 任务书原文见 [`TASK.md`](TASK.md)（由组长下发的 `10.26-11.8任务.md` 原样存档）。

输入一张静态图片，自动找出图中可见的装甲板，输出颜色、外接框、中心点和有序四角点，并保存
每一步的中间结果用于检查。

本阶段只做**单帧**检测，不做视频、不做跟踪、不做三维位姿；但接口按"输入一张图、输出一批候选"
设计，下一阶段逐帧接入视频时直接复用 `detectArmorPlates()`。

## 1. 目录结构

```
07-armor-static/
├── CMakeLists.txt
├── include/
│   └── armor_detector.h        # 数据结构 + 参数 + 单帧接口
├── src/
│   ├── armor_detector.cpp      # 颜色分割 / 灯条提取 / 配对 / 画图
│   └── main.cpp                # 读图、调接口、存图、打印结果
├── images/
│   └── outpost_frame.png       # 指定输入图（1280x1024，3 通道）
├── output/                     # 程序自动生成
└── README.md                   # 本文件
```

`images/outpost_frame.png` 从 `outpost.avi` 抽取（第 2526 帧，`ffmpeg -vf "select='eq(n,2526)'"`）。
选这一帧是因为该帧三块装甲板中有一块正对镜头、两根灯条完整且间距/灯条长 ≈ 2.2，最接近真实
小装甲板的比例，便于验证整条流程。

## 2. 依赖

- CMake ≥ 3.16
- C++17 编译器（本项目在 MinGW-w64 GCC 16.2.0 上验证）
- OpenCV ≥ 4.x（本项目在 OpenCV 4.12.0 上验证，用到 `core imgproc imgcodecs highgui`）

## 3. 构建

```bash
cmake -S . -B build -G Ninja -DOpenCV_DIR=<OpenCV 安装目录>
cmake --build build
```

Windows + MinGW 下构建后会把 OpenCV 的 DLL 自动复制到 exe 同目录，不需要额外配 PATH。
（复制逻辑见 `CMakeLists.txt` 的 `TARGET_RUNTIME_DLLS` 部分。）

## 4. 运行

```bash
# 正常：使用 images/outpost_frame.png
./build/armor_static

# 指定其他图片（换一张图仍然走同一套流程）
./build/armor_static path/to/other.png

# 异常测试：把面积阈值调到检测不到目标
./build/armor_static --min-area 100000

# 异常测试：把"间距/灯条长"上限调到不可能满足
./build/armor_static --gap-max 0.1

# 只跑红色（不生成蓝色 mask）
./build/armor_static --no-blue
```

退出码：`0` = 正常结束（**包括检测到 0 个候选**）；`1` = 图片读取失败或有文件保存失败；
`2` = 命令行参数不认识。

## 5. 算法流程

```
彩色图
  │
  ├─(1) 颜色分割 ──> 红 mask（H 两段合并）/ 蓝 mask
  │                   HSV: 红 [0,90,90]~[12,255,255] 与 [168,90,90]~[180,255,255]
  │                        蓝 [95,130,130]~[130,255,255]
  │                   闭运算 3x3 补断点（不做开运算，见 PROBLEMS.md 问题 1）
  │
  ├─(2) 灯条候选 ──> findContours + contourArea + minAreaRect
  │                   筛选：面积≥30 px²、长≥12 px、长宽比 1.5~20、与竖直偏角≤30°
  │
  ├─(3) 灯条配对 ──> 同色 + 长度相近 + 倾角协调 + 高度差 + 间距/长度比
  │                   条件：长度差/max ≤ 0.45、倾角差 ≤ 10°、
  │                         高度差/平均长度 ≤ 0.60、间距/平均长度 ∈ [1.0, 3.5]
  │                   排序去重：同一根灯条只参与一块板
  │
  └─(4) 整体检查 ──> 板宽/灯条长 ∈ [1.2, 3.6]
                     生成 bbox、中心点、有序四角点
```

**四角点顺序约定**：`0=左上, 1=右上, 2=右下, 3=左下`。
实现方式不是对 4 个点做排序，而是：先按中心 x 分出左灯条/右灯条，再在**每根灯条内部**按 y 取
上端点/下端点。因此无论目标怎么倾斜，`0` 永远是"左灯条的上端"、`1` 是"右灯条的上端"，
拓扑关系稳定、不会交换；这也是下一阶段 `solvePnP` 能直接用的前提。

四角点定义与模型点的对应关系（与任务书一致）：

```
corner0 (左上) -> (-w/2, -h/2, 0)    corner1 (右上) -> (+w/2, -h/2, 0)
corner3 (左下) -> (-w/2, +h/2, 0)    corner2 (右下) -> (+w/2, +h/2, 0)
```

## 6. 参数表（全部集中定义在 `include/armor_detector.h` 的 `DetectionParams`）

| 参数 | 默认值 | 作用 | 怎么定的 |
| --- | --- | --- | --- |
| `redLow1` | `[0,90,90]~[12,255,255]` | 红色低段 | 灯条实测 H≈0–10，S/V 下限 90 能把暗背景排除 |
| `redLow2` | `[168,90,90]~[180,255,255]` | 红色高段 | 红色跨 0 度，必须两段合并 |
| `blue` | `[95,130,130]~[130,255,255]` | 蓝色 | S/V 下限从 90 提到 130，否则暗部误检（见问题 2） |
| `blurKernel` | `0`（关闭） | 高斯核 | 灯条仅 4–6 px 宽，模糊会削弱；噪点靠面积过滤 |
| `morphCloseKernel` | `3` | 闭运算核 | 补灯条内部暗斑，3x3 足够 |
| `morphOpenKernel` | `0`（关闭） | 开运算核 | 3x3 开运算会把灯条侵蚀掉，见问题 1 |
| `barMinArea` | `30 px²` | 灯条最小面积 | 实测灯条 84–108 px²，噪点 < 30 |
| `barMinLengthPx` | `12 px` | 最短灯条 | 远处目标约 20 px，留一倍余量 |
| `barMinAspect` / `barMaxAspect` | `1.5` / `20` | 长宽比 | 实测灯条长约 37 px、宽约 10 px，比值 ≈ 3.7 |
| `barMaxTiltDeg` | `30°` | 与竖直偏角 | 本帧最斜的灯条 6.3°，30° 留有倾斜余量 |
| `pairMaxLengthRatio` | `0.45` | 两灯条长度差 | 实测两块灯条 37.5 / 35.9，差 4.3% |
| `pairMaxTiltDiffDeg` | `10°` | 两灯条倾角差 | 实测差 2.5° |
| `pairMaxDyRatio` | `0.60` | 高度差/平均长度 | 实测 dy = 2.5 px / 36.7 px ≈ 0.07 |
| `pairMinGapRatio` / `pairMaxGapRatio` | `1.0` / `3.5` | 间距/平均长度 | **真实小装甲板约 2.2**（110 mm / 50 mm），实测本帧 2.31 |
| `plateMinAspect` / `plateMaxAspect` | `1.2` / `3.6` | 板宽/灯条长 | 与间距比同源，用于整体复核 |

所有几何条件都写成**比例**（除以灯条长度），不依赖固定像素距离，所以目标在图中变大变小时
不需要重调参数。

## 7. 输出

| 文件 | 内容 |
| --- | --- |
| `output/mask_target.png` | 红色 mask（白=保留，黑=排除） |
| `output/mask_blue.png` | 蓝色 mask（本图无蓝色目标，基本全黑） |
| `output/bars.png` | 灯条候选图：编号、旋转框、中心、L/W/倾角 |
| `output/result.png` | 装甲板结果图：绿框、中心十字、四角点标号 0–3 |
| `output/result_zoom.png` | 第一块有效板 3 倍放大图（检查角点顺序用） |
| `output/detections.txt` | 与终端一致的结构化检测信息 |
| `output/log_*.txt` | 各次运行（正常/异常/自测）的终端输出存档 |

### 本帧实测结果

```
图片：images/outpost_frame.png   1280 x 1024 x 3 通道
灯条候选：4 根（红色）
装甲板候选：1 块，valid=1
  bbox    : x=649  y=702  w=89  h=40
  center  : (693.67, 721.28)
  corner0 (左上) : ( 649.21, 703.87)
  corner1 (右上) : ( 737.26, 702.15)
  corner2 (右下) : ( 734.87, 737.92)
  corner3 (左下) : ( 653.35, 741.18)
  配对灯条: left=#0 right=#2   平均长度 36.70 px   间距/长度 = 2.31
```

## 8. 自测（不作为统一验收输入）

从 `outpost.avi` 另抽 4 帧，用同一套参数直接跑，不做任何逐帧调参：

| 帧号 | 灯条候选 | 装甲板候选 | 间距/长度 |
| --- | ---: | ---: | ---: |
| 2526（指定图） | 4 | **1** | 2.31 |
| 3726 | 4 | **1** | 2.32 |
| 1339 | 3 | **1** | 2.39 |
| 4132 | 5 | **1** | 2.57 |
| 1163 | 4 | 0（未检出） | — |

1163 帧漏检的原因见 `PROBLEMS.md` 问题 3：该帧装甲板更远、灯条只有 20–26 px 长，当前
S/V 下限把它切得太碎。这是本阶段**已知限制**，不通过为单帧放宽参数来掩盖。

## 9. 已知边界

1. 只在**红色**目标上验证过；蓝色目标走同一段代码但本图无蓝板，未做真实蓝板验证。
2. 灯条长度 < 12 px（目标很远）时会漏检。
3. 两根灯条被遮挡成一根、或两根灯条粘成一片时，配对数会变 0。
4. 强反光导致的斜条纹（本帧右侧那根）会进入灯条候选，但不会通过配对——这是靠配对几何条件
   而不是靠颜色条件排除的，属于设计意图。
5. 不做透视/倾斜补偿，四角点是两根灯条端点的直接拼接，视角越斜误差越大；下一阶段的 PnP
   会把这个误差体现为重投影误差，可以用它反查。

## 10. 下一阶段接口

```cpp
// 只依赖传入图像，不依赖全局图片，也不含写死坐标
armor::FrameResult detectArmorPlates(const cv::Mat &bgr,
                                    const armor::DetectionParams &params = {});

struct FrameResult {
    std::vector<LightBar>   bars;    // 灯条候选（含颜色）
    std::vector<ArmorPlate> plates;  // 装甲板候选（含 valid / corners / center / bbox）
    cv::Mat maskRed, maskBlue;       // 调试 mask
};
```

逐帧接入视频时只需要：读帧 → `detectArmorPlates(frame)` → 对 `valid` 的候选做 `solvePnP`。
本帧的四个角点顺序（左上、右上、右下、左下）已经与任务书给的模型点顺序一一对应。


## 程序运行截图

`output/screenshot_run.png`：真实运行 `build/` 下可执行文件后的终端截屏，
包含参数、各阶段输出与最终结论。`output/log_*.txt` 为对应的完整文本日志。


