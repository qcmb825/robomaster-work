# 10.5–10.11 任务：OpenCV 图片基本操作

## 任务要求与实现对照

| 任务书要求 | 实现 | 输出 |
| --- | --- | --- |
| 读取一张测试图片，路径错误时提示 | `ib::loadImage()` 检查 `empty()` | 终端 + 退出码 1 |
| 用 CMake 查找并链接 OpenCV | `find_package(OpenCV REQUIRED)` | — |
| 输出宽度、高度、通道数 | 主程序打印 | 终端 |
| `imshow` 显示 + `waitKey` 等待 | `cv::imshow` + `cv::waitKey(0)` + `destroyAllWindows` | 窗口 |
| 保存灰度图 | `cvtColor(BGR2GRAY)` | `output/gray.png` |
| 保存 HSV 图 | `cvtColor(BGR2HSV)` | `output/hsv.png` |
| 裁剪 ROI 并保存（越界要提前检查） | `cropRoi()` 先判 `x<0 / y<0 / x+w>cols / y+h>rows` | `output/roi.png` |
| 缩放后保存 | `resize(0.5, 0.5)` | `output/resized.png` |
| 在**原图副本**上画矩形/圆点/直线/文字 | `drawDemo()` 里先 `clone()` | `output/result.png` |
| 输出目录不存在不能崩 | `fs::create_directories` | — |
| 本周不加入滤波/阈值/形态学 | **确实没有**：全文只有 `cvtColor` / `Rect` / `resize` / 绘图函数 | — |

## 提交物清单

| 任务书要求的提交物 | 对应文件 |
| --- | --- |
| 完整 C++ 源代码 | `src/main.cpp`、`src/image_basic.cpp`、`include/image_basic.h` |
| CMakeLists.txt | `CMakeLists.txt` |
| 一张输入图片 | `images/input.jpg`（960×640，3 通道） |
| 灰度图 | `output/gray.png` |
| HSV 图 | `output/hsv.png`（另有 `hsv_h/s/v.png` 三通道拆分图） |
| ROI 图 | `output/roi.png`（480×320） |
| 缩放图 | `output/resized.png`（0.5× → 480×320） |
| 最终结果图 | `output/result.png` |
| 程序运行截图 | `output/screenshot_run.png`（左：imshow 窗口；右：终端输出） |
| 简短说明：处理步骤 | 本文档 **「图片从读取到输出的处理流程」** 一节 |

## 目录结构

```
03-10.5-10.11-opencv-basics/
├── CMakeLists.txt                 # find_package(OpenCV REQUIRED) + 自动拷贝 DLL
├── include/image_basic.h          # 接口声明（声明"能做什么"）
├── src/image_basic.cpp            # 图片操作实现（"怎么做"）
├── src/main.cpp                   # 流程与参数解析（"按什么顺序做"）
├── images/input.jpg               # 测试图片（960x640，3 通道）
├── output/                        # 程序自动创建
│   ├── gray.png                   # 灰度图（单通道）
│   ├── hsv.png                    # HSV 图（3 通道）
│   ├── hsv_h.png                  # H 通道拆分
│   ├── hsv_s.png                  # S 通道拆分
│   ├── hsv_v.png                  # V 通道拆分
│   ├── roi.png                    # ROI 裁剪图（480x320）
│   ├── resized.png                # 缩放图（0.5x -> 480x320）
│   ├── result.png                 # 最终结果图（原图副本上画矩形/圆点/直线/文字）
│   ├── screenshot_run.png         # 程序运行截图（左 imshow 窗口 / 右 终端输出）
│   └── run_log.txt                # 完整终端输出文本
└── README.md
```

## 图片从读取到输出的处理流程

一张 BGR 图读进来，一路产出 5 种中间结果 + 1 张标注图写盘，最后显示原图并等待按键。共 8 步：

1. **读图** —— `cv::imread(path, IMREAD_COLOR)`，包在 `ib::loadImage()` 里。
   `imread` 失败**不抛异常**、只返回空 Mat，所以必须显式判 `empty()`；为空就打印路径并 `return 1`。
2. **报基本信息** —— `img.cols / img.rows / img.channels()`，打印 `960 / 640 / 3`，确认读进来的确实是彩色三通道。
3. **建输出目录** —— `std::filesystem::create_directories("output")`。
   目录已存在时返回 false 且不报错，所以可以无条件调用；必须放在所有 `imwrite` 之前。
4. **转灰度** —— `cvtColor(img, gray, COLOR_BGR2GRAY)` → `output/gray.png`。
   3 通道压成 1 通道，保存后回读 `channels()` 应为 1，用来自检转换确实生效。
5. **转 HSV** —— `cvtColor(img, hsv, COLOR_BGR2HSV)` → `output/hsv.png`。
   仍是 3 通道，但含义变成 H(0–179) / S(0–255) / V(0–255)；额外把三个通道 `split` 出来各存一张，
   方便用肉眼看 H 通道的色相分布。
6. **裁 ROI** —— `img(Rect(x, y, w, h))` → `output/roi.png`。
   裁之前先检查 `x<0 || y<0 || x+w>cols || y+h>rows`：OpenCV 的 `Rect` 越界**不报错**，
   而是静默截断返回一个更小的图，所以边界必须自己查；越界时只跳过 ROI 这一步，其余步骤照常跑完。
7. **缩放** —— `resize(roi, resized, Size(), 0.5, 0.5)` → `output/resized.png`（按比例缩放，fx=fy=0.5）。
   打印实际尺寸与 `(int)(w*0.5)` 的预期值做对比，确认没有被四舍五入吃掉一行一列。
8. **画标注 + 收尾** —— `drawDemo()` 在 `img.clone()` 上依次画矩形、圆点、直线、文字 → `output/result.png`；
   然后 `imshow("image_basics", img)` 显示**原图**、`waitKey(0)` 阻塞等待按键、`destroyAllWindows()` 关闭。
   **一定要 `clone()`**：OpenCV 的 `Mat` 是引用计数共享的，直接在 `img` 上画会污染原图，
   之后再保存原图就变形了。

顺序上有一条硬约束：所有写盘都在 `create_directories` 之后，`imshow` 必须放最后——它会阻塞在 `waitKey(0)`。

任务书建议的三个文件（`main.cpp` / `image_basic.h` / `image_basic.cpp`）就是这样拆的：
头文件只放"能做什么"，源文件放"怎么做"，`main` 只负责流程和参数。

## 编译运行

```bash
cmake -S . -B build -G Ninja -DOpenCV_DIR=<OpenCV 安装目录>
cmake --build build

./build/image_basics                        # 默认 images/input.jpg，会弹窗
./build/image_basics --no-window            # 不弹窗（无 GUI 环境/自动化用）
./build/image_basics path/to/other.jpg      # 换图
./build/image_basics --roi 900 500 300 300  # 自定义 ROI，用来测试越界检查
```

## 实测输出（正常）

```
图片读取成功：images/input.jpg
  宽度   : 960 px
  高度   : 640 px
  通道数 : 3
  总像素 : 614400
[保存] output\gray.png
  灰度图通道数：1（1 = 已转成单通道）
[保存] output\hsv.png
  ROI    : x=240 y=160 w=480 h=320
[保存] output\roi.png
  缩放后 : 480 x 320（预期 480 x 320）
[保存] output\resized.png
[保存] output\result.png

（--no-window：跳过 imshow/waitKey）
全部结果已保存到 output/ 目录。
```

## 任务书要求的五项特殊情况测试

| 测试 | 操作 | 实测结果 |
| --- | --- | --- |
| 输入图片路径错误 | `image_basics images/none.png` | 打印 `[错误] 图片读取失败：…` + 用法，**退出码 1** |
| 更换尺寸不同的图片 | 换成 800×600 的图 | 正常处理，ROI 自动变成 `(200,150,400,300)` |
| **ROI 坐标超出图片范围** | `--roi 900 500 300 300`（图只有 960×640） | 打印 `[警告] ROI 超出图像范围：ROI = (900,500,300,300)，图像 = 960x640`，**跳过 ROI 裁剪，程序继续跑完其他步骤** |
| 缩放后宽高是否符合预期 | 每次运行都打印"缩放后 480 x 320（预期 480 x 320）" | 一致 |
| 输出目录不存在 | 删掉 `output/` 再跑 | `fs::create_directories` 自动创建，不崩 |

## 五个实现细节（答辩要点）

**1. `imread` / `imwrite` 不抛异常**
`imread` 失败返回**空 Mat**，`imwrite` 失败返回 **false**。所以判断方式是 `empty()` 和返回值，
不是 try-catch。反倒是 `imshow` 在没有显示环境时会抛 `cv::Exception`，所以那一处用了
try-catch，并提供 `--no-window` 开关。

**2. ROI 越界要"先检查再截取"**
`src(Rect(...))` 如果矩形越界，OpenCV 会直接抛异常（Release 下可能读到脏数据）。所以
`cropRoi()` 第一件事就是四个方向都判一遍，越界返回 false 并说明"ROI 是多少、图像是多少"。
**而且越界不退出程序**——它只是少一张 `roi.png`，其他步骤应该继续。

**3. HSV 图看起来怪是正常的**
`hsv.png` 的三个通道是 H、S、V，但看图软件按 BGR 解释，所以颜色不对。数据是对的。
`cv::imshow` 同理，显示 HSV 数据也会"怪"。这就是为什么颜色调参通常要 `split()` 后单看 H 通道。

**4. ROI 用相对比例**
`roiW = cols/2, roiH = rows/2`，起点居中。写死 `Rect(240,160,480,320)` 换个尺寸的图就崩。
比例写法换图不用改代码——这也正好回答了任务书"更换尺寸不同的图不会崩"那一项。

**5. 绘图必须 `clone()`**
`src(rect)` 和 `src` 共享像素数据。不 `clone()` 直接画，原图会被改掉，而任务书明确要求
"保留未修改的输入图片"。`drawDemo()` 里第一行就是 `cv::Mat canvas = src.clone();`。

## 绘图要素

| 元素 | 颜色（BGR） | 位置/尺寸 |
| --- | --- | --- |
| 矩形 | 绿 `(0,255,0)` | 框出 ROI，方便对照"裁的是哪一块" |
| 圆点 | 红 `(0,0,255)` | 图像正中，半径 = min(宽,高)/20（随图自适应） |
| 直线 | 蓝 `(255,0,0)` | 左上角 → 右下角 |
| 文字 | 黄 `(0,255,255)` | 左上角：路径 + 尺寸 + 通道数 |

样式参数写在 `image_basic.cpp` 里，现场改颜色/线宽只改这几行。
