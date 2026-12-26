# SDUWH19THSmartCar

**第十九届全国大学生智能汽车竞赛 · 完全模型组 · 上位机源码**  
山东大学（威海）山魂八队　｜　全国一等奖 · 全国第五名

`C++17`　`Linux`　`OpenCV`　`V4L2`　`PPNC`　`ONNX Runtime`

| 弯道 | 十字 | 入环 | 出环 |
| :---: | :---: | :---: | :---: |
| ![弯道](images/Bend.jpg) | ![十字路口](images/Cross.jpg) | ![右环岛入口](images/InRound.jpg) | ![环岛出口](images/OutRound.jpg) |

[完整源码在 master 分支](https://github.com/SteveZhang5th/SDUWH19THSmartCar/tree/master) · [主程序](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/mainpro.cpp#L380-L504) · [巡线与元素处理](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp) · [调车参数](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/config.json)

<a name="intro"></a>

【三年智能车超长vlog，从17到19届，从基础摄像头省三到完全模型国一，轻舟已过万重山-哔哩哔哩】 https://b23.tv/Aeg9Iea

## 1. 写在前面

旧版 README 的项目介绍里，我留了这么一句话。

> 后面有空会补上详细说明，先上传了

看来我当时对“有空”这件事挺乐观的。

本科有三年时间，我都在做智能车。这是最后一年我们山魂八队参加完全模型组比赛用的上位机工程。那时候还没现在这么好用的 AI 编程助手，巡线、找角点、补线、切状态，这些逻辑都是拿着一帧帧赛道图慢慢写出来的。毕业后我把代码开了源，说明文档一直欠到现在。

比如 `RightRoundTime = 2`，光看名字很容易猜成两秒。往下翻到出环那句 `RightRoundTime--`，才知道这个 2 指的是右环岛还能进两次。当年的我给变量起名字时，显然很相信自己的记性。

所以这次把当时做过的取舍也写下来。比如，明明右边线已经丢了，为什么还要数它丢了多少行？同一帧图像为什么求了两次中线？明明模型能识别锥桶，怎么又手写了一套？这些问题弄明白了，剩下的代码就好读多了。

<a name="contents"></a>

**可以挑着看**

| 想看什么 | 从这里开始 |
| --- | --- |
| 刚打开仓库，想知道车是怎么跑起来的 | [2. 系统架构](#system) · [3. 工程目录](#files) |
| 想自己写一套巡线或目标检测 | [4. 传统视觉](#vision) · [5. 目标检测与线程协作](#ai) |
| 正在调十字、环岛、维修区或绕锥 | [6. 特殊元素](#elements) · [7. 转向、速度与串口](#control) |
| 手头只有电脑，想先拿一张图试试 | [单图小实验](#one-frame) · [8. 录制与回放](#debug) |
| 准备上板，或改了配置却没变化 | [9. 编译、运行与参数](#build) · [10. 写在最后](#end) |

<a name="system"></a>

## 2. 这辆车怎么看路

### 2.1 上位机负责到哪一步

普通路段，小车要沿着两条黑边之间的白色路面走。遇到十字，两条边可能一起消失。到了环岛，有一段时间只信一条边反而更好。再往前，路旁的图案还可能要求车拐进维修区，或者对前面的道具车做出不同反应。

这份工程负责从摄像头取图，找出路、识别元素、决定当前该跟哪条线，最后把电机指令、转向量和状态标志发给下位机。下位机固件、整车硬件设计和模型训练工程都没有收在这里。文中的速度和打角数值沿用上下位机之间的约定，别直接当作米每秒和舵机角度。

### 2.2 一帧图像的去向

```mermaid
flowchart TD
    CAM["摄像头采集线程"] -->|"最新一帧"| BUF["主循环取图"]
    REC["录制文件"] -->|"回放时替代相机"| BUF
    BUF --> ROI["裁剪并缩到 150 × 90"]
    BUF -->|"推理线程空闲时送图"| AI["目标检测线程"]
    ROI --> BW["红通道二值化与八邻域巡线"]
    ROI --> CONE["黄色锥桶提取"]
    BW -->|"边线、丢线、角点"| FSM["ReconElements 元素处理"]
    CONE --> FSM
    AI -->|"取最近一次完成的结果"| FSM
    FSM --> PATH["补线或换边后重算中线"]
    PATH --> CTRL["计算转向与速度"]
    CTRL -->|"实车且打开发送"| UART["串口发给下位机"]
    CTRL -->|"回放且打开可视化"| VIEW["查看边界和状态"]
```

巡线要尽量跟上眼前的路，目标检测则要花时间认清图案。主循环每处理一帧都会重新找边，AI 线程完成一轮后再交还结果。图里的两条支路汇合时，所用的图像可能相差几帧。调车时，这个时间差值得一直记着。

### 2.3 从源码能看出的软硬件环境

| 部分 | 工程里的设置 |
| --- | --- |
| 上位机 | Linux，C/C++，POSIX 线程。随仓库提供的模型动态库为 AArch64，推理依赖配套的 PPNC 运行环境 |
| 摄像头 | `/dev/video0`，V4L2，MJPEG，320 × 240。`cap.c` 向驱动申请 180 FPS 和 4 个 MMAP 缓冲区 |
| 图像处理 | OpenCV，巡线图宽 150、高 90，模型输入 320 × 320 |
| 模型 | 默认加载 `10classv2`，PPNC 执行网络与 NMS，ONNX Runtime 执行中间的后处理 |
| 下位机接口 | `/dev/ttyUSB0`，460800 波特，8 个数据位、无校验、1 个停止位，发送 9 字节一帧 |

180 FPS 是给相机驱动的请求值。相机实际出帧率、主循环处理频率和 AI 推理频率要分别测。板卡、镜头和下位机的具体型号没有在这份工程里完整记录，移植时以自己手上的硬件为准。

<a name="files"></a>

## 3. 工程目录与阅读顺序

### 3.1 根目录里为什么有五个 main

当时调一个角点，用不着把整辆车都开起来。后来采图、看单张图、接摄像头调试和跑整车各留了入口。[CMakeLists.txt](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/CMakeLists.txt#L61-L104) 把它们编译成五个独立程序。

| 入口 | 适合做什么 | 容易忽略的区别 |
| --- | --- | --- |
| [mainpro.cpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/mainpro.cpp#L198-L243) | 看完整流程，实车运行、录制或离线回放 | 回放时不发串口，仍然启动 AI 线程 |
| [pthreadcap.cpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/pthreadcap.cpp#L295-L409) | 接相机实时看巡线和 AI，按需发串口 | 没有录制回放，部分参数和急停逻辑与 `mainpro` 不同 |
| [RunImages.cpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/RunImages.cpp#L223-L329) | 接摄像头看传统视觉和控制计算 | 名字像在跑图片集，实际读 `/dev/video0`。没有启动 AI 线程，也不发控制帧 |
| [StaticTest.cpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/StaticTest.cpp#L93-L236) | 给一张 JPG，分通道看二值化、边界、角点和锥桶 | `ReconElements()` 与控制计算已注释，单独运行看不到十字补线后的结果 |
| [PictureCap.cpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/PictureCap.cpp#L19-L81) | 采集训练或调试图片 | 在当前目录存 JPG，文件名由 `capname` 和从 0 开始的序号组成 |

### 3.2 核心文件放在哪

| 路径 | 读这里能弄清什么 |
| --- | --- |
| [src/trvision.hpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.hpp) / [src/trvision.cpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp) | 图像尺寸、点集、枚举、巡线、特殊元素和控制策略。大部分比赛逻辑都在这两个文件里 |
| [src/cap.h](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/cap.h) / [src/cap.c](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/cap.c) | 主程序的相机采集、缓冲、录制、索引和回放 |
| [src/mycapture.hpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/mycapture.hpp) | `RunImages` 和 `PictureCap` 使用的另一套 V4L2 封装 |
| [src/detection.hpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/detection.hpp) | 模型加载、预处理、推理、后处理和画框 |
| [src/MyMath.cpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/MyMath.cpp) | 用两点求直线斜率与截距，十字补线时会用到 |
| [src/MyUart.cpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/MyUart.cpp#L356-L431) | 当前主循环调用的串口打包发送函数。`comm.c`、`serial.cpp` 和 `uart*.hpp` 中还留着其他通信实现 |
| [src/headfile.hpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/headfile.hpp) / `commontype.hpp` | 公共头文件和类型别名。`json.hpp` 是 JSON 库，`stop_watch.hpp` 是计时工具 |
| [config.json](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/config.json) | 运行开关、巡线阈值、速度和各元素参数 |
| [res_datav1/](https://github.com/SteveZhang5th/SDUWH19THSmartCar/tree/f60d3d9064c77e354ce848292d83e189a0317db6/res_datav1) | `config/` 放推理配置，`model/` 放三个版本的模型与标签 |
| [images/](https://github.com/SteveZhang5th/SDUWH19THSmartCar/tree/f60d3d9064c77e354ce848292d83e189a0317db6/images) | 弯道、十字、岔路、环岛和道具车样图。`.vscode/` 与 `out/build/` 是开发和构建时留下的文件 |

### 3.3 第一次读代码，先跟这一小段

打开 [mainpro.cpp 的主循环](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/mainpro.cpp#L453-L504)，先略过初始化和画图。下面保留了核心调用的顺序，省去了参数和检测框的坐标换算。

```cpp
Binaryisation(Threshold);
ai_get_data_back();
RecYellowCone(frame, yellowxishu, yellowyuzhi);
// 将最近一次的检测结果整理到 Tr_result
Find_FengDing();
InitialiseFlag();
scanbotton();
getroadside();
getmidline();       // 先按现有边界和巡线方式算一遍
getdistance();
getlostside();      // 这里面还会调用 searchAngle()
ReconElements();    // 可能修改边界，也可能切换下一步该跟的边
getmidline();       // 控制实际读的是这一次的结果
getcontroldata_main(SpeedHigh, SpeedHighRange, SpeedMid, SpeedMidRange, SpeedLow);
```

`scanbotton` 的拼写沿用源文件，直接复制能搜到。两个 `getmidline()` 也确实都在代码里。想知道中间发生了什么，可以先跳到[十字路口那张图](#cross)。

<a name="vision"></a>

## 4. 从一张图里把路找出来

### 4.1 先把 320 × 240 变成 150 × 90

[GetROI 和预处理](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/mainpro.cpp#L398-L417) 的第一步，是把镜头里和巡线关系不大的地方裁掉。以 320 × 240 为例，矩形左上角在 `(10, 34)`，宽 300、高 205。缩放到 150 × 90 后，左上角是原点，`x` 向右增大，`y` 向下增大，车头在画面下方。后面说“第 40 行”都指数组下标 `y = 40`。

看一眼上面的赛道图，白路面和蓝地垫在红通道里明暗差得很明显。主程序取 OpenCV 的 BGR 图像第 2 号通道，做一次 3 × 3 均值滤波，再求阈值。换场地后如果黑边总是断，可以先用 `StaticTest` 把三个通道并排打开看看，省得对着一个本来就分不开的通道反复调阈值。

[手写的 Otsu](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L537-L588) 有两处省计算的处理。统计直方图时行、列都隔一个像素取样，一张图只看 3,375 个点。遍历候选阈值时从 5 开始，最多到 250，类间方差开始低于已找到的最大值就提前结束。因此和 OpenCV 对全图求出的阈值有差别很正常。

最终阈值还要加上 `HandThreshold`。像素值大于它就置白，其余置黑。这里的 `WHITE = 254`、`BLACK = 1`，自己加调试代码时，记得别拿 `== 0` 去找黑线。

### 4.2 弯道里，左边线能不能跑到画面右半边

能。左边线指赛道的左边，不保证一直待在屏幕左边。弯稍微急一点，如果拿图像中列当作左右两条边各自的搜索极限，远处那一截弯就很容易被截掉。

我在 [trvision.hpp 文件头](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.hpp#L1-L10) 里专门记过一次改动，日期是 2023 年 8 月 17 日。那次改动把更多工作交给了“封顶行”。

1. [Find_FengDing()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L484-L513) 从 `x = 9` 开始，每隔 10 列取一个位置，最多取 14 列。各列从下往上找遇到的第一个黑点。
2. 在这些行号里取最小值作为 `Topline`。行号越小，位置越靠上。某一列已经探到第 4 行，就可以提前结束。
3. [InitialiseFlag()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L71-L114) 再把封顶行、底行和左右边缘涂黑。左右轮廓各走各的，触到封顶行就停，不要求它们各守半幅图。

先找封顶，再画黑边。顺序倒过来，就有可能把自己画的线也拿去量一遍。这也是主程序里那句“注意该函数必须在前面运行”的来历。

另外还有一个容易混淆的量 [`dofhead`](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L519-L534)。它只盯着图像正中间这一列，从车头往上数还能看到多少行路。弯道里，远处的赛道可能已经拐到左上角了，正前方却只剩一小截。此时 `Topline` 仍然很靠上，`dofhead` 却很短。一个告诉巡线“远处还有路可以找”，一个提醒控制“正前方快到边了”。两者都用像素行描述，没有换算成实际距离。

### 4.3 八邻域每走一步，都要重新找一圈吗

[scanbotton()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L122-L186) 在图像底部第 88、87、86 行向两侧找连续黑点，先给两条边各找三个起点。如果正中间碰巧是黑的，还会尝试换几个起搜位置。接下来由 [Eightsearch()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L194-L280) 沿轮廓往前走。

源码里有一小段注释，特意把八个方向画了两遍。读 `cirpos` 时按图像坐标来看，实际编号如下。

| 左上 | 上 | 右上 |
| :---: | :---: | :---: |
| **4** ↖ | **5** ↑ | **6** ↗ |
| **3** ← | 当前点 | **7** → |
| **2** ↙ | **1** ↓ | **8** ↘ |

左边按编号递减，右边递增，越过 1 或 8 就绕回去。找到一个黑点后，除了记下它的坐标，还要记下**这一步是从哪个方向走过来的**。

举个左边线的例子。假设刚才沿 5 号方向向上走了一格，那么新位置正下方的 1 号点就是刚刚站过的地方。下一步再从那里找，肯定能找到黑点，可惜车要往前开。

所以代码在本次命中 4 或 5 时把 `posofleft` 设为 7。下轮先执行一次 `Getnextpos()`，真正第一个检查的是 6，之后才是 5、4、3……这里的 **7 是起扫前的编号**。照着代码重写时，少算这一步，巡出来的边线就可能换个走法。

![八邻域左边线命中 5 后，下一次先查 6，再查 5](docs/figures/neighbors.svg)

[getroadside()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L284-L378) 在一个循环里推进两条轮廓。某侧先碰到封顶行可以先停，另一侧继续找。程序还留了重复点判断和最多扫描到索引 345 的限制，防止某侧沿着异常轮廓一直打转。

### 4.4 一条边线，为什么要存两份

以十字为例。巡线点沿下内角横着走出去，又从上内角绕回来。同一个 `y` 上，可能躺着一整排点。

| 数据 | 怎么存 | 为什么留它 |
| --- | --- | --- |
| `leftside[]`、`rightside[]` | 按八邻域走过的先后顺序，保留坐标和转角 | 找角点要知道轮廓从哪里来、又拐到哪里去 |
| `midleft[y]`、`midright[y]` | 每行各留一个横坐标。左边取更靠右的点，右边取更靠左的点 | 算中线、数丢线、改某一段边界时，可以直接按行查 |

假设左边线在同一行经过 `x = 12、13、14、15`，点集里四个都留，`midleft` 只留 15。这样十字补线时可以改写逐行数组，又能回头从原始点集中取一小段轮廓算斜率。后面那个缺了一个角的十字，正好用到了这一点。

### 4.5 真实丢线和逻辑丢线，差在哪儿

拿仓库里的 [Bend.jpg](images/Bend.jpg) 看。近处路面很宽，左右黑边都能跑出画面。到了十字，原本看得见的黑边也会突然消失。只数贴着画框的行数，两种情况都叫丢线，开法却差得很远。

[getlostside()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L384-L443) 从第 85 行往上扫到第 19 行，并结合轮廓搜到的范围统计。左侧 `x < 3`、右侧 `x > 146` 算贴边。

- **真实丢线** `reallost*` 累计贴边的行数。从近处开始就贴着画框的那一截也算。
- **逻辑丢线** `lost*` 要先看见边线从有效位置转到画框旁，才开始累计这一段。中途恢复了就结束本段，后面还能再计下一段。`startlost*` 记下第一次转变的位置。
- **近处丢线** `crosslost*` 只统计 `y > 70` 的贴边行，辅助判断车头附近的路口是否已经过去。

拿左边线举例，假设从车头往上依次看到了下面几行。第 86 行只用来判断第 85 行之前有没有贴边。

| 行号，按扫描方向排列 | 86 | 85 | 84 | 83 | 82 | 81 | 80 | 79 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 左边界 x | 0 | 0 | 0 | 8 | 1 | 2 | 8 | 0 |
| 这一行记真实丢线 | — | ✓ | ✓ | | ✓ | ✓ | | ✓ |
| 这一行记逻辑丢线 | — | | | | ✓ | ✓ | | ✓ |

前两行贴边时，边线从一开始就在画框旁。到第 83 行它回到画面内，第 82 行又贴到画框，这才记下第一次逻辑丢线。上面这段的结果就是 5 行和 3 行。

复算时有一处左右不对称的细节。真实丢线和近处丢线两侧都用 `lostleft_pos_end` 限制统计范围，逻辑丢线才分别按各侧的截止行统计。

把 `HandThreshold` 设为 2，每张图单独启动一次，直接跑仓库里的巡线函数，就能得到下面这组数。复现方法放在[第 8 节](#one-frame)。

| 样图 | 左 / 右真实丢线 | 左 / 右逻辑丢线 | 这一帧说明了什么 |
| --- | ---: | ---: | --- |
| `Bend.jpg` | 12 / 25 | 0 / 0 | 近处贴边很多，往远处看没有新出现的缺口 |
| `Cross.jpg` | 29 / 29 | 29 / 29 | 走到路口，两条边一起断开 |
| `InRound.jpg` | 22 / 53 | 0 / 36 | 左边没有新缺口，右边有一大段开口 |
| `OutRound.jpg` | 43 / 67 | 7 / 0 | 单看这张图，不能知道车前面是否已经进过环 |

![弯道实测轮廓与贴边行分布，左侧 12 行、右侧 25 行，逻辑丢线均为零](docs/figures/bend.svg)

可以看到，弯道右侧和十字右侧的真实丢线只差 4 行，换成逻辑丢线，差了整整 29 行。多记一次“从哪儿开始丢”，比继续琢磨阈值该填 25 还是 29 有用得多。

### 4.6 在轮廓上找角点

[searchAngle()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L629-L749) 每隔 4 个轮廓点取一个候选点，向前、向后各隔 7 个点，比较两段行进方向。直线上的方向变化接近 0°。变化超过 25°，并且严格大于前后各 4 个点的值，才留下这个局部峰值。

接着看候选点前后第 4 个点的连线中点，判断它落在候选点的哪一侧。左右边界的判断互为镜像，最后把角分成下内角 `1`、上内角 `2` 和外角 `-1`。每个角还保存了它在原轮廓里的下标 `num`。这个下标相当好用，补线时可以沿着边往回退几个点，绕开拐角本身。

源码里还保留了逆透视矩阵和 `Get_angle()`。这条主流程实际用的是 [vector_cos()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L776-L784)，直接在图像坐标系里计算方向变化。

<a name="ai"></a>

## 5. 模型认图案，巡线照常跑

### 5.1 一次检测是怎么做的

[AI 线程](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/mainpro.cpp#L109-L157) 取到的是原始压缩帧，自己解码，把画面顶部约 5% 涂黑，再交给 [PPNCDetection](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/detection.hpp#L159-L291)。图像从 BGR 转 RGB，直接缩放到 320 × 320，除以 255，按通道做标准化，再排成 NCHW。

PPNC 先跑网络，ONNX Runtime 用 `post.onnx` 处理输出，随后 PPNC 跑非极大值抑制（NMS），合并重叠的候选框。`render()` 丢掉分数低于 0.50 的结果。默认模型的 [label_list.txt](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/res_datav1/model/10classv2/label_list.txt) 顺序直接参与后面的条件判断。

| 编号 | 标签 | 比赛里用来判断什么 |
| --- | --- | --- |
| 0 / 1 | `bomb` / `bridge` | 炸弹区 / 坡道 |
| 2 / 4 / 7 | `safety` / `danger` / `spy` | 道具车应当绕过、碰撞还是超越后逼停 |
| 3 | `cone` | 模型有这一类，当前主流程另用颜色提取锥桶位置 |
| 5 / 8 | `evil` / `thief` | 维修区向右 |
| 6 / 9 | `patient` / `tumble` | 维修区向左 |

检测框中心按整幅 320 × 240 的比例映射到 150 × 90。巡线图在缩放前还裁过一圈，这一步没有扣掉裁剪偏移。用来判断左右大致位置很方便，真要把框边和某一行黑线逐像素对齐，就要把两套坐标重新算清楚。

### 5.2 主循环不等 AI

相机、巡线和推理有三个不同的工作节奏。[采集线程](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/cap.c#L48-L67) 继续从驱动取图，主循环没来得及取走的旧帧可以被新帧替换。否则车越跑越远，程序却还在排队看刚才那个弯。

[ai_get_data_back()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/mainpro.cpp#L165-L189) 做了两件事。推理线程空闲时，主循环拿回已经完成的结果，顺手把手上这帧送过去，用条件变量唤醒它。推理还没结束时，主循环保留上一次的结果，接着巡线。

```mermaid
sequenceDiagram
    participant C as 采集线程
    participant V as 巡线主循环
    participant A as AI 线程
    C->>V: 取到图像 A
    V->>A: 送入 A 并唤醒
    C->>V: 取到图像 B
    V->>V: AI 忙，处理 B 的边线
    A-->>V: A 的检测结果已就绪
    C->>V: 取到图像 C
    V->>A: 取回结果并送入 C
    V->>V: 结合 C 的边线和 A 的类别
```

这张图只举一种可能的时序。看代码里的 `InPropCount = 2` 时就得多想一步。主循环连续两次读到 `spy`，可能是同一个检测框被用了两遍。要改成“模型独立确认两次”，可以在 `ai_end_frame` 表示新结果到达时再更新分类计数，或给结果带上帧号。

### 5.3 既然模型能认锥桶，为什么再写一遍

维修区的标志牌告诉我该向左还是向右。真正把方向打过去的时机，得看离车最近的锥桶到了哪一行。车每往前走一点，这个位置都在变。

所以 [RecYellowCone()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L1323-L1363) 每帧直接在巡线用的彩色小图上算 `G − k × B`。黄色里绿色分量高、蓝色分量低，蓝地垫刚好相反。做一次 3 × 3 膨胀后取外轮廓，去掉外接矩形面积小于 40 的候选，留下中心、宽和高，写进 `conelist`。维修区和炸弹区共用这份列表。

有个容易调半天的细节。原实现把负值置零，把高于 `yellowyuzhi` 的值置为 254，中间的小正值仍然保留。`findContours` 把非零都看作前景。遇到大片误检时，先看 `yellowxishu` 和原图颜色，单改 `yellowyuzhi` 可能看不出多少变化。

<a name="elements"></a>

## 6. 赛道上的特殊元素

### 6.1 先认清三个状态变量

[trvision.hpp 里的三个枚举](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.hpp#L201-L232) 分别回答三个问题。

| 变量 | 它管什么 | 以右环岛为例 |
| --- | --- | --- |
| `elementflag` | 这段路正在做什么 | `PreRightRound`，准备进右环 |
| `crossflag` | 普通巡线时，刚才的十字还有没有后续影响 | 主状态离开 `Normal` 后，下一次处理会清掉这个辅助状态 |
| `controsideflag` | 这次生成引导线，参考哪条边 | 预入右环先选 `LeftSide`，进环后再切 `RightSide` |

[ReconElements()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L1452-L1494) 看起来长，调试时先盯住当前的 `case` 就行。它每轮只进入一次 `switch`。某个分支把 `elementflag` 改了，新分支要等下轮才会执行，后面的 `getcontroldata()` 却能立刻读到新状态。于是回放里偶尔会看到“速度已经变了，巡线策略下一帧才变”。

文中涉及状态计数的“几帧”都按相关分支实际执行的次数理解，不宜拿相机标称帧率直接换算成秒。

<a name="cross"></a>

### 6.2 十字路口少了一个角，还能不能补

能。仓库里的 [Cross.jpg](images/Cross.jpg) 恰好就是这个例子。

单独处理这张图时，右侧找到了下内角 `(126, 49)` 和上内角 `(109, 10)`。左侧有下内角 `(29, 49)`，上面的拐点却被分到了外角。要是规定左右各找齐两个内角才能补线，这一帧就只能看着两条边跑出画面。

[MakePreCrossLine()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L830-L1059) 给不同情况留了几种补法。

- **上下内角都有**，优先连接两个角。连出来的方向明显不合适，再改用入路口前的短边估计方向。
- **一侧少了上内角**，完整的一侧照常连线。另一侧找到下内角在轮廓中的序号 `num`，退回 `num − 2` 和 `num − 6` 两个点，用进入十字前的方向往远处延长。
- **车头已经进了路口**，下内角可能出了画面。如果上内角和丢线特征还符合条件，就取上内角后面第 2 和第 6 个轮廓点，反过来往车头方向补。

<details>
<summary>对照源码看补线分支的判断顺序</summary>

下面只画选择补法的主干，省略了外角、丢线行数和轮廓点下标等保护条件。

```mermaid
flowchart TD
    T["双侧都有角点？"] -->|"否"| S["保留当前边界"]
    T -->|"是"| A["上下内角齐全？"]
    A -->|"是"| F["连上下角，方向异常则外推"]
    A -->|"否"| B["两个下角和一个上角？"]
    B -->|"是"| G["一边连线，一边往上补"]
    B -->|"否"| C["两个上角可用？"]
    C -->|"是"| H["沿远处轮廓往下补"]
    C -->|"否"| S
```

</details>

这张图走的是[第二种分支](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L909-L953)。左下内角的下标为 39，往回取到第 37 点 `(28, 51)` 和第 33 点 `(26, 55)`。沿这段直线往上延，到第 40 行时，横坐标约为 33.5，存进整数数组后就是 33。

![十字样图第 40 行的边界和中线，补线前后对照](docs/figures/cross.svg)

| 同一张图的第 40 行 | 左边界 | 右边界 | 中线 | 相对图像中心 75 的偏差 |
| --- | ---: | ---: | ---: | ---: |
| 第一次求中线 | 0 | 149 | 74 | −1 |
| 补线后重算 | 33 | 122 | 77 | +2 |

补线前中线在 74，看起来还挺居中。问题是，无论车从什么角度进十字，只要两边都取到画框，算出来永远是 74。第二次求中线，把车进路口前的方向带了进来。这也是为什么看十字补得好不好，我会先看两条边，再看中间那条绿线。

**十字还带了一个小状态机。** [CrossStateEnable](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L1653-L1761) 控制的是后续 Alpha 弯处理。关闭它，前面的十字补线依然会执行。普通状态下，程序在一个 20 次的计数窗口里累计到 10 次补线，会记住刚过十字。接着结合单侧丢线、另一侧轮廓的走向等特征，判断是否进入对应方向的 Alpha 弯，必要时改单边巡线。识别到出口特征或计数超时后清掉这个状态。

### 6.3 要进右环岛，为什么先跟左边线走

先看 [InRound.jpg](images/InRound.jpg)。沿右边找，轮廓会绕着开口拐进去。开口刚露出来就跟它打方向，车很容易提前往右扎。此时左边那条线还连贯，可以先借它稳住车头。

![右环岛入口的开口和下内角，当前帧切到预入环状态](docs/figures/round.svg)

这张样图的右侧逻辑丢线有 36 行，左侧为 0，右下内角位于 `(140, 57)`。再结合轮廓长度、角度和 `dofhead`，程序从 `Normal` 进入 `PreRightRound`。把 [OutRound.jpg](images/OutRound.jpg) 单独喂进去，却只得到 `Normal`。出环的判断写在进环之后，单张图没有前面的经历。

```mermaid
flowchart TD
    N["Normal · 正常巡线"] -->|"右侧开口与角点符合特征"| P["PreRightRound · 先循左边"]
    P -->|"确认入环特征"| I["InRightRound · 切右边入环"]
    I -->|"右侧丢线和左下角符合条件"| O["OutRightRound · 循右"]
    O -->|"确认出口角点"| X["AcrossRightRound · 循左"]
    X -->|"稳定通过出口"| N
    P -.->|"等待超时"| N
    O -.->|"出环超时"| N
```

| 正在执行的阶段 | 当时的处理 |
| --- | --- |
| 预入环 | 跟左边线，偏移基准取 36。右侧入环特征得到确认并满足计数条件后再切换 |
| 入环 | 改跟右边，打角行移到 58、59。入环初段给转向留一个保底量，避免刚好算出很小的偏差而错过入口 |
| 环内 | 左边线重新连贯并伸到画面右半边时，可以恢复双边居中。这里正好用到允许边线越过图像中列的设计 |
| 出环 | 沿右边走，打角行改到 55、56。看到出口特征后再切到左边，跨过出口，恢复正常巡线并扣掉一次准入次数 |

左环岛的处理方向相反，参数却没有完全照搬。比如配置里入右环偏移 38，入左环偏移 27。换车调试时，先看状态切换点对不对，再分别调两个方向的偏移。入口判断晚了十几帧，单靠多打一点方向很难补回来。

源码可对照 [进出环特征](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L1174-L1291)、[分阶段巡线](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L1764-L1929) 和 [入环打角保底](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L2436-L2492)。

### 6.4 维修区分两步，先决定去哪边，再决定什么时候拐

[标志牌判断](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L1494-L1545) 把 `patient`、`tumble` 归到左边，`evil`、`thief` 归到右边。同一类在没有其他三类干扰的情况下连续满足计数要求，方向就记在 `MaintenWay` 里。接下来靠[锥桶位置](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L1949-L2014) 走完这段路。

```mermaid
flowchart TD
    L["patient 或 tumble"] -->|"记住向左"| A["RecMaintenWay"]
    R["evil 或 thief"] -->|"记住向右"| A
    A -->|"两次均至少有 3 个锥桶"| B["PreMainten · 按 y 排序"]
    B -->|"最近锥的中心 y 大于 60"| C["记住近锥已经到过车头"]
    C -->|"最大 y ＜ 50，最小 y ＞ 3"| D["InMainten · 按方向打角"]
    D -->|"中央锥桶越过退出线"| E["OutMainten · 倒车"]
    E -->|"正前方可见行数大于 60"| F["Normal · 低速恢复巡线"]
```

为什么先等 `y > 60`，再等 `y < 50`？一开始从远处看，锥桶本来就在画面上半部。只写后半句，车还没到入口就能满足条件。先记住“有一只锥桶已经很近”，等最大 `y` 又变小，往往意味着刚才那只已经出了画面，排在第一位的换成了下一只。

进入维修区后，若有锥桶中心落在 `55 < x < 105` 且 `y > OutConeDIstance`，就保留原先的转向量，改给倒车指令。

这里不用给每只锥桶分配编号。代价是近处锥桶漏检时也可能出现同样的跳变，所以调试这一段要连着看几帧，特别留意排序第一的目标有没有突然换掉。

### 6.5 炸弹区，一只锥桶只换一次边

识别到 `bomb` 后，程序在 [PreBoom](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L2015-L2062) 里等锥桶。按纵坐标从大到小排，先看最靠下的那只。它在左边，就循右边线让开，反之亦然。累计至少 4 次看到锥桶，且最靠下的中心满足 `y > 45`，才切到 `YellowHinder`。

最容易写错的是换边。假如只写“锥桶到了第 79 行就换方向”，锥桶在车头停留三帧，左右就能换三次。为此，[YellowHinder](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L2063-L2147) 把一次经过拆成三个时刻。按仓库当前的阈值，过程如下。

| 先后 | 观察量 | 程序记住什么 |
| --- | --- | --- |
| ① 允许下一次切换 | 最靠下的锥桶，框的**上沿** `y ≤ 50` | `HinderWayMetux` 置真，打开一次换边机会 |
| ② 确认这只锥桶已经很近 | 框的**上沿** `y > 79`，并且还剩换边次数 | `EnableTurn` 置真，先不换边 |
| ③ 下一只进入合适位置 | 当前排第一的框**中心**回到 `48 ≤ y < 79` | 翻转一次循边方向，扣一次 `YellowCount`，清掉等待标志 |

![用三帧示意锥桶的上沿触发与中心位置换边](docs/figures/cones.svg)

`YellowCount` 填的是还要换几次边。第一只已经决定了起始方向，三只锥桶之间只需换两次，所以配置里写 2。锥桶消失后，如果黑块一边的上内角、外角和位置都符合要求，再进入 [OutHinder](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L2107-L2187)，沿另一侧绕出去。

### 6.6 同样是前面有车，三种开法

| `danger8-10r197.jpg` | `spy8-10r138.jpg` |
| :---: | :---: |
| ![右前方危险道具车](images/danger8-10r197.jpg) | ![右前方间谍道具车](images/spy8-10r138.jpg) |

[道具车判断](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L1570-L1652) 先区分图案，再把目标在左还是在右记进 `PropWay`。下面假设道具车都在右侧，比较一下[后续动作](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L2190-L2322)。

| 类别 | 状态 | 小车怎么走 |
| --- | --- | --- |
| `safety` | `GoSafety` | 还会检查角点数量。确认后靠左侧通过，等目标消失，再结合右边轮廓判断是否恢复 |
| `danger` | `PreDanger` | 按比赛任务要求靠右，向道具车所在的一侧行驶。目标消失后结合角点和计数退出 |
| `spy` | `PreSpy → OverSpy → StopSpy` | 先靠左超越，再回到右侧。原侧真实丢线少于 2 行且 `dofhead ≤ 40`，或等到超时，进入停车阶段。计数结束再走 |

最有意思的是 `spy`。超车以后，画面里已经不容易看到原来的道具车了。前面记下它在右侧，这时候才派上用场。要是每一帧都只问模型“车现在在哪边”，刚超过去就没答案了。

### 6.7 坡道与斑马线

**坡道。** 看到 `bridge` 还要有足够长的前方路面，`dofhead > 72`，持续满足计数后才会进入 `Bridge`。按 `BridgeSpeed` 跑过这一段，状态计数到 180 后回到普通巡线。识别开关也会在进坡时关闭，避免同一块标志反复触发。[入口判断](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L1558-L1572) · [退出条件](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L2323-L2331)

**斑马线。** 发车后先在 `Normal` 分支累计 300 次，再启用 [recozebra()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L1062-L1096)。程序在第 40～75 行横向数黑白跳变，单行数到 12 次记作一行命中，两行命中就进 `ZebraFlag`。控制先给 12 次速度指令 40，之后给 −1。主循环另用 `CountZebraStop` 倒计数，计满后跳出。停车指令具体如何执行，要对照下位机程序。

<a name="control"></a>

## 7. 中线有了，方向和速度怎么给

### 7.1 车要跟的线，未必在路中央

到了环岛和绕障区域，`midline` 这个名字多少有点误导。更准确地说，它是这一段希望车去跟的线。[getmidline()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L2381-L2395) 有四种写法。

| 策略 | 引导线的横坐标 |
| --- | --- |
| `MidSide` | `(midleft[y] + midright[y]) / 2` |
| `LeftSide` | `midleft[y] + 有效偏移` |
| `RightSide` | `midright[y] − 有效偏移` |
| `Straight` | 只把两条预设打角行上的目标写成图像中心 |

[Sidepianyifitting()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L2340-L2355) 根据第二条预设打角行上边线的位置，算一个修正量，限制在 0 到 `Sidepianyi` 之间，再从基准偏移里减掉。以循左边为例，假设左边界在 19，基准偏移为 36，修正量就是 `int((75 − 36 − 19) × 0.1) = 2`。实际向右偏 34 个像素，目标落在 53。

这里的偏移单位是小图里的像素。相机俯角一变，同样的 34 个像素落在地面上可能就不是原来的位置了。

### 7.2 第 40 行已经看不到路了怎么办

正常巡线看第 40、41 行，分别取中线相对 `Mid = 75` 的横向偏差，再按 7∶3 加权。[getcontroldata()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L2397-L2424) 里还有一步，经常比权重本身更影响结果。

假设此时 `Topline = 50`。原先准备看的两行都在封顶行以上，巡线已经停了。继续读第 40 行，很可能只读到初始化时写进去的 75，偏差刚好为零。眼前明明是个急弯，计算结果却让车直走。

程序会把取样位置移到第 51、52 行，再适当放大偏差。

| 量 | 这一次怎么算 |
| --- | --- |
| 实际打角行 | `Topline + 1` 和 `Topline + 2`，即 51、52 |
| 补偿系数 `datak` | `1 + (50 − 40) × 0.15 = 2.5` |
| 示例中线 | 假设两行的横坐标分别是 81、79，偏差就是 6、4 |
| 转向量 | `int((0.7 × 6 + 0.3 × 4) × 2.5) = 13` |

![预设取样行在封顶行以上时，向车头方向调整取样行](docs/figures/lookahead.svg)

如果第二行超过 `CamH − 15`，两行都限到第 75 行。环岛等状态还会改预设行和最终转向量。看调试窗口时，`waycontrolline1` 是原本想看的行，`realcontrolline1` 才是实际取值的行。

### 7.3 加速要等一等，停车要分情况

[普通巡线的速度分段](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L2572-L2617) 看 `dofhead`。小于 60 时给低速，60 到 75 之间用中速和范围做线性插值。达到 75 后还要保持一段时间，计数到 15 才切到高速。中途视野变短，计数清零。

这里有个很容易让人怀疑自己没重新编译的地方。仓库里的 `SpeedHigh` 和 `SpeedMid` 恰好都是 85，`SpeedMidRange` 又是 0。原样运行，跨过 75 这条线，速度指令当然看不出变化。

特殊元素各有速度。比如进维修区给 40，退出来给 −32，退出后还有一段速度为 45 的恢复期。停车则要分清终点斑马线、道具车逼停和异常急停。前两种是比赛任务，后者在主循环里单独判断。

[mainpro 的急停逻辑](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/mainpro.cpp#L498-L545) 会在起步初段及进出维修区时反复清掉异常计数。满足 `dofhead < 3` 且 `CountOutMainten < 5` 时累计，连续达到 15 次就置急停标志。检查在这一轮串口发送之后，**从下一次发送起**把电机指令改成 0，转向字段仍然保留。

### 7.4 九个字节发给下位机

当前调用的是 [usb_uart_send_4_0()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/MyUart.cpp#L356-L432)。仓库里还留着其他协议版本，联调时先看调用点，再看打包函数。

| 字节下标 | 内容 | 编码约定 |
| --- | --- | --- |
| 0 | 帧头 | `0xFF` |
| 1、2 | 14 个标志位 | 每字节用低 7 位，依次放 `flag[0..6]` 和 `flag[7..13]` |
| 3、4 | 电机指令 | 绝对值按除以 100 的商和余数拆开，负号写入第 4 字节最高位 |
| 5 | 转向指令 | 先限到 ±120，低 7 位放绝对值，最高位表示负号 |
| 6 | 距离字段 | 最大 254。`mainpro` 传 0，`pthreadcap` 传 `dofhead` |
| 7、8 | 斜率字段 | 乘 10000 后按百位拆分。第 7 字节最高位在斜率小于或等于 0 时置 1 |

拿[十字那一帧](#cross)算一下。第 40、41 行补完以后，中线都是 77，转向偏差是 +2。主程序调用时传的是 `-controldata`，所以串口里装的是 −2，编码为 `0x82`。假设这一帧没有额外标志，电机指令为 85，`mainpro` 发出的 9 个字节应当是 `FF 00 00 00 55 82 00 80 00`。

倒数第二个字节为什么是 `80`？两个主入口给的斜率都是 0，而打包时只有 `slope > 0` 才走正数分支。零也被带上了符号位。抓包看到 `80 00` 时，按这份协议解出来仍是零。

要查左右打反，先把画面上的偏差、发送前的负号、下位机解码后的符号逐个对上。

<a name="debug"></a>

## 8. 不用每改一行代码就把车放回赛道

<a name="one-frame"></a>

### 8.1 只有电脑，先跑一张十字图

如果只是想看八邻域和补线效果，下面这个小实验就够用。它直接调用仓库里的 `trvision.cpp` 和 `MyMath.cpp`，不打开相机、串口或 AI 模型。需要 C++17 和带开发头文件的 OpenCV 4。

第 4、6 节的样图数据按这个流程离线计算，每张图从初始状态独立运行。保留了原程序的 ROI 裁剪，因此即使 `Cross.jpg` 本身已经是 150 × 90，仍然要再裁剪缩放一次。跳过这一步，角点和行号都会变。

<details>
<summary><strong>展开单图示例与编译命令</strong></summary>

在 [master 分支](https://github.com/SteveZhang5th/SDUWH19THSmartCar/tree/master) 的工程根目录，新建一个临时文件 `one_frame.cpp`。开头的两个宏借用了现有头文件的包含保护，跳过采集和串口依赖，只用于这次独立实验。运行完整工程时不用加它们。

```cpp
#include <iostream>
#include <opencv2/opencv.hpp>
using namespace std;

// 这里只看巡线，跳过 headfile.hpp 里的采集和串口头文件。
#define __CAPTURE_H__
#define _MyUart_h
#include "src/trvision.cpp"

int main(int argc, char** argv) {
    cv::Mat f = cv::imread(argc > 1 ? argv[1] : "images/Cross.jpg");
    if (f.empty() || f.cols <= 20 || f.rows < 7) return 1;
    cv::Mat roi = f(cv::Rect(10, f.rows/7, f.cols-20, f.rows*6/7));
    cv::Mat small, red;
    cv::resize(roi, small, {CamW, CamH});
    cv::extractChannel(small, red, 2);
    cv::blur(red, red, {3, 3});
    memcpy(images, red.data, sizeof images);
    Threshold = otsuThreshold(images[0], CamW, CamH) + 2;
    Binaryisation(Threshold);
    RecYellowCone(small, 1.8, 2);
    Find_FengDing();
    InitialiseFlag();
    scanbotton();
    getroadside();
    getmidline();
    getdistance();
    getlostside();
    auto row = [] {
        cout << +midleft[40] << ' ' << +midright[40] << ' '
             << +midline[40] << '\n';
    };
    row();
    CrossStateEnable = true;
    ReconElements();
    getmidline();
    row();
    cout << ElementString[elementflag] << "  "
         << +lostleftside << ' ' << +lostrightside << '\n';
}
```

在工程根目录编译。示例直接包含了 `trvision.cpp`，命令里不用再单独编译它。

```bash
g++ -std=c++17 -O2 one_frame.cpp src/MyMath.cpp \
    $(pkg-config --cflags --libs opencv4) -o one_frame

./one_frame images/Cross.jpg
./one_frame images/InRound.jpg
```

以 OpenCV 4.10 的一次离线运行结果为例，十字图输出如下。前两行依次是补线前、补线后的左边界、右边界和中线。最后一行是主状态及左右逻辑丢线行数。

```text
0 149 74
33 122 77
Normal  29 29
```

十字补线发生在 `Normal` 分支里，所以输出 `Normal` 完全正常。换成入环图，最后一行是 `PreRightRound  0 36`，还能看到源码里打印的状态切换提示。若要核对真实丢线，在 `getlostside()` 后打印 `+reallostleftside`、`+reallostrightside` 即可。这里一元 `+` 用来把 `uint8` 提升为整数，避免输出成字符。

</details>

### 8.2 跑一圈，把程序看到的东西带回来

[cap.c](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/cap.c#L312-L367) 把一轮录制分成两个文件，位置相对于启动程序时的工作目录。

| 文件 | 里面存了什么 |
| --- | --- |
| `record/data` | 一帧帧压缩图像，按设置在各帧后面接上元数据 |
| `record/index` | 采集帧号、该帧图像字节数，带元数据时再多一列元数据字节数 |

回放初始化时先把每条记录的长度累加，得到文件偏移。往回退十帧只需要查索引、移动读指针。采集线程可能跳过旧图，所以“往后十条记录”和“采集帧号加十”并不总是同一件事。

[元数据](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/mainpro.cpp#L419-L449) 留了定时标志、里程和速度字段。当前 `mainpro` 里后两项没有接入实际回传，不能用这些数去还原真实车速。录制保存的是主循环取到的图像，AI 检测结果和整套状态机没有一起存下来。

> [!WARNING]
> `mainpro 1` 启动时会清空当前工作目录里的 `record/`，再开始新录制。想留的那一圈先把整个目录改名备份。`cap.c` 还设了 `MAX_ID = 10000`，录制使用的是采集帧号，不能把它当无限长录像机。

### 8.3 回放按键与窗口

把 `visionenable` 设为 `true`，在放有 `record/` 的目录运行 `./mainpro 2`。这里仍要有板端模型和推理环境。默认逐帧等待输入，窗口获得焦点后按键。

| 按键 | [主循环实际处理](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/mainpro.cpp#L548-L584) |
| --- | --- |
| `s` | 切到连续播放。这一轮没有挪动读指针，当前帧会再算一次 |
| `a` | 后退一条记录，切回单步 |
| `z` / `c` | 后退 / 前进十条记录，切回单步 |
| 空格等其他普通键 | 前进一条记录。连续播放时要先用 `a` 等键切回单步 |
| `q` | 退出回放 |

[Vision()](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/mainpro.cpp#L600-L703) 里，`GrayImage` 把左边界画成蓝色，右边界画成品红色，中线画成绿色。红点画在图像中心列和实际打角行的交点，方便看绿线离它多远。`Data` 显示边界长度、真实与逻辑丢线、当前元素、打角行和偏差。`AiImage` 看识别框，记得它更新得可能慢一些。

### 8.4 假设车在右环岛冲了出去

我会先找出车开始偏离的那一帧，再往前看一小段。

1. **先看入环前的右边线。** 如果缺口已经出现，`lostrightside` 却很小，就回头查二值化、种子点和轮廓。这个阶段先别动舵机参数。
2. **再看状态有没有切对。** 对着 `elementflag` 和角点，查车走到哪里才从 `Normal` 变成 `PreRightRound`，又在哪里切到 `InRightRound`。
3. **最后看控制。** 状态对了，再看跟的是哪条边、打角行有没有下移、保底量什么时候退出。绿线已经对了车却往相反方向走，就去查串口符号。

这时候 [带计算的快进](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/mainpro.cpp#L230-L243) 很好用。比如想看第 1200 帧附近，可以用 `./mainpro 2 1150` 从头计算到稍早的位置，再逐帧看。录制里没有某个采集帧号时，只能停在它附近。

**倒回画面不会倒回计数器。** `a` 和 `z` 只改读图位置。要验证状态切换是否真的提前了，重新启动回放，让前面的帧按顺序再走一遍。AI 仍在异步运行，结果交接的时刻也可能与上一次不同。

<a name="build"></a>

## 9. 编译、运行与调参

### 9.1 先选对分支，再确认依赖

```bash
git clone --branch master --single-branch https://github.com/SteveZhang5th/SDUWH19THSmartCar.git
cd SDUWH19THSmartCar
```

如果目录里只有一份 README，先看自己是不是在 `main`。完整工程在 `master`。只想做[单图实验](#one-frame)的同学，到这里就可以跳回去了。

整套程序按当年的板端环境组织。下面是根据当前源码和 [CMakeLists.txt](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/CMakeLists.txt#L1-L57) 整理的配置方法。单图巡线和串口打包样例做过离线核对，整套板端推理、相机采集和实车联调还需要配套环境。

| 依赖 | 检查内容 |
| --- | --- |
| 编译工具 | Linux、CMake、支持 C++17 的 g++、pkg-config、pthread、tar |
| OpenCV | 开发头文件、图像编解码、图像处理与窗口支持。`RunImages` 和 `PictureCap` 使用 `cvDecodeImage` 等旧接口，换用新版 OpenCV 时可能要改为 `cv::imdecode` |
| GLib / LibSerial | pkg-config 能找到 `glib-2.0`、`libserial`，头文件包含 `libserial/SerialPort.h` |
| 板端推理 | pkg-config 能找到 `ppnc` 和 `onnx`，还要能包含 `predictor_api.h`、`onnxruntime_cxx_api.h`。只装 Python 的 ONNX 包不能满足 C++ 依赖 |

```bash
g++ --version
cmake --version
pkg-config --modversion glib-2.0 libserial ppnc onnx
file res_datav1/model/10classv2/deploy_paddle.so
grep -n '/root/workspace/SDUWHSmartCar' ./*.cpp
```

编译前留意三类路径。

1. **配置和样图。** 五个入口都写了绝对路径 `/root/workspace/SDUWHSmartCar/config.json`，`StaticTest` 还会读同一根目录下的 `images/`。仓库名里多了 `19TH`，克隆后目录名也就不同了。建议统一改成实际路径。若按下面的方式从 `build/` 启动，也可以分别改成 `../config.json` 和 `../images/`。
2. **模型。** [detection.hpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/detection.hpp#L53-L145) 从当前工作目录向上一级找 `res_datav1/`。初始化还会把 `nms.tar` 解到当前目录，用 g++ 重新链接 `nms.tar.so`，并写回模型目录。两个位置都需要写权限。
3. **设备。** 相机设备名见 [cap.c](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/cap.c#L68-L79)，串口设备名见 [mainpro.cpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/mainpro.cpp#L343-L353)。`pthreadcap`、`RunImages` 和 `PictureCap` 也有各自的设备路径。先确认系统实际分配的设备名和访问权限。

### 9.2 编译与启动

在工程根目录执行。下面用 CMake 3.13 及以上支持的 `-S`、`-B` 写法，建一个新的一级子目录，仓库里自带的 `out/build/x64-Debug` 不需要拿来接着编译。

```bash
cmake -S . -B build
cmake --build build --target mainpro -j2
# 需要哪个调试入口就单独编译哪个
cmake --build build --target StaticTest -j2
cd build
```

如果想编译表中其他入口，把命令里的目标名换成相应的程序名即可。当前 CMake 在配置阶段统一检查依赖，即使只编译 `StaticTest`，也会先检查 PPNC 和 ONNX。普通电脑缺这些库时，可以直接用第 8 节的独立示例。`-mcpu=native` 和模型动态库也与平台有关，复制编译目录并不能完成移植。

> [!IMPORTANT]
> 仓库里的 `UartSendEnable` 默认是 `true`。第一次接线调试，建议先断开动力或让驱动轮悬空，把它改为 `false`，确认图像、状态和指令方向后再联调。回放模式自身禁止串口发送。`visionenable` 和串口开关彼此独立。

| 在 `build/` 里运行 | 用途与前提 |
| --- | --- |
| `./StaticTest` | 设置 `TestPicName`，按提示输入 1，查看各通道、锥桶和角点。需要可用的图形显示环境 |
| `./PictureCap` | 按 `s` 保存，`Esc` 退出。每次从 0 编号，检查同名文件，照片需自行放入静态测试的 `images/` 目录 |
| `./RunImages` | 按终端提示输入 1 并回车，接相机看实时传统视觉。控制计算沿用写在源文件里的测试参数 |
| `./pthreadcap` | 实时巡线与推理。要看实时图像，打开 `visionenable` |
| `./mainpro 0` | 正常运行，省略参数也走这个模式 |
| `./mainpro 1` | 正常运行并录制。**启动前备份已有的 `record/`** |
| `./mainpro 2` | 从 `record/data` 和 `record/index` 回放。当前仓库没有附整圈录制数据 |
| `./mainpro 2 1200` | 默认索引含元数据，带计算快进到采集帧号 1200 附近 |
| `./mainpro 2 1200 0` | 仅供没有元数据的旧式两列索引使用。不要拿它读三列索引，否则偏移会算错 |
| `./mainpro 3` | 源码注释写“正常跑+显示”。这一版只打开调试按键逻辑，`Vision()` 仍要求回放模式，实时看图优先用 `pthreadcap` |

### 9.3 config.json 速查

下面列的是仓库中 [config.json](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/config.json) 的值。键名保留原拼写和大小写，包括 `OutConeDIstance` 里的大写 `I`。配置在启动时读取，改完要重新运行程序。

| 顶层参数 | 当前值 | 调什么 |
| --- | --- | --- |
| `UartSendEnable` / `visionenable` | `true` / `false` | 控制帧发送 / 可视化。回放显示还会被配置里的开关覆盖 |
| `EmergencyStop` / `Outblackcount` | `true` / 30 | 异常停车开关及计数。后者只在 `pthreadcap` 的判定中生效 |
| `HandThreshold` | 2 | 加到自动阈值上。调大后相同亮度的像素更难判白 |
| `yellowxishu` / `yellowyuzhi` | 1.8 / 2 | 黄色提取的蓝通道系数和高亮阈值 |
| `CrossStateEnable` / `CountZebraStop` | `true` / 100 | 十字辅助状态开关 / 进入斑马线状态后主循环退出倒计数 |
| `capname` / `TestPicName` | `test01` / `danger8-10r197.jpg` | 采图文件名前缀 / 静态测试文件名 |

<details>
<summary><strong>展开速度、环岛、维修区、炸弹区、坡道和道具车参数</strong></summary>

同一行的参数名和数值按从左到右一一对应。偏移和图像行号均按 150 × 90 的小图计算。

| 分组 | 键名 | 当前值 | 含义 |
| --- | --- | --- | --- |
| `speed` | `SpeedHigh` / `SpeedMid` / `SpeedLow` | 85 / 85 / 80 | 高、中、低速基值 |
| `speed` | `SpeedHighRange` / `SpeedMidRange` | 0 / 0 | 高速范围传入后未使用，中速范围参与插值 |
| `Round` | `RightRoundTime` / `LeftRoundTime` | 2 / 2 | 右、左环岛的准入次数 |
| `Round` | `PreRoundSpeed` / `InRoundSpeed` / `OutRoundSpeed` | 75 / 75 / 75 | 预入、入环、出环速度 |
| `Round` | `InRightBoundPianyi` / `InLeftBoundPianyi` | 38 / 27 | 入右环、左环的偏移基准 |
| `Round` | `OutRightBoundPianyi` / `OutLeftBoundPianyi` | 34 / 26 | 出右环、左环的偏移基准 |
| `Mainten` | `InMaintenCount` / `OutConeDIstance` | 2 / 66 | 标志确认次数 / 中央锥桶触发倒车的行阈值 |
| `Mainten` | `PreMaintenSpeed` / `InMaintenSpeed` / `OutMaintenSpeed` | 75 / 40 / −32 | 准备进区、驶入、倒车退出 |
| `Mainten` | `LeftMaintenWay` / `RightMaintenWay` | −53 / 53 | 左、右入区使用的固定转向量 |
| `Boom` | `InBoomCount` / `InBoomWay` | 3 / 0 | 炸弹标志计数阈值 / 首锥方向，0 自动、1 右、2 左 |
| `Boom` | `PreBoomSpeed` / `YellowHinderSpeed` | 38 / 35 | 预入区、绕锥速度 |
| `Boom` | `YellowChangeLine` / `YellowCount` | 79 / 2 | 换边触发行 / 剩余换边次数 |
| `Boom` | `LeftHinderPianyi` / `RightHinderPianyi` | 10 / 15 | 绕锥循左边、右边时的偏移 |
| `Boom` | `BlockPianyi` / `BlockPianLine` | 16 / 55 | 黑块绕行偏移 / 上内角触发行 |
| `Bridge` | `BridgeEnable` / `BridgeSpeed` | `true` / 90 | 坡道识别开关 / 坡道速度 |
| `Prop` | `InPropCount` / `PreDangerSpeed` | 2 / 60 | 道具类别确认次数 / 危险车阶段速度 |
| `Prop` | `PreSpySpeed` / `OverSpySpeed` / `StopSpySpeed` | 45 / 45 / −1 | 超越前、超越后、逼停阶段的指令 |
| `Prop` | `OverSpyCount` / `StopSpyCount` | 300 / 360 | 超越后等待上限 / 逼停保持次数 |
| `Prop` | `SafetyRightPian` / `SafetyLeftPian` | 22 / 22 | 绕安全车时循右、左边的偏移 |
| `Prop` | `DangerRightPian` / `DangerLeftPian` | 10 / 10 | 危险车任务循右、左边的偏移 |

</details>

### 9.4 改了参数没反应，先查这几处

- **跑的是哪个入口？** [pthreadcap](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/pthreadcap.cpp#L266-L291) 读了 `InBoomWay` 和四个 `Safety/Danger` 偏移。[mainpro](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/mainpro.cpp#L281-L338) 没读这五项，沿用 `trvision.cpp` 的初值。`mainpro` 急停看 `dofhead < 3`、固定计数 15，`pthreadcap` 则看 `dofhead ≤ 1` 和 `Outblackcount`。
- **单图和实车用的是同一套参数吗？** [StaticTest](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/StaticTest.cpp#L145-L156) 虽然读了黄色参数，实际计算还写着 1.1 和 2。主程序的默认值是 1.8 和 2。
- **计数器先判断还是先加一？** [炸弹区入口](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/src/trvision.cpp#L1547-L1557) 先比较再递增，`InBoomCount = 3` 要到第 4 次命中才进入 `PreBoom`，中间漏检也没有清零。
- **换模型时类别编号还对吗？** 切换模型要同时核对入口里的模型路径、[NNA 配置](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/res_datav1/config/config_ppncnna.json)、[NMS 配置](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/res_datav1/config/config_ppncnms.json) 和标签表。`11classv4` 在编号 7 插入了 `prop`，后面的类别整体后移。直接换上去会让编号 10 超出 `detectTypeNum[10]` 的合法下标范围，还要改统计数组、边界检查和类别判断。

动手移植时，我建议先把相机位置固定好，确认红通道和二值图，再看丢线、角点、状态，最后调偏移和速度。一次只改一个地方，留一段能把问题重复跑出来的录制。这样下一次车跑得更好了，至少知道该夸哪一行代码。

<a name="end"></a>

## 10. 写在最后

翻代码时，在 [pthreadcap.cpp](https://github.com/SteveZhang5th/SDUWH19THSmartCar/blob/f60d3d9064c77e354ce848292d83e189a0317db6/pthreadcap.cpp#L329-L330) 里看到了这两行。

```cpp
cout << "即将发车！" << endl;
cout << "把山魂海韵的风，吹到哈尔滨！！！" << endl;
```

这两行大概是整个工程里最不怕换平台的代码了。

本科三年做智能车，最后和队友们一起拿到了全国一等奖。现在再看，有些函数确实可以拆一拆，有些变量也值得重新起个名字。不过，翻到那几段补线和换边的代码，我还是挺愿意多看两眼的。光看一张十字的照片，很难想到当时连少认一个角该怎么办，都单独写了好几十行。

谢谢山魂八队的队友们，谢谢一路上带我们做车的老师和实验室的伙伴们。能一起把车做出来，再送上国赛的赛道，是那三年里很开心的一件事。

现在做视觉导航，再回头看这份工程，最想带走的倒是那套回放。能把一个偶尔才出现的问题搬到桌上，想看第几遍就看第几遍，实在很省事。

如果你也在做智能车，希望这里有一两段代码，刚好能帮你解决手头那个弯。

还有，跑得最好的一圈，记得先把 `record` 文件夹改个名。

[回到目录](#contents)
