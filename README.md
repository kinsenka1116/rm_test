# 前哨站旋转状态估计

逐帧检测视频中的装甲板，通过 OpenCV PnP 求解三维位置，再用历史观测估计旋转中心、轴向、角度和角速度。关联到物理板号后，程序对该板到相机的距离单独滤波。

## 项目结构

```text
CMakeLists.txt         CMake 构建入口
include/outpost/       项目头文件
src/                   视频入口、拟合、滤波和 CSV 实现
src/pnp/               灯条检测、位姿解算和重投影
tests/                 距离滤波验证程序和旧 PnP 实验
input/                 示例视频和图像
output/                运行生成的 CSV
docs/                  题目和实验记录
```

## 依赖

- CMake 3.16 或更新版本。
- 支持 C++17 的编译器。
- 与编译器匹配的 OpenCV 4.x 或 5.x C++ 开发包。读取示例 AVI 需要可用的视频解码后端，例如 FFmpeg。

如果 CMake 找不到 OpenCV，将 `OpenCV_DIR` 设为包含 `OpenCVConfig.cmake` 的目录。Windows 上还需将 OpenCV 的 DLL 目录加入 `PATH`。

## 构建与运行

从包含 `CMakeLists.txt` 的项目根目录执行命令。程序从当前目录下的 `input/` 读取输入，并将结果写入 `output/`。

### Windows + MinGW

将示例中的安装路径换成本机路径。如果已经设置了 `OpenCV_DIR`，可直接使用现有设置。

```powershell
$env:OpenCV_DIR = 'C:\path\to\opencv\install'
$env:Path = "C:\path\to\mingw\bin;$env:OpenCV_DIR\x64\mingw\bin;$env:Path"
cmake -S . -B build -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release "-DOpenCV_DIR=$env:OpenCV_DIR"
cmake --build build --parallel
.\build\outpost.exe
.\build\filter_test.exe
```

### Windows + Visual Studio

在配置好 MSVC 版 OpenCV 后，用 Visual Studio 生成器构建。可执行文件位于 `build/Release/`。

```powershell
cmake -S . -B build "-DOpenCV_DIR=$env:OpenCV_DIR"
cmake --build build --config Release --parallel
.\build\Release\outpost.exe
.\build\Release\filter_test.exe
```

### Linux

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
./build/outpost
./build/filter_test
```

## 输入与输出

主程序 `outpost` 默认读取随项目提供的 `input/video.avi`。帧号从 0 开始，时间按帧号除以视频帧率计算。独立运行 `filter_test` 前需有 `output/` 目录，源码包中已包含该目录。

| 输出 | 内容 |
| --- | --- |
| `output/observations.csv` | 每帧的角点、PnP 有效标志、板号、三维位置和距离 |
| `output/states.csv` | 每帧的状态标志，以及有效状态的旋转中心、轴向、角度和角速度 |
| `output/filter_test.csv` | 独立滤波程序生成的 601 条参考距离、原始距离和滤波距离 |

构建还会生成 `pnp_z_rough_test` 和 `pnp_single_factor_sensitivity`。这两个旧实验分别读取 `input/test_2.png` 和 `input/test_3.png`，在检测到候选后会报出原有的投影函数参数错误。

## 验证

使用随包视频和 OpenCV 5.0.0 验证，主程序处理了 4,210 帧，其中 3,031 帧输出有效状态。独立滤波测试生成 601 条样本，测得阶跃响应延迟为 0.02 秒。

算法背景与早期实验见 [题目](docs/题目.md)、[实现记录](docs/implementation.md)和 [PnP 分析](docs/pnp-analysis.md)。
