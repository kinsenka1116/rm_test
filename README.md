# 前哨站旋转状态估计（outpost）

这是一个用 C++17 和 OpenCV 离线分析视频的项目。程序从灯条轮廓提取装甲板四角，用 PnP 估计板中心在相机坐标系中的位置，再根据多帧轨迹估计旋转中心、旋转轴、相位和角速度。确定物理板号后，程序分别平滑三块板到相机的距离。

**主程序读取 `input/video.avi`，生成 `output/observations.csv` 和 `output/states.csv`。** 两张表按帧号对应。当前 C++ 入口不生成预测视频。

## 目录

- [构建与运行](#构建与运行)
- [项目结构](#项目结构)
- [处理流程](#处理流程)
- [输出与验证](#输出与验证)
- [源码与函数索引](#源码与函数索引)
- [已知限制](#已知限制)

## 构建与运行

### 依赖

- CMake 3.16 或更高版本。
- 支持 C++17 的编译器和标准库，包括 `std::filesystem` 和浮点数版本的 `std::to_chars`。
- 与编译器和目标架构匹配的 OpenCV C++ 开发包，包含 `OpenCVConfig.cmake`。读取 AVI 还需要支持该视频编码的视频后端。

### Windows + MinGW

在包含 [CMakeLists.txt](CMakeLists.txt) 的项目根目录打开 PowerShell。确保 `cmake`、`g++`、`mingw32-make` 在 `PATH` 中。将示例中的两处路径分别换成 OpenCV 配置文件所在目录和 DLL 所在目录。

```powershell
$env:OpenCV_DIR = "C:\path\to\opencv\config"
$env:Path = "C:\path\to\opencv\bin;$env:Path"

cmake -S . -B build -G "MinGW Makefiles" -DCMAKE_BUILD_TYPE=Release "-DOpenCV_DIR=$env:OpenCV_DIR"
cmake --build build --parallel

# 先运行不依赖视频的距离滤波测试
New-Item -ItemType Directory -Force output | Out-Null
.\build\filter_test.exe

# 将视频放到 input/video.avi 后运行
.\build\outpost.exe
```

### Linux

以下示例使用单配置生成器，并假定 CMake 能找到 OpenCV。若配置失败，在第一条命令末尾加上 `-DOpenCV_DIR=/path/to/opencv/config`。

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
mkdir -p output
./build/filter_test
./build/outpost
```

**运行前注意**

- 所有相对路径都从当前工作目录解析。在 IDE 中也应把工作目录设为项目根目录。主程序没有视频路径命令行选项。
- 视频需要单独准备。主程序打开视频后会覆盖两份同名 CSV。滤波测试也会覆盖自己的结果文件。
- 若已有 `build/` 来自其他编译器或生成器，请换一个构建目录，并相应调整运行路径。
- 若看到 `Error: Could not open video.`，先检查工作目录、文件名和解码后端。此分支可能以退出码 0 结束，并留下上次运行的 CSV。

## 项目结构

| 路径 | 内容 |
| --- | --- |
| [CMakeLists.txt](CMakeLists.txt) | 定义静态库 `outpost_core` 和四个可执行目标。库向调用方传递 C++17、头文件路径和 OpenCV 链接依赖。 |
| [include/](include/) | 公共接口、数据类型和常量。PnP 接口位于 `include/pnp/`。 |
| [src/](src/) | 视频入口、旋转拟合、距离滤波、图片读取、CSV 写入和通用计算。 |
| [src/pnp/](src/pnp/) | 灯条检测、角点配对、位姿求解、重投影和旧版输出。 |
| [tests/](tests/) | 一个滤波测试程序和两个旧版 PnP 实验程序。 |
| `input/`、`output/` | 本地输入与当前程序的结果。旧版接口另用 `outputs/`。 |
| [docs/](docs/) | [题目要求](docs/题目.md)和 [PnP 实验记录](docs/pnp-analysis.md)。 |

## 处理流程

1. **读取视频。** 帧号从 0 开始，时间为 `frame_id / fps`。读不到有效帧率时使用 119.997728 FPS。
2. **提取观测。** 将帧缩放到 1280 × 1024，提取红色、橙色灯条并配对。对所有候选求位姿并重投影，只检查和记录第一个候选。
3. **积累轨迹。** 相邻有效观测的三维距离达到三倍板宽时，程序判定发生换板。换板前检查三组缓存，每组至少 20 个点且总点数除以帧率至少为 0.5 秒，才尝试拟合。
4. **估计旋转状态。** 用三组轨迹拟合圆和公共轴，按轴向位置给板编号。拟合相位随时间的变化，比较两种板序与历史观测的偏差。
5. **关联与输出。** 模型有效时，选取预测位置最接近当前观测的板，更新该板的距离滤波器。每个读出的帧在两张 CSV 中各占一行，包括没有有效观测的帧。

[constants.hpp](include/constants.hpp) 集中定义处理分辨率、相机内参 `K`、畸变系数 `D`、板宽高 `w/h`、旋转半径 `R`、轴向间距 `interval` 和四个物方角点。像素坐标对应缩放后的图像，三维坐标的单位为米。

## 输出与验证

### 视频结果

列名和顺序见 [output.hpp](include/output.hpp)。两表均使用带 BOM 的 UTF-8。空单元格表示这一帧未写入该值，读取时应保留为空。

| 文件 | 关键字段 | 含义 |
| --- | --- | --- |
| 两表共有 | `frame_id`、`time_s` | 帧号和视频时间，单位为秒。 |
| `observations.csv` | `candidate_id`、`corner0…3`、`center_u_px`、`center_v_px` | 候选编号固定为 0。每个角点有 `_u_px`、`_v_px` 两列，依次为左上、右上、右下、左下。中心取四角平均。 |
| 同上 | `pnp_valid`、`reason`、`reprojection_error_px` | 位姿是否通过检查、失败原因和平均重投影误差。 |
| 同上 | `plate_id`、`tvec_x_m`、`tvec_y_m`、`tvec_z_m` | 物理板号和板中心在相机坐标系中的位置。未关联时板号为 `unknown`。 |
| 同上 | `distance_raw_m`、`distance_filtered_m` | 原始距离是平移向量的长度。滤波距离只有在关联成功且滤波器返回值时才填写。 |
| 同上 | `used_for_state`、`used_for_distance_filter` | 当前实现只要 PnP 有效就把两列置为 1。判断是否实际滤波，应检查 `distance_filtered_m`。 |
| `states.csv` | `state_status`、`segment_id`、`primary_plate_id` | 当前状态、跟踪段编号和当前板号。段编号的限制见文末。 |
| 同上 | `rotation_center_*_m`、`axis_*` | 旋转中心和旋转轴单位向量，各有 x、y、z 三个分量。 |
| 同上 | `theta_rad`、`omega_rad_s` | 中间板的相位，范围为 `[-π, π)`，以及公共角速度，单位为 rad/s。 |

| `state_status` | 如何理解 |
| --- | --- |
| `no_observation` | 未找到候选，或第一个候选的位姿无效。查看观测表的 `reason`。 |
| `initializing` | 已有有效位置，旋转模型还在积累数据。 |
| `association_uncertain` | 本次模型更新失败或无法确定板号。 |
| `valid` | 模型可用且板号已确定，可读取旋转状态。 |

检查结果时，先确认两表的数据行数相同、帧号对应，再筛选 `valid` 行查看旋转状态。只检查单帧位置时，可直接筛选观测表中的 `pnp_valid = 1`。

### 测试与实验

CMake 将以下程序构建为独立可执行文件，未注册 CTest 测试。

| 目标 | 输入 | 结果 |
| --- | --- | --- |
| `filter_test` | 程序生成的 601 个样本 | 写出 `output/filter_test.csv`，打印七项指标。程序不自动判定指标是否达标。 |
| `pnp_z_rough_test` | `input/test_2.png` | 有候选时打印深度对比，随后抛出异常。 |
| `pnp_single_factor_sensitivity` | `input/test_3.png` | 有候选时求位姿，随后抛出异常，未完成单因素分析。 |

滤波测试表包含 `n`、`time_s`、`reference_m`、`observed_m` 和 `filtered_m`。分别比较两段稳定区间的滤波前后平均绝对误差、第 150 号样本的异常点误差，以及第 200 号样本发生阶跃后的响应延迟。

## 源码与函数索引

点击文件名可跳转到函数说明，点击各节标题可打开源码。表中保留源码拼写，重载函数分别列出。标为“内部”的函数仅在所属源文件中使用。

| 源文件 | 职责 |
| --- | --- |
| [`src/main.cpp`](#srcmaincpp) | 主程序入口，管理跨帧状态并把每帧拆成一条观测和一条状态。 |
| [`src/fitting.cpp`](#srcfittingcpp) | 在 `fitting` 命名空间中实现三组轨迹的几何拟合、角速度估计、板序选择和板号关联。 |
| [`src/filter.cpp`](#srcfiltercpp) | 实现带突变确认的距离滤波器，并生成可复现的合成数据测试。 |
| [`src/input.cpp`](#srcinputcpp) | 为图片实验提供两种读取接口。 |
| [`src/output.cpp`](#srcoutputcpp) | 在 `output` 命名空间中实现 CSV 文件创建、字段转义、数值格式化和按行写入。 |
| [`src/tools.cpp`](#srctoolscpp) | 提供轨迹连续性判断、拟合时机判断、角度归一化和单点投影，位于 `tools` 命名空间。 |
| [`src/pnp/find_aim.cpp`](#srcpnpfind_aimcpp) | 从 BGR 图像提取灯条，将满足几何条件的灯条对变成四角候选。 |
| [`src/pnp/image_process.cpp`](#srcpnpimage_processcpp) | 组织单帧检测与位姿检查。 |
| [`src/pnp/solve_pnp.cpp`](#srcpnpsolve_pnpcpp) | 用物方四角与图像四角的对应关系求板相对于相机的位姿。 |
| [`src/pnp/project_points.cpp`](#srcpnpproject_pointscpp) | 把三维点投回图像，用于与检测角点逐一比较。 |
| [`src/pnp/tools.cpp`](#srcpnptoolscpp) | 实现当前单帧流程的位姿有效性检查，返回可区分失败原因的状态码。 |
| [`src/pnp/output.cpp`](#srcpnpoutputcpp) | 保留 `PnP::legacy` 命名空间下的图片和逐候选 CSV 输出，目录为 `outputs/`。 |
| [`tests/filter_test.cpp`](#testsfilter_testcpp) | 距离滤波测试的独立入口，无需外部图片或视频。 |
| [`tests/pnp/z_rough_test.cpp`](#testspnpz_rough_testcpp) | 旧版单图实验，比较由图像板宽估计的深度与 PnP 的 z 分量。 |
| [`tests/pnp/single_factor_sensitivity.cpp`](#testspnpsingle_factor_sensitivitycpp) | 旧版单因素敏感性实验入口，当前实现只完成检测和位姿求解。 |

### [`src/main.cpp`](src/main.cpp)

主程序入口，管理跨帧状态并把每帧拆成一条观测和一条状态。除 `main()` 外均为内部函数。

| 函数 | 作用与结果 |
| --- | --- |
| `main()` | 以固定路径调用视频处理函数。捕获标准异常，向标准错误输出原因并返回 1。 |
| `video_process(video_path)` | 打开视频、确定帧率、重置跟踪和各板滤波器，创建两份 CSV。循环读帧并写入结果，正常或异常退出时释放视频和窗口资源。 |
| `frame_process(frame_id, time_s, frame)` | 提取候选并检查位姿。失败时记录原因，连续失去有效观测超过 0.5 秒时重置跟踪。成功时更新模型、关联板号并按板滤波，返回观测行和状态行。 |
| `update_model(time_s, coordinate)` | 比较本次和上次板中心。换板时先检查旧数据是否足够拟合，再轮换缓存。成功后追加观测并保存最近位置。返回 `true` 也可能表示模型仍在初始化。 |
| `fill_valid_state(state, plate_id)` | 读取当前行的时间，计算中间板相位，把板号、段编号、角速度、圆心和轴向写回状态行。 |
| `reset_tracking()` | 重建拟合模型，清除最近板中心和连续无效帧计数。保留段编号和各板滤波器。 |
| `fitting_failed(error)` | 打印拟合异常，调用 `reset_tracking()`，返回 `false`，让当前帧标记为关联不确定。 |

### [`src/fitting.cpp`](src/fitting.cpp)

在 `fitting` 命名空间中实现三组轨迹的几何拟合、角速度估计、板序选择和板号关联。

| 函数 | 作用与结果 |
| --- | --- |
| `finite_vector(vector)` | 内部检查。仅当三维向量的每个分量都是有限数时返回 `true`。 |
| `least_squares(design, rhs)` | 内部最小二乘求解器。对设计矩阵做奇异值分解（SVD），忽略过小的奇异值，返回拟合系数。 |
| `model::add_data(time_s, coordinate)` | 将时间和位置分别追加到当前缓存的 `data_time` 和 `data`，保持同一下标对应同一次观测。 |
| `model::swap_aim()` | 将缓存指针在 0、1、2 之间循环移动，清空即将复用的那组位置和时间。 |
| `model::fit_circle_fixed_radius(points, R)` | 给定半径和至少三个非共线三维点，先估计圆平面，再从两个初始方向迭代调整圆平面和各点相位。返回误差较小的收敛解，包含圆心、半径和单位法向量。无效输入或未收敛会抛出异常。 |
| `model::fit_parallel_direction(vectors)` | 将各方向归一化，从方向矩阵的乘积中取主特征向量，再按多数输入的朝向确定正负号，返回公共单位方向。 |
| `model::find_middle_point(a, b, c)` | 分别比较每个点与另两点中点的距离，返回误差最小的点下标。当前 `start()` 用轴向排序分板，未调用此函数。 |
| `model::fit_line(x, y)` | 按时间 x 排序，将跨越 ±π 的角度 y 展开为连续相位，再做一次最小二乘拟合，返回斜率和截距。 |
| `model::update_e0_e90()` | 把 x 轴方向投影到垂直于旋转轴 `a` 的平面，投影过短时改用 z 轴。归一化得到 `e0`，再用 `a` × `e0` 得到 `e90`。 |
| `model::Get_theta_mid(t)` | 计算中间板在时刻 `t` 的相位，将 `omega` × `t` + `theta0` 归一化到 [-π, π)。 |
| `model::Predict_position(plate, t)` | 根据板号、轴向高度和相位差求该板在时刻 `t` 的三维中心。接受 `middle`、`plus`、`minus`，其他名称会抛出异常。 |
| `model::chose_model()` | 分别计算两种板序对历史位置的均方根误差（RMSE）。只有较小误差比另一种至少低 10% 时才接受对应板序，否则将 `status` 设为 `false`。 |
| `model::get_omega_theta0(plate)` | 选取 `mid`、`plus` 或 `minus` 的轨迹，按对应圆的前侧深度缩放观测，再由投影估计角度。调用 `fit_line()` 返回该板的角速度和初相位。 |
| `model::start()` | 拟合三个圆，计算公共中心和轴向，按轴向高度分配板号并更新平面基向量。用中间板截距作初相位，取三板斜率的平均值作角速度，再选择板序。 |
| `model::Get_plate_id(time_s, coordinate, rvec, tvec)` | 比较观测点与三块板预测中心的距离，返回最近的 `mid`、`plus` 或 `minus`。末两个参数目前未参与计算。模型无效时返回源码中的 `unknow`，主程序统一映射为 `unknown`。 |

### [`src/filter.cpp`](src/filter.cpp)

实现带突变确认的距离滤波器，并生成可复现的合成数据测试。

| 函数 | 作用与结果 |
| --- | --- |
| `RobustDistanceFilter::RobustDistanceFilter(…)` | 保存平滑系数、突变阈值、确认次数、确认容差和最大时间间隔，然后初始化状态。默认值依次为 0.1、0.12 米、3 次、0.08 米、0.5 秒。 |
| `RobustDistanceFilter::reset()` | 清除滤波结果、上次有效采样时间和待确认的突变记录。 |
| `RobustDistanceFilter::clear_pending()` | 私有函数。只清除待确认值和计数，保留当前滤波结果。 |
| `RobustDistanceFilter::update(time_s, observed_m)` | 缺测、非有限值或非正距离返回空值。首次采样或间隔过长时直接采用新值。小变化做指数平滑，大变化先保留旧值，连续确认后采用最新观测。 |
| `run_filter_test(output_csv, alpha)` | 按 100 Hz 生成带周期噪声、单点异常和阶跃的序列，逐点滤波并写表。打印并返回四项稳定段误差、两项异常点误差和一项阶跃延迟。 |

### [`src/input.cpp`](src/input.cpp)

为图片实验提供两种读取接口。主程序的视频由 OpenCV `VideoCapture` 单独读取。

| 函数 | 作用与结果 |
| --- | --- |
| `Input_image(image_path)` | 调用 `cv::imread()` 读取图片，返回 `cv::Mat`。图片无法读取时通常返回空矩阵。 |
| `Input_image(argc, argv)` | 解析 `--image_path`、`-h` 和 `--help`，默认读取 `./input/img.png`。帮助选项打印用法后退出，非法参数抛出异常，正常时调用路径重载。 |

### [`src/output.cpp`](src/output.cpp)

在 `output` 命名空间中实现 CSV 文件创建、字段转义、数值格式化和按行写入。

| 函数 | 作用与结果 |
| --- | --- |
| `number(value)` | 把浮点数转换为字符串。按数量级选用普通或科学计数法，普通格式的整数值保留 .0，单独处理 NaN。 |
| `CsvWriter::CsvWriter(path, with_bom, append, fields)` | 按覆盖或追加模式打开文件，保存列顺序，按需写入 BOM 和表头。打开失败会抛出异常。 |
| `CsvWriter::write_bom()` | 私有函数。需要编码标记时写入一次 UTF-8 BOM，避免在已有内容中重复插入。 |
| `CsvWriter::write_field(value)` | 私有函数。字段含逗号、双引号或换行时加引号，字段内部的双引号写成两个。 |
| `CsvWriter::write_cell(value)` | 私有函数。根据单元格中的整数、浮点数或字符串类型选择写法。 |
| `CsvWriter::writerow(std::initializer_list<Cell>)` | 按传入顺序写一行，适合列顺序固定的测试数据和旧版记录。 |
| `CsvWriter::writerow(const Row&)` | 按表头顺序查找字段并写一行。缺少的键留空，表头以外的键忽略。 |
| `CsvWriter::close()` | 关闭文件流，结束写入。 |
| `open_csv(filename, fields)` | 在 `output/` 下创建父目录，以覆盖模式打开带 BOM 和指定表头的 CSV，返回写入器。 |
| `Create_csv_observations()` | 用观测表头初始化 `output/data.csv`。主程序使用 `open_csv()` 创建自己的两份文件。 |

### [`src/tools.cpp`](src/tools.cpp)

提供轨迹连续性判断、拟合时机判断、角度归一化和单点投影，位于 `tools` 命名空间。

| 函数 | 作用与结果 |
| --- | --- |
| `Same_aim(point_a, point_b)` | 比较两点的三维欧氏距离与三倍板宽，严格小于阈值时视为同一块板。 |
| `check_fitting(data, fps)` | 检查三组点数和总样本数对应的时长，返回是否允许拟合。时长由点数除以帧率估计。 |
| `normalize_angle(angle)` | 对弧度值按 2π 取模，返回 [-π, π) 内的等价角度。 |
| `projectPoints(coordinate, rvec, tvec)` | 把单个三维点交给 `PnP::project_points()`，取出并返回一个浮点像素坐标。 |

### [`src/pnp/find_aim.cpp`](src/pnp/find_aim.cpp)

从 BGR 图像提取灯条，将满足几何条件的灯条对变成四角候选。函数均在 PnP 命名空间中。

| 函数 | 作用与结果 |
| --- | --- |
| `Creat_mask_by_inRange(hsv, color)` | 对 HSV 图像按 `orange`、`blue` 或 `red` 做颜色阈值分割。红色合并两段色相范围，返回二值掩码，未知颜色抛出异常。 |
| `Blur_img(img, way, kernel_size)` | 按名称选择高斯、中值、双边或均值滤波。默认使用 3 × 3 高斯核，`None` 直接返回输入。 |
| `Close_img(img, kernel_size)` | 使用方形核执行闭运算，填补小孔或连接相邻区域。 |
| `Open_img(img, kernel_size)` | 使用方形核执行开运算，去除较小的孤立区域。当前默认检测流程未调用它。 |
| `Get_mask(img)` | 先平滑 BGR 图像并转换为 HSV，再合并红色和橙色掩码，最后用 5 × 5 核做闭运算。 |
| `check_light(rect)` | 将旋转矩形的长边视为高度，剔除面积过小或长宽比过低的轮廓。 |
| `find_light(mask)` | 提取外轮廓，为每个轮廓计算最小面积旋转矩形，返回通过 `check_light()` 的灯条列表。 |
| `get_angle(rect)` | 根据矩形哪条边更长修正 OpenCV 给出的角度，返回长轴方向，范围为 [0°, 180°)。 |
| `check_match(light1, light2)` | 比较两根灯条的方向差、高度差、垂直偏移和水平间距，判定能否配对。 |
| `sort_points(points)` | 先按 y 区分上下，再按 x 区分左右。单根灯条的返回顺序为左上、左下、右上、右下。 |
| `Get_aim(light1, light2)` | 按中心 x 区分左右灯条，从两根灯条的外侧取角点。整块板的返回顺序为左上、右上、右下、左下。 |
| `Match_light(lights)` | 遍历不重复的灯条对，对通过配对检查的组合提取角点，返回候选列表。 |
| `Dispose_image_inRange(img)` | 串联 `Get_mask()`、`find_light()` 和 `Match_light()`，从图像直接得到候选列表。 |

### [`src/pnp/image_process.cpp`](src/pnp/image_process.cpp)

组织单帧检测与位姿检查。主程序分别调用 `find_candidates()` 和 `solve_candidates()`，以便保留位姿无效时的角点。

| 函数 | 作用与结果 |
| --- | --- |
| `mean_corners(corners)` | 分别对四角的横、纵坐标取平均，返回浮点图像中心。 |
| `find_candidates(img)` | 把输入缩放到配置分辨率，再调用 `Dispose_image_inRange()` 提取候选。 |
| `solve_candidates(candidates)` | 批量求位姿和投影后只检查下标 0。成功返回包含角点、中心、平移、旋转和误差的 `SolvedCandidate`，失败返回整数状态码。 |
| `image_process(img)` | 单图便捷入口。先查找候选，再求解，返回与 `solve_candidates()` 相同的结果类型。 |
| `video_process(video_path)` | PnP 命名空间的旧视频入口。尝试打开 AVI 写入器并创建旧版 CSV，读到首帧后主动抛出接口不兼容异常。主程序使用 `src/main.cpp` 中的同名函数。 |

### [`src/pnp/solve_pnp.cpp`](src/pnp/solve_pnp.cpp)

用物方四角与图像四角的对应关系求板相对于相机的位姿。

| 函数 | 作用与结果 |
| --- | --- |
| `solve_pnp(aim_points)` | 把像素角点转为双精度，连同物方角点、内参和畸变系数调用 `cv::solvePnP()`。返回 `Pose`，包含成功标志 `ret`、旋转向量 `rvec` 和平移向量 `tvec`。 |
| `PnP_img(candidates)` | 逐个调用 `solve_pnp()`，按候选原顺序返回位姿列表，保留失败项。 |

### [`src/pnp/project_points.cpp`](src/pnp/project_points.cpp)

把三维点投回图像，用于与检测角点逐一比较。

| 函数 | 作用与结果 |
| --- | --- |
| `truncate_pixel(value)` | 内部函数。将浮点像素向零截断为整数，超出整数范围或非有限值返回 `int` 的最小值。 |
| `project_points(objectPoints, rvec, tvec)` | 使用配置的内参和畸变系数调用 `cv::projectPoints()`，返回一组双精度像素坐标。 |
| `project_points_img(poses)` | 对每个有效位姿重投影板的四角并转为整数。失败位姿在对应位置保留 `std::nullopt`，保证下标对齐。 |

### [`src/pnp/tools.cpp`](src/pnp/tools.cpp)

实现当前单帧流程的位姿有效性检查，返回可区分失败原因的状态码。

| 函数 | 作用与结果 |
| --- | --- |
| `check_PnP(aim_points, imagePoints, tvec_z)` | 用实际板宽和板在图像中的像素宽度粗估深度。依次检查平均重投影误差、深度正负和相对差异。通过返回 0，三种失败依次返回 2、3、4。 |

### [`src/pnp/output.cpp`](src/pnp/output.cpp)

保留 `PnP::legacy` 命名空间下的图片和逐候选 CSV 输出，目录为 `outputs/`。

| 函数 | 作用与结果 |
| --- | --- |
| `Out_image(img, filename)` | 创建 `outputs/` 目录，将图片写为指定文件名加 `.png`。 |
| `Create_csv()` | 覆盖 `outputs/data.csv`，写入旧版检测、位姿、距离和误差列的表头。需要父目录已存在。 |
| `Find_None_Aim(frame_id, time_s)` | 无候选时向旧表追加仅含帧号、时间和 `False` 的短行。 |
| `check_PnP(ret, aim_points, imagePoints, tvec_z)` | 结合求解标志、重投影误差、深度及粗估差异返回布尔值。与当前版返回整数状态码的函数不同。 |
| `output_frame_csv(frame_id, time_s, poses, candidates, projections)` | 逐候选追加记录。通过检查就写位置、距离、旋转向量和误差，失败时只写编号与状态标记。 |

### [`tests/filter_test.cpp`](tests/filter_test.cpp)

距离滤波测试的独立入口，无需外部图片或视频。

| 函数 | 作用与结果 |
| --- | --- |
| `main()` | 以平滑系数 0.1 调用 `run_filter_test()`，写出 `filter_test.csv`。发生标准异常时打印错误并返回 1。 |

### [`tests/pnp/z_rough_test.cpp`](tests/pnp/z_rough_test.cpp)

旧版单图实验，比较由图像板宽估计的深度与 PnP 的 z 分量。

| 函数 | 作用与结果 |
| --- | --- |
| `image_process(frame_id, time_s, img, filename)` | 内部函数。无候选时追加旧版空检测记录。有候选时打印文件名、像素宽度、粗估深度、PnP 深度和相对偏差百分比，然后主动抛出异常。 |
| `main()` | 读取 `input/test_2.png` 并调用本文件的实验函数。正常返回后调用 `cv::waitKey(0)`，异常时打印原因并返回 1。 |

### [`tests/pnp/single_factor_sensitivity.cpp`](tests/pnp/single_factor_sensitivity.cpp)

旧版单因素敏感性实验入口，当前实现只完成检测和位姿求解。

| 函数 | 作用与结果 |
| --- | --- |
| `image_process(frame_id, time_s, img)` | 内部函数。无候选时追加旧版空检测记录。有候选时调用 `PnP_img()`，随后主动抛出异常，未生成参数扰动结果。 |
| `main()` | 读取 `input/test_3.png` 并调用本文件的实验函数。正常返回后调用 `cv::waitKey(0)`，异常时打印原因并返回 1。 |

### 头文件中的补充接口

- [`tools::Get_reprojection_error()`](include/tools.hpp) 是直接定义在头文件中的模板。[PnP 接口](include/pnp/tools.hpp)通过 `using` 引入它。函数计算对应角点之间像素距离的算术平均值，投影缺失时返回空值。
- [`PnP::Input_image`](include/pnp/input.hpp) 引入全局图片读取函数，两个重载的实现都在 [src/input.cpp](src/input.cpp)。

## 已知限制

- **多候选帧。** 第一个候选未通过检查时，主程序不会尝试用后续候选补位。观测表中的 `candidate_id = 0` 也可能出现在无候选的帧。
- **段编号。** `segment_id` 初始为 −1。当前调用顺序先在 `update_model()` 设置 `last_center`，再在 `fill_valid_state()` 中检查它是否为空，因此有效帧的段编号仍为 −1，不能用于区分重新初始化前后的轨迹。
- **重复拟合。** `start()` 每次追加三个圆，但计算中心和旋转轴时始终使用 `aims[0..2]`。同一跟踪段内，后续拟合会更新相位和角速度，几何参数沿用最初三个圆。
- **旧版实验。** 两个 PnP 实验需要单独准备图片。无候选分支依赖已有的 `outputs/` 目录，有候选分支会主动报错。它们不参与 `outpost` 的视频处理。
