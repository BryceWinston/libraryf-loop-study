# 复核相对转角与断流恢复

在本目录运行 `python3 -B verify.py` 可校验发布文件并复算摘要，要求 Python 3.10 或以上，无需联网或安装 ROS。下文说明怎样用原始录制重新建图，比较 M244 与 M260。复算摘要与重新执行程序是两件事。

## 1. 准备工作

- 领取原始录制的入口见[上游项目](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/tree/9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf)。M20 户外包和两份删减清单见[厂方的实机测试反馈](https://developer.deeprobotics.cn/community/t/3-libraryf-pr-6/381/2)及其[数据工具目录](https://drive.google.com/drive/folders/1VJfzw4fBwy1AxBRRZuZHpM9jYuW4CPUp?usp=drive_link)。按厂方清单校验下载内容。保持每个原始 DB3 与 metadata.yaml 在同一目录，文件大小、话题数与 SHA-256 见 [inputs.json](inputs.json)。
- 下文在空工作目录中操作。数据目录 `BAGS` 内有 `library/libraryf_0.db3`、`field/field_0.db3`、`office/lidar_data_bag_0.db3`。户外工具目录 `FIELDKIT` 内有 `masks/2.txt`、`masks/6.txt` 和 `loopback.xml`。不需要修改数据库。每次试验保留独立的输出目录，避免覆盖。
- 按上游说明准备编译依赖，统计还需要 NumPy。桌面使用 Ubuntu 22.04、ROS 2 Humble、GCC 11.4 和 PCL 1.12。AArch64 仿真使用 Ubuntu 20.04 目标库、ROS 2 Foxy、GCC 9.3 交叉编译及 QEMU 8.2.2 用户态程序。具体组件见[原环境清单](https://github.com/BryceWinston/libraryf-loop-study/blob/166d26e2f4dbfa3a369531f59f34b1f1a13e5cc7/arm-replay/data/environment.json)。仿真中没有机器人，仿真用时不能用来估算机载帧率。
- 使用离线、隔离的测试环境，不连接机器人、运动控制器或真实传感器。以下给出原生构建步骤。原生 Foxy 环境将 `DISTRO` 改成 `foxy`，不要在同一终端混用两种 ROS。请保留每次的实际构建参数和库指纹。不同处理器、编译器和运行时的结果可能有所不同。

## 2. 从上游建立两个独立目录

在本目录打开 Bash，先改下方数据目录与逻辑 CPU 编号。使用绝对路径。只复算不依赖真机。

```bash
set -eo pipefail
export KIT="$PWD"
export RUN="$(mktemp -d)"
export BAGS=/absolute/path/to/recordings
export FIELDKIT=/absolute/path/to/field/kit
export DISTRO=humble
export CPU=0
export PLAYER=1
export BASE=9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf
export PRIOR=166d26e2f4dbfa3a369531f59f34b1f1a13e5cc7
export OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1 OPENBLAS_NUM_THREADS=1 OMP_WAIT_POLICY=PASSIVE
export OUT="$RUN/results"
mkdir -p "$OUT"
git clone https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics.git "$RUN/stock"
git -C "$RUN/stock" switch --detach "$BASE"
git clone --single-branch --branch arm-replay-m244 https://github.com/BryceWinston/libraryf-loop-study.git "$RUN/public"
git -C "$RUN/public" switch --detach "$PRIOR"
export OLD="$RUN/public/arm-replay"
for name in M244 M260
do
    git -C "$RUN/stock" worktree add --detach "$RUN/$name" "$BASE"
    patchdir="$KIT"
    if [ "$name" = M244 ]; then patchdir="$OLD"; fi
    git -C "$RUN/$name" -c core.autocrlf=false apply --check "$patchdir/mapping.patch"
    git -C "$RUN/$name" -c core.autocrlf=false apply "$patchdir/mapping.patch"
    (cd "$RUN/$name" && sha256sum -c "$patchdir/files.sha256")
done
```

以上示例已使用完整补丁。以下三行分别是独立的起点，选其中一种即可。

|当前源码|单独应用|
|---|---|
|上游 9eb9f93|[mapping.patch](mapping.patch)|
|wjq0825 的 [PR 10](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/pull/10) 固定版本 30852f0|[our-layer.patch](our-layer.patch)|
|M244 已应用的目录|[from-M244.patch](from-M244.patch)|

三种方式应用后都可用 [files.sha256](files.sha256) 校验。修改了内部 IMU 数据结构，请重新编译所有相关目标，避免把先前版本的可执行程序与新动态库混用。

## 3. 编译与输入检查

为了逐条比较中断窗口，以下步骤额外编译一个独立读包程序。它只在把消息交给建图程序之前筛选输入。M244 使用旧读包接口。M260 使用与原生程序相同的可选姿态读取方法。不做中断试验时可跳过复制文件、修改应用列表和运行该程序的步骤。

```bash
for name in M244 M260
do
    (
        cd "$RUN/$name"
        reader="$KIT/tools/window_replay.cc"
        if [ "$name" = M244 ]; then reader="$KIT/tools/legacy_window_replay.cc"; fi
        cp "$reader" src/app/window_replay.cc
        sed -i 's/^foreach(app run_slam_offline /foreach(app window_replay run_slam_offline /' src/app/CMakeLists.txt
        grep 'foreach(app window_replay ' src/app/CMakeLists.txt
        source "/opt/ros/$DISTRO/setup.bash"
        CMAKE_BUILD_PARALLEL_LEVEL=1 bash scripts/build.sh
    )
done
g++ -std=c++17 -O2 "$KIT/tools/pcd_points.cc" $(pkg-config --cflags --libs pcl_io) -o "$RUN/pcd_points"
```

原生示例保留上游图形界面目标，本次本地测试剔除了独立的 RViz 显示程序。桌面建图库用 Release 和实际的 `-O2`，AArch64 修改的单元使用 `-O2 -DNDEBUG`。交叉编译版使用 Foxy 接口定义、模板与目标系统库。IMU 布局或头文件变化时，核查全部 65 个目标文件的依赖，重新编译受影响的 12 个，之后单独编译本轮算法更改的单元。另对照了动态库实际加载位置。桌面链接时存在 OpenCV 引入不同 TBB 版本的提示，建议在目标系统重新检查加载结果。

可选择先运行以下测试。第一段在独立小程序中使用与主程序相同的时间段处理逻辑和速度历史，第二段核对原始消息中的姿态与陀螺仪增量。传感器诊断仅用作一致性分析，输出不会被读回建图程序。

```bash
(
    src="$RUN/M260"
    g++ -std=c++17 -O1 -I/usr/include/eigen3 -I"$src/src" -I"$src/thirdparty" \
        "$KIT/tests/intervals.cc" "$src/src/core/lio/resume_scan.cc" -o "$RUN/test_intervals"
    "$RUN/test_intervals"
)
(
    source "/opt/ros/$DISTRO/setup.bash"
    python3 -B "$KIT/tools/sensor_diagnostic.py" field "$BAGS/field/field_0.db3"
)
```

## 4. 正式程序建图、保存和对应地图上的定位

本例对 M20 使用原厂 `m20_pro.yaml`。关闭界面、二维栅格与 TF 发布，设 `skip_lidar_num=2`，原雷达和惯性参数不变。M244 已在少数匹配不足的区间内允许提前校正，M260 保留此行为。使用同样的设置才可对照。

```bash
run_recording() (
    name="$1"
    scene="$2"
    cd "$RUN/$name"
    source scripts/setup.bash
    prefix="$PWD/install/lightning/lib"
    export LD_LIBRARY_PATH="$prefix:$LD_LIBRARY_PATH"
    taskset -c "$CPU" python3 -B "$KIT/tools/test_bag.py" \
        --scene "$scene" --skip 2 --preset config/m20_pro.yaml --bin "$prefix/lightning" \
        --library "$prefix/liblightning.libs.so" --manifest "$KIT/inputs.json" \
        --bags "$BAGS" --points "$RUN/pcd_points" --out "$OUT/$name-$scene" --localize
)
for scene in library field office
do
    run_recording M244 "$scene"
    run_recording M260 "$scene"
done
sha256sum "$OUT/"M*-library/maps/global.pcd "$OUT/"M*-library/maps/places.bin
```

分别看 `test.json` 中两类消息的输入与处理数、地图和地点索引摘要、保存后重载定位的尝试数和有效数。相同输入在同一平台有相同地图时，可以追溯至[上次复测的测量方法](https://github.com/BryceWinston/libraryf-loop-study/blob/166d26e2f4dbfa3a369531f59f34b1f1a13e5cc7/arm-replay/REPRODUCE.md)的第 3、4 节。若产物不同，请保留实际地图，重新在单独目录应用测量补丁，核对两份产物再计算指标。不要替换任何点或按已知墙角强制改图。

## 5. 两套厂方时序及额外时段

从原厂 `masks/2.txt` 和 `masks/6.txt` 读取被省略消息的 ID 和通道。固定录制的前 10 秒和末 6 秒，在中间按各通道自身的序号循环平移。保持每一类消息删减数量，遇到边界时原本的一段可能分成两段。为每一组分别启动新进程。中断清单与原先故障的时间分布有关，不能复原当时实机实际丢失的每一条消息。

|输出|含义|
|---|---|
|Clean|完整输入，保留为每一个版本自己的参考|
|P2r0、P6r0|原始清单，核对消息 ID 与通道逐项相同|
|P2r1 至 P2r9、P6r1 至 P6r9|每次移动中段的十分之一周期，18 组用于回归|
|B2r1、B2r3 至 B2r11，B6 同理|依次移动十二分之一、十二分之三等奇数份，共 12 组，程序固定之后才检验|

```bash
for suite in shift offset
do
    python3 -B "$KIT/tools/make_intervals.py" "$BAGS/field/field_0.db3" "$FIELDKIT/masks" \
        "$RUN/$suite" --suite "$suite"
done
run_windows() (
    name="$1"
    suite="$2"
    shift 2
    cd "$RUN/$name"
    source scripts/setup.bash
    prefix="$PWD/install/lightning/lib"
    taskset -c "$CPU" python3 -B "$KIT/tools/repeat_cases.py" "$RUN/$suite/schedules.json" \
        "$BAGS/field/field_0.db3" "$prefix" config/m20_pro.yaml "$OUT/$name-$suite" "$@"
)
for suite in shift offset
do
    run_windows M244 "$suite"
    run_windows M260 "$suite"
done
```

只检查个别时段时，可在首次运行的 `run_windows M260 shift` 后追加名称，例如 `P6r0 P6r2 P6r6`。完整输入会自动先跑。比较两份 `summary.json`，先核对相同的清单、原始包和输入计数，再看全程差异、末时刻差异和三维首尾距离。不要同时启动多个读包程序。若 SQLite 在读入前报告文件占用且接收计数为零，先保留失败日志，等待占用者完成，再在新的输出目录复测。

若要单独验证朝向不可用时的处理，可在另一份已应用 M260 的工程里改用 `legacy_window_replay.cc` 作为读包工具再编译。这样不传递可选姿态，但不改角速度、加速度及时间戳。此项必须单独记录。

## 6. 单核原速回放

仅在与外部隔离、只开启本机环回接口的测试环境运行，不向真实机器人或外部 ROS 域发布。应用与播放器各用一个不同的逻辑核，采用厂方提供的 `loopback.xml`。原速回放的读盘和发布时延会受主机负载影响，不应把桌面速度换算成机载性能。

```bash
stream_case() (
    scene="$1"
    tag="$2"
    mode="$3"
    cd "$RUN/M260"
    source scripts/setup.bash
    prefix="$PWD/install/lightning/lib"
    export LD_LIBRARY_PATH="$prefix:$LD_LIBRARY_PATH"
    export FASTRTPS_DEFAULT_PROFILES_FILE="$FIELDKIT/loopback.xml"
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    mkdir -p "$OUT/streams"
    python3 -B "$KIT/tools/paced_buffered.py" --scene "$scene" --release M260clean \
        --tag "$tag" --skip 2 --cpus "$CPU" --player "$PLAYER" --mode "$mode" \
        --bags "$BAGS" --preset config/m20_pro.yaml --manifest "$KIT/inputs.json" \
        --bin "$prefix/lightning" --library "$prefix/liblightning.libs.so" \
        --out "$OUT/streams" --points "$RUN/pcd_points"
    python3 -B "$KIT/tools/sample_cadence.py" "$OUT/streams/$tag"
)
stream_case library JanLibraryLive slam
stream_case field JanFieldLive both
stream_case field JanFieldAgain slam
stream_case field JanFieldThird slam
```

检查 `online-map.json` 的发送数、回调计数、工作线程处理计数、队列丢弃、零匹配及地图摘要。统计频率以控制台的单调时钟采样为准。三次完整 Field 回放保持应用与播放器的 CPU 分配不变，仅更换用于隔离话题和目录的标签。定位在第一次保存后另起进程，复核前后地图未被改写。遇到中断请同时保留触发时刻、处理滞后和是否发生转向，单看首尾距离容易漏掉中段漂移。

## 7. 将删减录制送到原生应用

可以再做下列检查。先从 Field 创建两个独立的 SQLite 副本，再把副本送入标准离线程序和原速在线程序。源文件保持只读，请为副本及结果预留至少 20 GB。只有专门的测试播放器增加了两个输入名称，原有时钟、预读上限、QoS 和发送方式不变。建图程序收不到缺失清单。

```bash
for trial in drop2 drop6
do
    python3 -B "$KIT/tools/build_mask.py" "$trial" "$BAGS/field/field_0.db3" "$FIELDKIT" "$BAGS"
    (
        cd "$RUN/M260"
        source scripts/setup.bash
        prefix="$PWD/install/lightning/lib"
        export LD_LIBRARY_PATH="$prefix:$LD_LIBRARY_PATH"
        taskset -c "$CPU" python3 -B "$KIT/tools/test_bag.py" \
            --scene "$trial" --skip 2 --preset config/m20_pro.yaml --bin "$prefix/lightning" \
            --library "$prefix/liblightning.libs.so" --manifest "$BAGS/$trial/input.json" \
            --bags "$BAGS" --points "$RUN/pcd_points" --out "$OUT/M260-$trial"
        export FASTRTPS_DEFAULT_PROFILES_FILE="$FIELDKIT/loopback.xml"
        export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
        python3 -B "$KIT/tools/pace_with_gaps.py" --scene "$trial" --release M260clean \
            --tag "JanDrop${trial#drop}" --skip 2 --cpus "$CPU" --player "$PLAYER" --mode slam \
            --bags "$BAGS" --preset config/m20_pro.yaml --manifest "$BAGS/$trial/input.json" \
            --bin "$prefix/lightning" --library "$prefix/liblightning.libs.so" \
            --out "$OUT/streams" --points "$RUN/pcd_points"
    )
done
```

同一份删减输入下比较原生离线程序、原生在线程序与按区间过滤的程序。先核对两通道实际保留数、时间戳筛选与基本配置，再查地图与地点索引。预先删减的消息不计作应用队列的丢弃。若构建环境、数据库版本或记录方式不同，文件摘要有可能不一样，保留这些差异再分析。
