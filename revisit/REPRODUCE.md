# 从公开输入复核

本目录用于云深处[开源悬赏 3](https://developer.deeprobotics.cn/community/t/3-15-000-libraryf/338)。复现时需要从项目方获取原始录包。仓库只提供补丁、检查工具和汇总数据。主楼及弯道对应同一轮建图的同一组位姿。

## 只校验附件

在本目录运行 `python3 -B check_release.py`。需要 Python 3.10 以上，不联网。工具读取 `SHA256SUMS` 并从四个内角、四条边长、网格数量和回调记录复算摘要。实际建图和定位需要下面的测试。

## 编译主方案

基线为 DEEPRoboticsLab 的 Lightning-LM，提交 `9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf`。本机测试环境为 x86-64 Linux、Ubuntu 22.04 用户态、ROS 2 Humble、GCC 11.4、Eigen 3、PCL 1.12。使用 Release 构建和上游传感器参数。测试时单独编译建图与定位的在线、离线共四个目标，没有编译独立 RViz 显示程序。构建日志里有 libtbb.so.2 与 libtbb.so.12 可能不兼容的提示。已检查可执行程序加载的是本次生成的库，仍建议记录复测环境的依赖版本。

从本目录开始。在已准备好[上游编译依赖](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/tree/9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf)的 Ubuntu 主机上，使用一个独立的空工作目录。下例的 `BAGS` 指向自备数据目录，需改为实际绝对路径。先取得 LibraryF 即可独立检查第一部分。

```bash
set -eo pipefail
export REVIEW="$PWD"
export RUN="$(mktemp -d)"
export BAGS=/absolute/path/to/datasets
export BASE=9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf
export PEER=30852f09cdc5e9df4ce984c6e29e5cb7e7b920e8
git clone https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics.git "$RUN/upstream"
git -C "$RUN/upstream" switch --detach "$BASE"
git -C "$RUN/upstream" worktree add --detach "$RUN/candidate" "$BASE"
git -C "$RUN/candidate" apply --check "$REVIEW/mapping.patch"
git -C "$RUN/candidate" apply "$REVIEW/mapping.patch"
(cd "$RUN/candidate" && sha256sum -c "$REVIEW/files.sha256")
```

完整补丁 `mapping.patch` 已含 [wjq0825 的 PR 10](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/pull/10)。要检查我们的增量，可从相同上游另取该作者的固定提交，再单独应用 `our-layer.patch`。不要把两份补丁叠加。两个入口最终应有相同的源文件校验值。

```bash
git -C "$RUN/upstream" fetch --no-tags https://github.com/wjq0825/lightning-lm-deep-robotics.git "$PEER"
git -C "$RUN/upstream" worktree add --detach "$RUN/peer" "$PEER"
git -C "$RUN/upstream" worktree add --detach "$RUN/from-peer" "$PEER"
git -C "$RUN/from-peer" apply "$REVIEW/our-layer.patch"
(cd "$RUN/from-peer" && sha256sum -c "$REVIEW/files.sha256")
```

主方案正常运行无需观察器。若要复算分时段的高差和轨迹，在**专门用于测量的副本**上单独应用 `viewsOnly.patch`。该补丁只在地点索引写入完成，且启用 `LIGHTNING_WRITE_AUDIT=1` 时记录分帧测量值。额外文件不作为算法输入。下例的两个目录分别编译纯发布版和测量版。

```bash
git -C "$RUN/upstream" worktree add --detach "$RUN/observed" "$BASE"
git -C "$RUN/observed" apply "$REVIEW/mapping.patch"
for mode in observed upstream peer
do
    git -C "$RUN/$mode" apply "$REVIEW/viewsOnly.patch"
done
for mode in candidate observed upstream peer
do
    (
        cd "$RUN/$mode"
        source /opt/ros/humble/setup.bash
        CMAKE_BUILD_PARALLEL_LEVEL=1 bash scripts/build.sh
    )
done
g++ -O2 -std=c++17 "$REVIEW/tools/pcd_points.cc" $(pkg-config --cflags --libs pcl_io) -o "$RUN/pcd_points"
```

## 同一录制的离线建图与定位

[输入清单](inputs.json)列出每项的文件名、大小、SHA-256 和话题数量。在 `$BAGS` 下按清单键名建立各子目录，例如 `library/libraryf_0.db3`、`field/field_0.db3`，保留原始 metadata.yaml 和录制文件。脚本关闭界面、二维建图和 TF 发布，不读录包中的 TF 作为真值。下列任务读原始传感器，完成后重新载入地图，核对每个轨迹样本、消息数和地图是否发生修改。运行前检查本机可用逻辑核编号，示例给建图程序四个核。

```bash
export OUT="$RUN/results"
mkdir -p "$OUT"
run_case() (
    set -eo pipefail
    mode="$1"
    label="$2"
    stride="$3"
    scene="$4"
    shift 4
    cd "$RUN/$mode"
    source scripts/setup.bash
    prefix="$PWD/install/lightning/lib"
    export LD_LIBRARY_PATH="$prefix:$LD_LIBRARY_PATH"
    config=config/m20_pro.yaml
    case "$scene" in building*|grass*|road*) config=config/mid360.yaml ;; esac
    taskset -c 0,1,2,3 python3 -B "$REVIEW/tools/test_bag.py" \
        --bin "$prefix/lightning" --library "$prefix/liblightning.libs.so" \
        --preset "$config" --scene "$scene" --skip "$stride" --bags "$BAGS" \
        --manifest "$REVIEW/inputs.json" --out "$OUT/$label" --points "$RUN/pcd_points" "$@"
)
run_case candidate Release5 2 library --localize
run_case observed Candidate5 2 library --observe
run_case observed Candidate10 0 library --observe
run_case upstream Base5 2 library --observe
run_case upstream LibraryAX 0 library --observe
run_case peer Peer5 2 library --observe
run_case peer Peer10 0 library --observe
cmp "$OUT/Release5/points.xyz" "$OUT/Candidate5/points.xyz"
```

对于 M20，用 `--skip 2` 表示通常每两帧完成一次校正，原始点云约 10 Hz，实际校正约 5 Hz。中断恢复时允许增加校正。`--skip 0` 表示不跳帧。对其他场地可用 `run_case candidate Office 2 office --localize`。对 Livox 数据保持不跳帧，例为 `run_case candidate Building3 0 building3 --localize`。每次使用新的结果目录。只看定位有效数不能判断地图绝对精度。

## 对照图与数值

测量和画图需要 NumPy 及 Matplotlib。输出均在新的结果目录，重算不会改写原始地图。保留 `LibraryAX` 名称作为固定的坐标参考。它是 10 Hz 上游结果，没有测绘真值。工具用临时符号链接指向只读测量数据。

```bash
cd "$OUT"
for label in LibraryAX Base5 Peer5 Peer10 Candidate5 Candidate10
do
    python3 -B "$REVIEW/tools/replay_export.py" "$OUT/$label" "$OUT/measured/$label"
done
python3 -B "$REVIEW/tools/measure31.py" LibraryAX Base5 Peer5 Peer10 Candidate5 Candidate10
python3 -B "$REVIEW/tools/evidence.py" Five 5 Base5 Peer5 Candidate5 'PR 10' 'M217'
python3 -B "$REVIEW/tools/evidence.py" Ten 10 LibraryAX Peer10 Candidate10 'PR 10' 'M217'
```

结果目录的 `geometry2` 有各版原始坐标、配准坐标及不同拟合带宽的结果。`gallery` 提供俯视图、剖面和对照网格统计。俯视图不旋转或变形。角度测量分别对四面墙选点拟合，交点不强制为直角。为了比较通过同一处的高度，按两次重叠轨迹中每秒的位置求一个刚体变换，只允许整体水平转动和平移，包含一个整体垂直偏置，不缩放。该变换只用于统计。

弯道取开头 0 到 115 秒和 824 到 950 秒，范围与筛选见 [library-compare.json](library-compare.json)。两个时段分别取水平 0.75 米网格内的低层点高程第 15 百分位，比较两次的绝对差。在每版各自保留的格及多版共同保留的格上分别统计。共同格不足时不报数值。图中取最长的连续共同网格行或列，选行不读取高差。若原厂已经偏离到无重合，另比对基础 PR 和新增版本。留意坐标选点、平行墙、门廊、高度范围和传感器相对高度对结果的影响。

## 独立户外路线与输入中断

[厂方原帖回复](https://developer.deeprobotics.cn/community/t/3-libraryf-pr-6/381/2)给出的[Field 数据及工具目录](https://drive.google.com/drive/folders/1VJfzw4fBwy1AxBRRZuZHpM9jYuW4CPUp?usp=drive_link)包含 `M20-field-ROS2.zip`、`SHA256SUMS` 和 `kit`。下载后核实全部校验值，保持厂方目录结构。解压后把 field 目录放在 `$BAGS` 下，`FIELDKIT` 指向其中独立的 `kit` 工具目录。本项目以一个逻辑核运行每次 Field 建图，对照程序可并行运行在其他核上。独立复测时建议一次只测一项。以下命令的 0 号核需要按本地可用编号调整。

```bash
export FIELDKIT=/absolute/path/to/field-kit/kit
cd "$OUT"
for c in drop2 drop6 imu6 lidar6
do
    python3 -B "$REVIEW/tools/build_mask.py" "$c" "$BAGS/field/field_0.db3" "$FIELDKIT" "$BAGS"
done

field_case() (
    set -eo pipefail
    mode="$1"
    label="$2"
    scene="$3"
    manifest="$REVIEW/inputs.json"
    if [ "$scene" != field ]; then manifest="$BAGS/$scene/input.json"; fi
    cd "$RUN/$mode"
    source scripts/setup.bash
    prefix="$PWD/install/lightning/lib"
    export LD_LIBRARY_PATH="$prefix:$LD_LIBRARY_PATH"
    taskset -c 0 python3 -B "$REVIEW/tools/test_bag.py" \
        --bin "$prefix/lightning" --library "$prefix/liblightning.libs.so" \
        --preset config/m20_pro.yaml --scene "$scene" --skip 2 --bags "$BAGS" \
        --manifest "$manifest" --out "$OUT/$label" --points "$RUN/pcd_points" --observe
    python3 -B "$REVIEW/tools/replay_export.py" "$OUT/$label" "$OUT/measured/$label"
)
for c in field drop2 drop6 imu6 lidar6
do
    field_case peer "Peer$c" "$c"
    field_case observed "Candidate$c" "$c"
done
cd "$OUT"
python3 -B "$REVIEW/tools/curve_check.py" field-note Candidatefield Candidatedrop2 Candidatedrop6 Candidateimu6 Candidatelidar6
python3 -B "$REVIEW/tools/field_plot.py" gallery/Field \
    Peerfield Peerdrop2 Peerdrop6 Peerimu6 Peerlidar6 \
    Candidatefield Candidatedrop2 Candidatedrop6 Candidateimu6 Candidatelidar6 'M217'
```

`build_mask.py` 只在新目录生成副本。清单来自公开套件，drop2、drop6 的编号对应不同历史故障分布，不表示把同一段数据分别删掉两秒或六秒。生成副本需另备约 25 GB 空间。不同 SQLite 版本可能形成不同文件字节，以同一原包、相同消息编号和话题核对删减过程。

首尾距离用 `places.bin` 内第一条和最后一条三维位姿计算。首尾距离小并不能证明全程正确。对同一版本，用保留全部输入的轨迹为对照，在重叠时间段每一秒插值。单独报告只保留两条轨迹插值跨度均不超过 3 秒的结果，图中其余处留空。没有 GPS 或测绘轨迹作为误差真值。

## 桌面原速检查

只在本地、隔离且只有环回接口的测试环境内运行。应用订阅独立的测试话题，播放器按数据库记录时刻发送原始序列化消息。使用原厂 best_effort 订阅与可靠发布。不要在连接真实传感器的网络直接运行播放器。需要上游 ROS 2 环境、rclpy、Fast DDS 和厂方 Field 套件的 loopback.xml。共享内存需能同时容纳多个参与者，本机独立命名空间的共享内存上限为 320 MiB。诊断时逐项核对播放器、回调、传感器处理线程和定位结果。

```bash
cd "$RUN/candidate"
source scripts/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1 OPENBLAS_NUM_THREADS=1 OMP_WAIT_POLICY=PASSIVE
export FASTRTPS_DEFAULT_PROFILES_FILE="$FIELDKIT/loopback.xml"
prefix="$PWD/install/lightning/lib"
export LD_LIBRARY_PATH="$prefix:$LD_LIBRARY_PATH"
mkdir -p "$OUT/live"

stream_case() {
    python3 -B "$REVIEW/tools/paced_playback.py" \
        --manifest "$REVIEW/inputs.json" --bags "$BAGS" --preset config/m20_pro.yaml \
        --bin "$prefix/lightning" --library "$prefix/liblightning.libs.so" \
        --out "$OUT/live" --points "$RUN/pcd_points" --release 'M217' \
        --tag "$1" --scene "$2" --cpus "$3" --player "$4" --mode both --skip 2
}
stream_case LibraryRun library 0,1,2,3 4
stream_case FieldRun field 0 1
```

每项包含一次建图和一次独立载入地图定位，分别约需两倍录包时长。使用新的标签避免覆盖结果。先确认容器或命名空间中只存在环回网络并且启用，给播放器分配不同的逻辑核。脚本还会复核 Fast DDS 配置摘要。回调全收不等于工作线程全处理，要看 online-map.json 中的 sent、received、worker 和 queued_loss。定位在 online-loc.json 中另列，定位前后核对全部地图文件。

## 第二条代码线的对照

[transfer 目录](transfer)是把新增的墙面和路面约束单独移植到 [YuGieGie 的 PR 13](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/pull/13) 的验证。该版本使用它自己的传感器配置和消息类型，不能与主补丁互相叠加。对应的文件清单覆盖该 PR 的改动和移植层。请使用单独的干净构建目录，避免加载同名旧库。

```bash
export C13=ba7d307893d1526eb90535869a50631b8efc1641
git -C "$RUN/upstream" fetch --no-tags https://github.com/YuGieGie/lightning-lm-deep-robotics.git "$C13"
git -C "$RUN/upstream" worktree add --detach "$RUN/transfer" "$C13"
git -C "$RUN/transfer" apply "$REVIEW/transfer/our-layer.patch"
(cd "$RUN/transfer" && sha256sum -c "$REVIEW/transfer/files.sha256")
```

## 发布节拍复查和补充压力输入

第一次 LibraryF 在线回放的播放器在高磁盘负载下出现过停顿。第二次仍使用同一个建图程序，改用[有限预读播放器](tools/paced_buffered.py)。它在另一条线程读取 DB3，最多保留 160 MiB，达到约一半后开始定时发送。估计器只会收到到达播放时刻的消息。播放器延迟仍按原始录制时钟统计，包含读盘造成的滞后。不要将两个版本的时延直接看作算法提速。

下面沿用前文在线步骤设置的 `REVIEW`、`BAGS`、`OUT`、`RUN`、`prefix`、ROS 环境与 Fast DDS 配置。示例中播放器使用逻辑核心 4，建图程序使用 0 至 3。根据可用的逻辑核编号修改。

```bash
cd "$RUN/candidate"
source scripts/setup.bash
prefix="$PWD/install/lightning/lib"
export LD_LIBRARY_PATH="$prefix:$LD_LIBRARY_PATH"
once() {
    python3 -B "$REVIEW/tools/$1" --release M217 --tag "$2" --scene "$3" \
        --manifest "$REVIEW/inputs.json" --bags "$BAGS" --preset config/m20_pro.yaml \
        --bin "$prefix/lightning" --library "$prefix/liblightning.libs.so" \
        --out "$OUT/live" --points "$RUN/pcd_points" --mode slam --skip 2 --cpus "$4" --player "$5"
}
once paced_buffered.py LibraryBuffered library 0,1,2,3 4
```

[另三种压力输入](tools/unseen-times.json)是本项目自设的研究案例，未用真实故障录包来指认丢失时刻。相对于本次录制起点以秒为单位，0 为雷达通道，1 为惯性通道。每一项为通道、开始秒、终止秒（终点不含）。这里只在测试播放器端省略预先指定的消息，原录包与待测程序不变。报告中分别统计主动省略与应用内部丢弃。只有在与真实机器人完全隔离的本机环回环境中使用。

```bash
for pattern in Burst Mixed Scatter
do
    export SCENARIO="$pattern"
    once controlled_loss.py "HoldM217$pattern" field 0 1
done
```

时段在第 216 号实验版本后生成，后续版本已知部分结果。该组不称为第三方盲测。复核首尾距离时从 `online-map.json` 读取 end_gap_m，或从保存的 places.bin 对首、末位姿直接计算。额外诊断的轨迹差同样按 1 秒步长使用重叠区间，只在同一程序内部对比完整输入与人为稀疏输入。

## 复核每 10 秒的进展

用 `python3 -B "$REVIEW/tools/sample_cadence.py" "$OUT/live/FieldRun"` 查看收到的两路输入和累计校正次数。[完整计数](data/cadence.json)来自建图程序 console.log 中的状态行。上游控制台使用 C++ 单调时钟，发布循环使用 Python 的 monotonic。我们对相邻状态的累计数做差，保留所有行，只在计算中间时段的汇总时去掉启动、最后一个可能不满 10 秒的接收区间和停止后的空区间。每个区间首列为程序启动后秒数，显示值截断为整秒。

完整回放工具还生成 per10s.csv。该文件按诊断日志的日历时间分组。在本机虚拟化环境，Field 的日历时间跨度约 390 秒，单调时钟记录的播放时长约 357 秒，两者有偏差。本文用控制台单调时钟作节拍比较，日志用于核对全程处理总量、跳过和队列丢弃。不要直接用日历时间推算处理延迟。

## 单独去掉一类观测与加速回放

在前面的 Field 命令执行完毕后，下例对 drop2 用过的同一张清单分两次检查。保留全部雷达、单独省去表内 IMU 时使用 imu2。反过来使用 lidar2。下例的 field_case 函数用于重算逐秒差异。原始对照为保留两路输入的 Candidatefield。

```bash
cd "$OUT"
for c in imu2 lidar2
do
    python3 -B "$REVIEW/tools/build_mask.py" "$c" "$BAGS/field/field_0.db3" "$FIELDKIT" "$BAGS"
    field_case observed "Candidate$c" "$c"
done
python3 -B "$REVIEW/tools/curve_check.py" split-note Candidatefield Candidateimu2 Candidatelidar2
```

加速测试使用 [pace_envelope.py](tools/pace_envelope.py) 调用同一份有限预读播放器。解析、传感器头时间、程序、订阅配置和 160 MiB 的预读上限均不变。只把两次发送的目标间隔除以指定倍数。传感器记录约 357.47 秒。实际发送时长必须单独查看，发得慢时不应当作达到了目标压力。沿用 once 函数和本地隔离环境，下面把建图进程绑定在单个逻辑核 0，播放器在逻辑核 1。按本机情况替换编号。系统调度仍会影响结果。

```bash
cd "$RUN/candidate"
source scripts/setup.bash
prefix="$PWD/install/lightning/lib"
export LD_LIBRARY_PATH="$prefix:$LD_LIBRARY_PATH"
for speed in 2 4
do
    export TEST_SPEED="$speed"
    once pace_envelope.py "Accelerated$speed" field 0 1
done
```

汇总文件的 child_cpu_user_s、child_cpu_sys_s 记录该轮建图前后已回收子进程的 CPU 秒数差，含启动与保存。child_max_rss_kib 是 Linux getrusage 报告的子进程峰值，不是机载内存占用或多进程内存之和。核对相同输入时，按输出点文件及地点索引分别比对 SHA-256，不把两个首尾距离相同当作地图相同。
