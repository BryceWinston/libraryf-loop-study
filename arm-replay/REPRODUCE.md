# 如何复核 M244

只看已公开的材料时，在本目录运行 `python3 -B verify.py`。需 Python 3.10 以上。程序校验文件，从四个角、四条边和弯道逐格高差独立复算摘要，不下载录包。`data/geometry.json` 中 `common.bend.paired_heights_m` 仅保存各次回访的绝对高度差，单位为米。同一平台内 M217 和 M244 的第 i 项使用同一个网格。独立复算只能验证这些统计，完整复现需按下文从原始传感器录制开始。

## 1. 数据与环境

- 原始数据取[上游 Lightning-LM](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/tree/9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf)列出的 M20 LibraryF 和 Office。另取[厂方复测说明](https://developer.deeprobotics.cn/community/t/3-libraryf-pr-6/381/2)提供的[户外录包与缺失清单](https://drive.google.com/drive/folders/1VJfzw4fBwy1AxBRRZuZHpM9jYuW4CPUp?usp=drive_link)。保持原始文件和 metadata.yaml 在一起。先按厂方 SHA256SUMS 复核下载内容。
- [原始输入指纹](inputs.json)给出了文件名、长度、话题数及 SHA-256。在自备的数据目录按键名建立子目录，前三份录制分别存放在 `library/libraryf_0.db3`、`office/lidar_data_bag_0.db3`、`field/field_0.db3`。户外工具目录应包含 `masks/2.txt`、`masks/6.txt` 和 `loopback.xml`。
- x86-64 复核使用 Ubuntu 22.04 用户态、ROS 2 Humble、GCC 11.4、Eigen 3 和 PCL 1.12。AArch64 复核使用 Ubuntu 20.04 Focal 的目标库、ROS 2 Foxy、GCC 9.3 交叉编译器和 QEMU 用户态执行。版本清单见 [environment.json](data/environment.json)。两者都在与实机隔离的环境中，未连接驱动、底盘或真实雷达。桌面版设置 CMake Release，核心建图库实际使用 `-O2`。AArch64 改动的编译单元采用 `-O2 -DNDEBUG`。请分别看待处理器、编译器、编译参数和库版本共同造成的差异。桌面版构建时出现 OpenCV 可能同时引用不同版本 TBB 的链接提示，已检查实际加载的建图库。
- 下面使用上游原生编译入口。按上游说明安装默认依赖，另装 NumPy、SciPy、Matplotlib。建议在桌面上完成统计和作图。AArch64 原生复核应在提供 Foxy 依赖的独立目标环境内按相同源文件和参数构建。不要在一个终端混用不同 ROS 发行版。

## 2. 固定源码

在本目录开启 Bash。设置数据目录，确认路径为绝对路径。只测 LibraryF 时可以稍后再准备 Field。下文以 Humble 为例，原生 Foxy 设置 `DISTRO=foxy`。

```bash
set -eo pipefail
export KIT="$PWD"
export RUN="$(mktemp -d)"
export BAGS=/absolute/path/to/datasets
export FIELDKIT=/absolute/path/to/field/kit
export DISTRO=humble
export BASE=9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf
export PREV=eb7f193fafdda1f4d89122889bd4009b31a3eb7d
git clone https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics.git "$RUN/control"
git -C "$RUN/control" switch --detach "$BASE"
git clone --single-branch -b revisit-validation https://github.com/BryceWinston/libraryf-loop-study.git "$RUN/previous"
git -C "$RUN/previous" switch --detach "$PREV"

for name in primary stockAudit prior priorAudit primaryAudit extra
do
    git -C "$RUN/control" worktree add --detach "$RUN/$name" "$BASE"
done
for name in primary primaryAudit extra
do
    git -C "$RUN/$name" -c core.autocrlf=false apply --check "$KIT/mapping.patch"
    git -C "$RUN/$name" -c core.autocrlf=false apply "$KIT/mapping.patch"
    (cd "$RUN/$name" && sha256sum -c "$KIT/files.sha256")
done
for name in prior priorAudit
do
    git -C "$RUN/$name" -c core.autocrlf=false apply "$RUN/previous/revisit/mapping.patch"
    (cd "$RUN/$name" && sha256sum -c "$RUN/previous/revisit/files.sha256")
done
for name in stockAudit priorAudit primaryAudit
do
    git -C "$RUN/$name" -c core.autocrlf=false apply "$KIT/viewsOnly.patch"
done
```

三种补丁是不同的起点。上例已使用完整补丁，不能再叠加另外两个入口。

|从哪里开始|单独应用|
|---|---|
|上游 9eb9f93|[mapping.patch](mapping.patch)|
|wjq0825 的 [PR 10](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/pull/10) 固定提交 30852f0|[our-layer.patch](our-layer.patch)|
|已按上例应用 M217 的目录|[from-M217.patch](from-M217.patch)|

每条路径先用 `git -c core.autocrlf=false apply --check` 检查，再在独立副本里应用相应补丁，最后核验 files.sha256。完整提交号在 [provenance.json](provenance.json)。跨平台复制补丁时应保留 LF 换行。

## 3. 编译与运行

`primary` 是待验收的普通程序。`stockAudit`、`priorAudit`、`primaryAudit` 只用于记录每个关键帧的原始观测。测量补丁在完成地点索引后才写记录。测量版只有设置 `LIGHTNING_WRITE_AUDIT=1` 才会写入文件，下面通过 `--observe` 设置。请勿在普通程序上应用测量补丁。

`extra` 是可选的窗口试验副本。在这个目录单独添加可执行文件，不改建图库。它和原程序在同一个读包接口上取得消息，用录制时刻决定是否把这条消息交给建图库。

```bash
cp "$KIT/tools/window_replay.cc" "$RUN/extra/src/app/window_replay.cc"
sed -i 's/^foreach(app run_slam_offline /foreach(app window_replay run_slam_offline /' "$RUN/extra/src/app/CMakeLists.txt"
grep 'foreach(app window_replay ' "$RUN/extra/src/app/CMakeLists.txt"

build_case() (
    set -eo pipefail
    cd "$RUN/$1"
    source "/opt/ros/$DISTRO/setup.bash"
    CMAKE_BUILD_PARALLEL_LEVEL=1 bash scripts/build.sh
)
build_case primary
build_case stockAudit
build_case priorAudit
build_case primaryAudit
build_case extra
g++ -O2 -std=c++17 "$KIT/tools/pcd_points.cc" $(pkg-config --cflags --libs pcl_io) -o "$RUN/pcd_points"
```

原生示例编译上游默认目标。本次在隔离环境只编译了建图、定位的在线和离线四个主程序及测量工具，不编译 RViz 显示程序。AArch64 用原始 ROS 消息与服务定义、Foxy 的 Python 接口生成器和模板产生 C++ 绑定，再用目标系统头文件编译 65 个目标文件和附带的 Pangolin。版本间复用确认没有源码及接口变化的目标文件，改动项重新编译，链接后检查 AArch64 标志和全部动态库。本报告中仿真器用时不作为实机算力数据。

桌面版另作一次独立的干净编译。核对两个构建目录使用的建图源码、消息和配置时，199 项中有 198 项与完整补丁应用后逐字节相同。唯一变化是构建副本的 `src/app/CMakeLists.txt` 略去了 RViz 显示目标及专用依赖。提交的补丁保持上游的显示目标和构建文件。增量编译与干净编译的二进制指纹不同，见 [desktop.json](data/desktop.json) 中的 `rebuild`、`incremental_vs_clean`。八个场地的正式离线表和 M244 的单核在线表均使用后一次干净编译。中断回归沿用增量编译。机内测试使用预先编译的上游 Pangolin 和 ROS 依赖。

下例选择单个逻辑核做对照。按本机允许的 CPU 编号修改。先用同一个核心范围跑完各版，避免其他读盘程序干扰。只改变上游界面、二维栅格、TF 发布和跳帧开关。LibraryF 的点云约 10 Hz，`--skip 2` 一般每两帧校正一次。M244 在空间约束弱时可能增加校正。`--skip 0` 不跳帧。

```bash
export OUT="$RUN/results"
export CPU=0
export OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1 OPENBLAS_NUM_THREADS=1
mkdir -p "$OUT"
run_case() (
    set -eo pipefail
    mode="$1"
    label="$2"
    bag="$3"
    skip="$4"
    shift 4
    cd "$RUN/$mode"
    source scripts/setup.bash
    prefix="$PWD/install/lightning/lib"
    export LD_LIBRARY_PATH="$prefix:$LD_LIBRARY_PATH"
    manifest="$KIT/inputs.json"
    preset=config/m20_pro.yaml
    case "$bag" in building*|grass*|road*) preset=config/mid360.yaml ;; esac
    case "$bag" in drop*|imu*|lidar*) manifest="$BAGS/$bag/input.json" ;; esac
    taskset -c "$CPU" python3 -B "$KIT/tools/test_bag.py" \
      --scene "$bag" --skip "$skip" --preset "$preset" \
      --bin "$prefix/lightning" --library "$prefix/liblightning.libs.so" \
      --manifest "$manifest" --bags "$BAGS" --points "$RUN/pcd_points" \
      --out "$OUT/$label" "$@"
)
run_case primary Release5 library 2 --localize
run_case stockAudit Stock5 library 2 --observe
run_case priorAudit M217 library 2 --observe
run_case primaryAudit M244 library 2 --observe
run_case stockAudit LibraryAX library 0 --observe

cmp "$OUT/Release5/points.xyz" "$OUT/M244/points.xyz"
cmp "$OUT/Release5/maps/places.bin" "$OUT/M244/maps/places.bin"
```

如果两次输出不同，先核实输入与参数、实际动态库、时间戳、消息处理计数与并发负载。不同架构、编译器和 PCL 版本之间不要求逐字节相同。即使在同一平台，核对失败也应保留原始结果。

额外的场地检查需要相应录包。分别建图，在对应地图上用相同录制定位，保存每次的 test.json。Office 和 Field 用 M20 参数，另五份采用 Mid360 参数。跨机型对照主要检验程序对不同传感器和环境的兼容性。

```bash
run_case primary Office office 2 --localize
for scene in grass2 building1 building2 building3 road1
do
    run_case primary "Regression$scene" "$scene" 0 --localize
done
```

## 4. 复算图形与转角

使用上游不跳帧的参考结果 `LibraryAX`。本次跨架构共用桌面生成的同一个参考坐标系。若在不同机器测量，请把各自的测试目录复制到同一统计环境，在新的结果目录内重建下面的相对目录结构。保留原始输入和完整输出，不移动上一轮已经建立的符号链接。角度和边长在各自的原始坐标系计算。

```bash
cd "$OUT"
for tag in LibraryAX Stock5 M217 M244
do
    python3 -B "$KIT/tools/replay_export.py" "$OUT/$tag" "$OUT/measured/$tag"
done
python3 -B "$KIT/tools/measure31.py" LibraryAX Stock5 M217 M244
python3 -B "$KIT/tools/maps.py" Review 5 Stock5 M217 M244 M217 M244 "x86-64, Humble"
```

处理 AArch64 目录时把最后的标签替换为 `"ARM64, Foxy"`。俯视图保留原始姿态。高差统计用全段同刻轨迹估计一个刚体变换，包含整体水平旋转和三维平移，不改变尺度。时间段与区域只用于复核，见 [library-compare.json](library-compare.json)。弯道取开头 0 至 115 秒与 824 至 950 秒。两个时段分别取水平 0.75 米网格内的高程第 15 百分位，再算两次经过时的绝对差。共有区域不足时保留缺测。剖面采用最长的连续共有网格，不按效果挑位置。

在安装 ROS 的统计环境核对方向变化。由每个记录时刻之后相距 4 至 6 秒的第一对关键帧计算相对旋转，和同时间段的陀螺仪积分比较。陀螺仪先减去最初 300 条读数的中位数。此处的“末段”窗口是看到偏离后确定的，仅用于定位故障原因。

```bash
source "/opt/ros/$DISTRO/setup.bash"
python3 -B "$KIT/tools/turn_check.py" "$BAGS/library/libraryf_0.db3" "$OUT/M217" "$OUT/M244"
```

## 5. 户外故障清单和额外中断

厂方两份清单取自另一段实机故障的时间分布，不能还原当时实际丢掉的每一条消息。名称中的 2 和 6 对应来源版本，不代表缺失秒数。下面的副本约需额外 40 GB 空间。工具只在新目录写入结果，输入保持只读。

```bash
run_case primary FieldComplete field 2 --localize
for mask in drop2 drop6 imu2 imu6 lidar2 lidar6
do
    python3 -B "$KIT/tools/build_mask.py" "$mask" "$BAGS/field/field_0.db3" "$FIELDKIT" "$BAGS"
    run_case primary "Trial$mask" "$mask" 2
done
```

另一套[时段清单](tools/scenarios.json)是自行构造的压力输入，和上面的实机故障清单分开统计。通道 0 是雷达，1 是 IMU。后面两个数字是相对本次录制第一条传感器消息的开始秒和结束秒，含开始不含结束。用下面的独立程序读相同原始包。它不会把时段清单或参考轨迹传入建图库。

```bash
(
    cd "$RUN/extra"
    source scripts/setup.bash
    prefix="$PWD/install/lightning/lib"
    taskset -c "$CPU" python3 -B "$KIT/tools/repeat_cases.py" office \
      "$BAGS/office/lidar_data_bag_0.db3" "$prefix" config/m20_pro.yaml "$OUT/OfficeCases"
    taskset -c "$CPU" python3 -B "$KIT/tools/repeat_cases.py" field \
      "$BAGS/field/field_0.db3" "$prefix" config/m20_pro.yaml "$OUT/FieldCases"
)
python3 -B "$KIT/tools/score_windows.py" "$OUT/FieldCases/Clean" "$OUT/FieldCases/Concentrated"
```

若只复核几个案例，在命令末尾追加所需名称，例如 `South Concentrated`。完整输入 Clean 会自动先跑。对照 M217 时，在另一个干净的工作树中单独应用 M217 补丁，添加相同的窗口程序并选用新的结果目录。

每份缺失输入只和该版本自己的完整输入比较。只在两条轨迹的共同时间段按一秒步长插值，不先旋转、平移或缩放。报告所有同刻样本的第 90 百分位，并另存只用两边各自插值间隔不超过 3 秒的结果。Partial 和 Stop 提前结束，不拿首尾距离评判这些开路轨迹。轨迹一致性不是测绘误差。

## 6. 在线回放

只在没有外部网卡、没有实机或驱动的本地隔离环境运行。播放程序检查网络命名空间只有环回接口并核对厂方 XML。需要已有 ROS 2 Humble、rclpy、Fast DDS 环境，提前在运行环境启用环回。发布器与应用分配不同的逻辑核。示例使用两个可用核 0 和 1。先确认两个核在本机可用。

```bash
(
    cd "$RUN/primary"
    source scripts/setup.bash
    prefix="$PWD/install/lightning/lib"
    export LD_LIBRARY_PATH="$prefix:$LD_LIBRARY_PATH"
    export FASTRTPS_DEFAULT_PROFILES_FILE="$FIELDKIT/loopback.xml"
    export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=87 RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export OMP_WAIT_POLICY=PASSIVE
    mkdir -p "$OUT/streams"
    python3 -B "$KIT/tools/paced_buffered.py" --scene library --release M244 \
      --tag Single --skip 2 --cpus 0 --player 1 --mode both \
      --bags "$BAGS" --preset config/m20_pro.yaml --manifest "$KIT/inputs.json" \
      --bin "$prefix/lightning" --library "$prefix/liblightning.libs.so" \
      --out "$OUT/streams" --points "$RUN/pcd_points"
)
python3 -B "$KIT/tools/sample_cadence.py" "$OUT/streams/Single"
```

若只跑建图可改为 `--mode slam`。回放 Field 时更换场景和输出标签。程序按录制时刻发送消息，最多预读 160 MiB，只在该消息的播放时刻将它发布。核对发送数、订阅回调、工作线程和内部队列四处的记录，尤其保留发布端迟滞与应用丢弃，两者不能混为一项。定位另起进程并在前后检查地图文件。不得将桌面时延换算为机载速度。

报告里的单核组按以下参数顺序逐次运行。每次等待上一次结束，使用新的结果目录，单独调用 `sample_cadence.py`。实际命令中 `--release` 取 `M244clean`，这个字符串只作记录。核对建图库的 SHA-256 可确认实际加载的程序。序号表示本次机器上的逻辑 CPU 号，与机载性能无关。

|输入|标签|模式|应用 / 发布|
|---|---|---|---|
|library|FinalSingle|slam|7 / 18|
|field|FinalFieldLive|both|7 / 18|
|field|FieldSecondLive|slam|7 / 18|
|field|FieldThirdLive|slam|7 / 18|

每次在结果目录查看 `online-map.json` 里的 `slam` 字段。按点云和 IMU 两类分别取 `sent - received` 和 `received - worker`，再核对 `queued_loss`。按 `end_gap_m` 和 `signed_height_m` 记录首尾距离和有符号高度变化。`sample_cadence.py` 对相邻控制台采样的累计计数作差，去掉第一段及最后两段，保留全部中间采样，即使中间存在暂停。由日志日历时间切分的 `per10s.csv` 可能受虚拟机时钟校正影响，仅作诊断。地图文件与地点索引需分别用摘要核对，地面高差和四角偏差仍使用前面的统一测量流程。

## 7. 可控真值测试

以下两个程序只测断流恢复模块。点、位姿、噪声和异常点都由程序生成。前后误差直接与生成器中的变换比较。不同 C++ 标准库可能产生稍有不同的随机样本。

```bash
cd "$KIT/tests"
src="$RUN/primary/src/core/lio"
for label in continuity_test turn_experiment
do
    g++ -std=c++17 -O2 -I/usr/include/eigen3 -I"$src" "$label.cc" "$src/resume_scan.cc" -o "$RUN/$label"
    "$RUN/$label" > "$RUN/$label.csv"
done
```

仿真传感器和合成测试用于发现不同类型的风险。最终仍需厂方在机器人上对陌生路线、密集点云、持续断流、保存和重载定位进行验收。
