# 在独立的回放环境中比较在线与离线建图

只使用已经录制的消息。在一台没有连接机器人的测试机上准备环境。在线复测应当使用**只有回环网卡的临时测试环境**，例如已经装好依赖、指定 `--network none` 的本地容器。不要在实际机器人或与机器人处于同一 ROS 网络的机器上执行发送脚本。脚本启动前会核对网卡、ROS 本地模式和已有发布者。

## 1. 准备两份源码和同一批输入

依赖、原始录制和目录名按[上一版的复现说明](../surface/REPRODUCE.md)准备。核心复测使用 `office` 和 `library` 两个目录。复测 Livox Mid360 时另准备 `building3`、`building2`、`building1` 与 `grass2`，可按实际具备的录制缩减第 2 节的循环。原始录制中激光与 IMU 各用一条话题。输入校验值在 [inputs.json](../inputs.json) 和 [extra-inputs.json](../surface/extra-inputs.json)。本分支不提供原始录制或完整地图。

从本分支根目录运行。已发布的统计、地图摘要和复测结论可单独校验。只需 Git 按 LF 检出文件，使用 Python 3.10 及以上版本，无需安装 ROS 或下载录制。

```bash
(cd online && sha256sum -c SHA256SUMS)
python3 -B online/check_local.py
```

重新运行实验需要下列依赖。下方 Ubuntu 22.04 的点云库包名是 `pcl_io-1.12`。若安装的是无版本后缀的 PCL 开发包，用 `pkg-config --list-all` 核对实际名称。构建时可按[上游说明](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/tree/9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf)准备依赖，完成准备后再进入隔离环境。后续命令中的工作目录、录制目录在隔离环境中应当仍可读取。已准备本地源码时可直接从该 Git 仓库克隆指定提交。

```bash
set -e
export RUN="$(mktemp -d)"
export KIT="$RUN/kit" BAGS=/path/to/recordings
export PIN=9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf
python3 -B online/prepare.py "$KIT"
(cd "$KIT" && sha256sum -c SHA256SUMS)
git clone https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics.git "$RUN/reference"
git -C "$RUN/reference" switch --detach "$PIN"
git -C "$RUN/reference" worktree add --detach "$RUN/candidate" "$PIN"
git -C "$RUN/candidate" apply --check "$KIT/mapping.patch"
git -C "$RUN/candidate" apply "$KIT/mapping.patch"
for role in reference candidate
do
    git -C "$RUN/$role" apply --check "$KIT/viewsOnly.patch"
    git -C "$RUN/$role" apply "$KIT/viewsOnly.patch"
    (
        cd "$RUN/$role"
        source /opt/ros/humble/setup.bash
        CMAKE_BUILD_PARALLEL_LEVEL=1 bash scripts/build.sh
    )
done
g++ -O2 -std=c++17 "$KIT/tools/pcd_points.cc" \
    $(pkg-config --cflags --libs pcl_io-1.12) -o "$RUN/pcd_points"
```

每棵源码树均从指定上游提交开始。候选只用本版完整算法补丁。两方相同的 `viewsOnly.patch` 在地图与索引已保存后另存一份观测，作用是测量两次经过的路面高差。只做正常的建图定位或测楼体角差时，可省略两方的观测补丁，跳过最后的高差统计。

## 2. 原速收发与定位

本机使用 Ubuntu 22.04、Humble、GCC 11、PCL 1.12、Python 3.10.12 和 NumPy 1.21.5。实际测试在临时的独立 Linux 网络命名空间内完成。构建时跳过工作站的显示插件，直接使用相同的四个应用目标。下面是调用上游安装目录中在线程序的等价路径。若直接从源码工作区构建，则把 `--bin` 和 `--library` 分别指向已构建的在线应用目录和本次库文件，并确保 ROS 的 Python 服务类型可以导入。

同一时刻只启动下列脚本的一组。使用空输出目录名。每组先发送一次供建图，保存后再发送一次供定位。LibraryF 每次录制约 1,110 秒。每组实际时间还要加上启动、散列和保存耗时。

```bash
set -e
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=218
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1
export LIGHTNING_WRITE_AUDIT=1
for scene in office library building3 building2 building1 grass2
do
    for role in reference candidate
    do
        (
            cd "$RUN/$role"
            source /opt/ros/humble/setup.bash
            source scripts/setup.bash
            unset FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
            export LD_LIBRARY_PATH="$PWD/install/lightning/lib:$LD_LIBRARY_PATH"
            python3 -B -c 'from lightning.srv import SaveMap'
            if [[ "$scene" != office && "$scene" != library ]]; then
                python3 -B -c 'from livox_ros_driver2.msg import CustomMsg'
            fi
            python3 -Bu "$KIT/tools/sensor_stream.py" \
                --kit "$KIT" --inputs "$BAGS" --out "$RUN/${role}_${scene}" \
                --bin "$PWD/install/lightning/lib/lightning" \
                --library "$PWD/install/lightning/lib/liblightning.libs.so" \
                --bag "$scene" --variant "$role" --rate 1
        )
    done
done
```

脚本逐条发送录制的原始 CDR 消息，保留消息内时间戳，按录制时间、记录编号的顺序播放。只读打开 SQLite，不发送 `/tf`。在保存前等待接收统计稳定。回调计数、里程计更新数、关键帧数和定位匹配数是四种不同的量。录制中的时间倒退会留在日志中。

默认测试设置对应于**双方都支持 reliable** 的本机回放。两份 M20 测试配置和一份 Mid360 配置都将 `sensor_qos` 改成 `reliable`。要测试原本的传输设置，准备另一份新的工具目录，把 `--vendor-qos` 加到 `prepare.py` 命令中，使用不同的输出目录。发布者仍用可靠传输，应用端恢复原有的尽力传输。不能对只提供尽力传输的传感器直接套用可靠订阅设置。

## 3. 测量两处指定区域

```bash
for role in reference candidate
do
    python3 -B "$KIT/tools/online_outline.py" "$KIT" \
        "$RUN/${role}_library" "$RUN/pcd_points"
done
python3 -B "$KIT/tools/report_online.py" "$KIT" "$RUN/summary.csv" \
    "$RUN/reference_office" "$RUN/candidate_office" \
    "$RUN/reference_library" "$RUN/candidate_library" \
    "$RUN/reference_building3" "$RUN/candidate_building3" \
    "$RUN/reference_building2" "$RUN/candidate_building2" \
    "$RUN/reference_building1" "$RUN/candidate_building1" \
    "$RUN/reference_grass2" "$RUN/candidate_grass2"
python3 -B "$KIT/tools/live_visits.py" "$KIT" "$RUN/visits.json" \
    "$RUN/reference_library" "$RUN/candidate_library"
```

如果未跑全部录制，从 `report_online.py` 参数中去掉未生成的目录。后续楼体与弯道分析只使用 LibraryF。楼体按原配置中的三个高度带各做一次四边独立拟合。高差按两个固定时间段与三个网格尺寸统计。每个导出位姿均与当前地图的位置索引逐项校对。两版地图之间不做二次对齐。报告同时保留全部重叠格、薄层子集以及所有方法共有的薄层格。不同批次共用格的数量可能不同，请同时看数量和距离。

延迟列是消息发送时刻相对播放器目标的滞后，不是传感器到位姿的端到端延迟。实时环境、进程调度、不同 ROS 中间件、编译器、点云库以及采样噪声均可能改变结果。回放未测板端温度、功耗、网络异常恢复或与外部定位真值的距离。

## 4. 重复性检查

对同一输入和同一套建图参数，可以在不同 CPU 亲和性下重复第 2 节，另选一个空输出目录。也可以将一次线上结果与同版离线回放的地图目录比较。每个目录需要有原程序保存的 `global.pcd` 和 `places.bin`。

```bash
python3 -B "$KIT/tools/compare_index.py" \
    "$RUN/candidate_library/slam/data/capture" \
    "$RUN/repeat_library/slam/data/capture" "$RUN/repeat.json"
```

只有索引格式、关键帧数量和全部地点描述符相同，脚本才逐帧比较位姿。它会报告两个文件的逐字节一致性，以及位置差和旋转差的中位数、95 分位和最大值。不对坐标系做额外对齐。这个检查适用于同一份录制的不同运行，不能代替测量真值。

### Mid360 回放对比

按[离线步骤](../surface/REPRODUCE.md)在另一套工作目录中用上一版算法和相同的四段录制分别生成离线地图。把环境变量 `PREVIOUS` 设为那次离线的 `$OUT/measured` 目录。采用上面的循环为当前在线运行命名。返回这个分支的仓库根目录，以下脚本只读取已有结果。它核对录制标识、地图和索引校验值、两种运行中各自的一致配置，以及相同的关键帧描述符。在线和离线配置文件的传输设置不同。

```bash
python3 -B online/compare_mid.py "$RUN/mid360.json" \
    --pair "$RUN/reference_building3" "$RUN/candidate_building3" \
        "$PREVIOUS/MidA" "$PREVIOUS/MidPrior" \
    --pair "$RUN/reference_building2" "$RUN/candidate_building2" \
        "$PREVIOUS/BuildingTwoReference" "$PREVIOUS/BuildingTwoPrior" \
    --pair "$RUN/reference_building1" "$RUN/candidate_building1" \
        "$PREVIOUS/BuildingOneReference" "$PREVIOUS/BuildingOnePrior" \
    --pair "$RUN/reference_grass2" "$RUN/candidate_grass2" \
        "$PREVIOUS/GrassReference" "$PREVIOUS/GrassPrior"
```

我们的 Mid360 在线运行与上面的 LibraryF 重复实验一样，均使用未加入观测导出的库。若在线和离线的关键帧数量或者描述符不同，请记录差异，不应用这一脚本强行配对。

### 位姿坐标系的影响

可单独运行旋转、平移、尺度与反射的合成检查。下面第二条命令仅在内存中比较索引的轨迹，依次报告保存坐标、各自首帧坐标以及经最佳刚体配准后的统计。点云和索引始终只读。

```bash
python3 -B online/trajectory_shape.py
args=()
for s in building3 building2 grass2 building1
do
    args+=("$s" "$RUN/reference_${s}/slam/data/capture" \
               "$RUN/candidate_${s}/slam/data/capture")
done
python3 -B online/trajectory_shape.py "$RUN/shapes.json" "${args[@]}"
```

两版的关键帧描述符须对齐。对照数据的第一帧相对旋转由四元数内积的绝对值计算。刚体拟合对全部对应位姿的位置做最小二乘，限制旋转行列式为正，禁用缩放。另比较相隔 1、10、50 帧的两点直线距离，计算不同轨迹上相同两点距离的绝对差。后两种比较用于解释整体旋转和平移对数据的影响，不改变主表中的任何结果。

## 5. 从原始结果画同尺度图

以下命令从刚才两次在线输出中读取实测数据。请先确认已为两方同时开启观测导出，且第 3 节的 `visits.json` 与两方 `outline.json` 已生成。画图使用 Matplotlib。若在另一台机器绘图，可以只把两份工具输入目录和报告复制到自己的离线工作区，不要将传感器数据上传为源码。

```bash
for role in reference candidate
do
    python3 -B "$KIT/tools/plot_inputs.py" "$KIT" "$RUN/pcd_points" \
        "$RUN/${role}_library" "$RUN/plot_inputs/$role"
done
python3 -B "$KIT/tools/plot_comparison.py" "$KIT" \
    "$RUN/plot_inputs/reference" "$RUN/plot_inputs/candidate" \
    "$RUN/visits.json" "$RUN/figures" 132
```

使用同一份地图校验值核对所有坐标，使用同一份观测校验值核对每个时间窗。两组图采用相同横纵坐标范围和绘制参数。弯道图不筛除较厚网格，显示范围之外的点若存在，会标注数量。统计中用于衡量分层的公共网格另有筛选条件，请勿用图上颜色代替数值。
