# 在固定的上游版本复现

本目录是完整仓库的一部分。底层测量工具沿用[初版](../REPLAY.md)及[立面修正版](../refinement/REPRODUCE.md)。`assemble.py` 会生成独立的工作副本。不要在前两版补丁上再叠加本版补丁。

## 1. 干净源码、运行环境与录制目录

在 Ubuntu 22.04、ROS 2 Humble、GCC 11、Eigen 3、PCL 1.12 的 x86_64 环境做离线复核。依赖及构建前准备参照[上游说明](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/tree/9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf)。分析需要 Python 3.10 或以上、NumPy、SciPy 和 Matplotlib。将原厂[公开录制](https://drive.google.com/drive/folders/12alT4TuZwYC_xWUrex2quWOoMKXzpbQ2?usp=drive_link)放在独立目录中。每个目录保留原始 `metadata.yaml` 与相应的单个 SQLite 录制文件。

| 子目录 | 录制文件 | 类型 |
|---|---|---|
| `library` | `libraryf_0.db3` | M20 Pro |
| `office` | `lidar_data_bag_0.db3` | M20 Pro |
| `building1` | `building1_0.db3` | Livox Mid360 |
| `building2` | `building2_0.db3` | Livox Mid360 |
| `building3` | `building3_0.db3` | Livox Mid360 |
| `grass2` | `grass2_0.db3` | Livox Mid360 |

从本分支的仓库根目录开始，把 `BAGS` 改为自己的录制根目录。校验脚本只核对字节和计算结果。运行环境仍由复测者独立配置。

```bash
set -e
sha256sum -c SHA256SUMS
(cd refinement && sha256sum -c SHA256SUMS)
(cd surface && sha256sum -c SHA256SUMS)
export RUN="$(mktemp -d)"
export BAGS=/path/to/recordings
export KIT="$RUN/kit"
export PIN=9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf
python3 -B surface/assemble.py "$KIT"
(cd "$KIT" && sha256sum -c SHA256SUMS)
git clone https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics.git "$RUN/base"
git -C "$RUN/base" switch --detach "$PIN"
git -C "$RUN/base" worktree add --detach "$RUN/new" "$PIN"
git -C "$RUN/new" apply --check "$KIT/mapping.patch"
git -C "$RUN/new" apply "$KIT/mapping.patch"
```

## 2. 独立的几何单元测试和合成场景

这部分不需要真实录制。`structural_test.cpp` 使用断言，请不要开启 `NDEBUG`。`guard_probe.cpp` 的输入只有生成的测量与带误差的轨迹，真值保留给后面的统计。首次执行保留生成器种子。

```bash
g++ -O2 -std=c++17 -I"$RUN/new/src" -I/usr/include/eigen3 \
    "$KIT/tools/structural_test.cpp" -o "$RUN/structure"
"$RUN/structure"
g++ -O2 -std=c++17 -I"$RUN/new/src" -I/usr/include/eigen3 \
    "$KIT/tools/guard_probe.cpp" -o "$RUN/probe"
python3 -B "$KIT/tools/street_hold.py" make "$RUN/generated"
for i in $(seq 0 49)
do
    "$RUN/probe" "$RUN/generated/cloud$i.bin" "$RUN/generated/result$i.dat"
done
python3 -B "$KIT/tools/street_hold.py" grade "$RUN/generated"
g++ -O2 -std=c++17 -I"$RUN/new/src/core/system" -I/usr/include/eigen3 \
    "$KIT/tools/slope_synthetic.cpp" -o "$RUN/slope"
"$RUN/slope" 487101 12 > "$RUN/terrain.csv"
python3 -B "$KIT/tools/review.py" surface "$RUN/terrain.csv" "$RUN/terrain-summary.csv"
```

最后一组设置含 16 类、每类 12 条合成路径。`absolute` 对应高度均方根偏差，`pair` 对应两圈同索引帧的相对偏差。`cloud` 用扫描中心周围半径 4 米的均匀圆盘近似高度误差，同时考虑平移与小角度倾斜，未给算法提供真值。可以更换种子重做独立对照。不同标准库的随机分布实现会有差异。

## 3. 完整录制的两组离线测试

对照组和候选组使用相同的诊断工具。`viewsOnly.patch` 在地图和地点索引写完后额外导出观测，供同一时间窗口和格网统计。候选算法本身不依赖这些记录。两组均不读 `/tf` 作定位真值。建图和定位的外部可视化关闭。

```bash
for tree in base new
do
    git -C "$RUN/$tree" apply --check "$KIT/viewsOnly.patch"
    git -C "$RUN/$tree" apply "$KIT/viewsOnly.patch"
    (
        cd "$RUN/$tree"
        source /opt/ros/humble/setup.bash
        CMAKE_BUILD_PARALLEL_LEVEL=1 bash scripts/build.sh
    )
done
g++ -std=c++17 -O2 "$KIT/tools/pcd_points.cc" \
    $(pkg-config --cflags --libs pcl_io) -o "$RUN/pcd_points"
export OUT="$RUN/observed"
for scene in library office building1 building2 building3 grass2
do
    for tree in base new
    do
        (
            cd "$RUN/$tree"
            source /opt/ros/humble/setup.bash
            source scripts/setup.bash
            mode=original
            if [ "$tree" = new ]; then mode=candidate; fi
            python3 -B "$KIT/tools/replay.py" --bag "$scene" --build "$mode" \
                --recording "$BAGS/$scene" --out "$OUT" --extractor "$RUN/pcd_points"
        )
    done
done
python3 -B "$KIT/tools/report.py" "$OUT"
python3 -B "$KIT/tools/review.py" replay "$OUT" "$RUN/runs.csv"
```

只复核主图时，循环中可只选 `library`，两组必须都跑。原始数据量大，建图、定位和保存观测还要预留额外空间。输入指纹在合并后的 `inputs.json`。表中每组时间为单次测量，机器、缓存、其他并行负载和是否记录观测都会影响时间。直接使用已构建的可执行文件时，先在各自独立的环境加载对应库，再给 `replay.py` 增加 `--bin` 参数，指向该版两个离线程序所在的目录。

同一录制用于建图和定位。回放检查要求消息完整、有效结果覆盖率不低于 99%、时间不倒退、最长间隔不超过 1 秒、地图内容不被改写。这个门槛是本项目的离线检查设置，未获得厂方认可的实机判据。去掉观测记录器复测时，请另建干净源码树，仅给候选应用 `mapping.patch`。输出到新目录，跳过依赖观测文件的 `report.py`，仍可比较位姿和地图校验值以及定位覆盖率。

本地直接构建 Release 版本，未构建 RViz 插件。原版和新版本均出现过链接器关于 TBB 2 和 TBB 12 共存的提示。换到其他 ROS 或 ARM 环境时，需先复核外部库与传感器配置。本流程没有固件部署、网络接入或硬件控制步骤。
