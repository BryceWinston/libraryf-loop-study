# 复核四个版本

## 只核对已公布的汇总

从本分支的仓库根目录运行 `python3 -B comparison/check_report.py`。需要 Python 3.10 或更高版本，仅用标准库。程序核对本目录文件校验值、录包标识、传感器数量和定位连续性，并用四个角度和边长重算主要楼面指标。这一步不下载或加载原始数据。

## 从原始录制重做

本机环境为 x86-64、Ubuntu 22.04、ROS 2 Humble、PCL 1.12、Eigen 3 和 GCC 11。使用[上游依赖说明](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/tree/9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf)和[六份公开录制的目录约定](../surface/REPRODUCE.md)。分析环境需要 NumPy、SciPy，画图另用 Matplotlib。把 `BAGS` 指向录制父目录的绝对路径，下面包含 `library`、`office`、`grass2`、`building1`、`building2`、`building3`。每个子目录保留原始 metadata.yaml 和单个 db3，不复制原始数据到代码仓库。主楼和弯道的比较只需要 library。

### 1. 准备四个独立源码目录

在本仓库根目录的 Bash 中运行。全程使用离线建图和定位程序，不启动实时节点。建议在隔离容器中生成和复核。

```bash
set -eo pipefail
export REVIEW="$PWD/comparison"
export RUN="$(mktemp -d)"
export KIT="$RUN/kit"
export OUT="$RUN/observed"
export BASE=9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf
export PR10=30852f09cdc5e9df4ce984c6e29e5cb7e7b920e8
python3 -B "$REVIEW/create_kit.py" "$KIT"
(cd "$KIT" && sha256sum -c SHA256SUMS)
git clone https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics.git "$RUN/original"
git -C "$RUN/original" switch --detach "$BASE"
git -C "$RUN/original" fetch --no-tags https://github.com/wjq0825/lightning-lm-deep-robotics.git "$PR10"
git -C "$RUN/original" worktree add --detach "$RUN/candidate" "$BASE"
git -C "$RUN/original" worktree add --detach "$RUN/peer" "$PR10"
git -C "$RUN/original" worktree add --detach "$RUN/paired" "$PR10"
git -C "$RUN/candidate" apply --check "$KIT/mapping.patch"
git -C "$RUN/candidate" apply "$KIT/mapping.patch"
git -C "$RUN/paired" apply --check "$KIT/layer.patch"
git -C "$RUN/paired" apply "$KIT/layer.patch"
```

candidate 是先前已发布的完整路面修正版。peer 保持 wjq0825 公开提交的算法。paired 在相同公开提交上增加 layer.patch。这两个补丁应用的起点不同，不能叠加。增量补丁只改源码和构建清单，不引入录制坐标、检查窗口、地图文件或回放答案。

### 2. 编译并只读导出测量数据

为了能按原时间窗口回访，各版都在保存后额外导出分帧点云。viewsOnly.patch 只提供测量信息。跑主图时由重放脚本设置 LIGHTNING_WRITE_AUDIT。不要把这份测量补丁作为算法改动来评奖。

```bash
for mode in original candidate peer paired
do
    git -C "$RUN/$mode" apply --check "$KIT/viewsOnly.patch"
    git -C "$RUN/$mode" apply "$KIT/viewsOnly.patch"
done
(cd "$RUN/paired" && sha256sum -c "$REVIEW/replay-sources.sha256")
for mode in original candidate peer paired
do
    (
        cd "$RUN/$mode"
        source /opt/ros/humble/setup.bash
        CMAKE_BUILD_PARALLEL_LEVEL=1 bash scripts/build.sh
    )
done
g++ -std=c++17 -O2 "$KIT/tools/pcd_points.cc" $(pkg-config --cflags --libs pcl_io) -o "$RUN/pcd_points"
```

上面的源码清单按 Linux 换行核对。组内开发测试复用了同一版本未改动的对象文件，仅重编主建图入口、激光映射和新增的位姿图求解，再重新链接。测试环境只编译离线命令行目标，未启用界面。在已有单独构建目录时，也能给重放程序传 `--bin` 指向含两个对应离线可执行文件的目录。运行时确认加载匹配的动态库，不能混用两版头文件编译出的定位程序。编译定位时出现过不同 TBB 动态库版本的警告，已在 [README](README.md) 说明。

### 3. 同一原始录包生成四套结果

```bash
: "${BAGS:?Set BAGS to the absolute directory of the public recordings}"
run_case(){
    local edition="$1" area="$2"
    (
        cd "$RUN/$edition"
        source /opt/ros/humble/setup.bash
        source scripts/setup.bash
        export OMP_NUM_THREADS=1 OMP_THREAD_LIMIT=1 OPENBLAS_NUM_THREADS=1
        python3 -Bu "$KIT/tools/replay.py" --bag "$area" --build "$edition" \
             --recording "$BAGS/$area" --out "$OUT" --extractor "$RUN/pcd_points"
    )
}
for mode in original candidate peer paired
do
    run_case "$mode" library
done
python3 -B "$KIT/tools/score_four.py" "$OUT"
```

各版在所选新工作目录下保存原始日志、地图、轨迹和测量数据。已有同名目录时会停止，避免覆盖。比较脚本在数据目录写两个新文件，分别为 pairRead31A.json 和 pairReg31A.json。对照时保留相同的配置和输入散列。第三方原版可能因浮点累加顺序、依赖版本和线程调度而发生数值波动。不能把跨环境逐字节相同作为通用要求。

### 4. 检查五个额外场地和绘图

```bash
for scene in office building1 building2 building3 grass2
do
    run_case paired "$scene"
done
(
    cd "$OUT"
    python3 -B "$KIT/tools/density_grid.py" pairReg31A.json hits.npz
    python3 -B "$KIT/tools/draw_four.py" release hits.npz
)
```

在没有微软雅黑字体的系统中，绘图前将 `CJK_REGULAR`、`CJK_BOLD` 设为本地可用的中文常规和粗体字体文件路径。只做数值验证可以跳过绘图。图中保留三种楼面高度带、原始窗口和刚体配准后的差异。若共同有效网格不足，脚本拒绝绘制该对照。

本次回放只核对单次记录内定位是否持续有效，没有外部定位真值。

### 5. 提取弯道剖面

在第 3 步生成全部四版的 LibraryF 建图结果和配准报告后，原始数据的路径继续使用上文的 `KIT` 和 `OUT`。提取脚本以只读方式使用这四版记录，不需要加载机器人设备。

```bash
python3 -B "$REVIEW/height_windows.py" "$KIT" "$OUT" "$OUT/height-sections.json"
(
    cd "$OUT"
    python3 -B "$REVIEW/plot_section.py" height-sections.json bend
)
```

核对不同主机和版本下的取点数、公共区域和测量范围后再比较数值。图版的轴向、输入时段和累计分布范围针对本次记录。数据超出该范围或存在零高差时，脚本停止，避免在对数坐标上丢点。单独复画已公布的剖面图只需在新的临时目录中运行以下命令。

```bash
python3 -B "$REVIEW/plot_section.py" "$REVIEW/evidence/heightSliceB.json" check
```

回放时间窗、传感器距离、相对高度、点数和低层厚度都来自前面用到的同一份配置。每格至少含 8 个点，来自不止一个关键帧。两次观测中各自第 85 至第 15 百分位的差均不超过 0.28 m。若四个版本的地图取点范围不同，则只在全部版本都具备可比较观测的交集上取剖面。
