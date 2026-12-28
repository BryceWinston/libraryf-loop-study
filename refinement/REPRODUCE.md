# 复现第二种方案

[上游](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/tree/9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf)固定在 `9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf`。请使用本分支的完整仓库。测量代码沿用原发布版，只更换候选分组的名称。第二份补丁独立应用在干净的上游代码中。两份补丁不要叠加。

## 1. 准备工具和数据

环境和数据取得方式见[原发布版复现流程第 1 节](../REPLAY.md)。本地使用 Linux x86_64、ROS 2 Humble、GCC 11、PCL 1.12。将 `BAGS` 改为独立的录制目录，保留完整的 metadata.yaml。分析需要 Python 3.10 或更高版本、NumPy 和 Matplotlib。合成几何检查还需 SciPy、Eigen 3 和可以编译 C++17 的工具链。

从当前分支根目录执行。校验清单只验证文件内容完整性。

```bash
set -e
sha256sum -c SHA256SUMS
(cd refinement && sha256sum -c SHA256SUMS)
export RUN="$(mktemp -d)"
export BAGS=/path/to/recordings
export KIT="$RUN/kit"
python3 -B refinement/make_kit.py "$KIT"
(cd "$KIT" && sha256sum -c SHA256SUMS)
export PIN=9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf
git clone https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics.git "$RUN/base"
git -C "$RUN/base" switch --detach "$PIN"
git -C "$RUN/base" worktree add --detach "$RUN/new" "$PIN"
git -C "$RUN/new" apply --check "$KIT/mapping.patch"
git -C "$RUN/new" apply "$KIT/mapping.patch"
```

补丁使用上游的 `point_filter_num: 6`，关闭 M20 的 `imu_filter`。复测用 [m20-optimized.yaml](m20-optimized.yaml) 另关闭界面和 TF 发布。请保留未修改的上游传感器与坐标系设置。算法和采样选择都在建图前确定。

## 2. 不依赖真实录制的几何检查

下方程序在读取真值文件之前先执行独立的修正过程，输出每帧的平移、航向和倾角变化。合成记录以两个近似矩形圈为主，改变尺度、方向、坡度、缺测、观察方向和轨迹误差。不要使用 `-DNDEBUG` 编译单元检查。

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
```

参考 [50 组输出](evidence/synthetic.json)与[单元检查](evidence/unit.log.txt)。不同编译器、Python 和数值库版本的结果可能略有差异。

## 3. 离线建图与回放

为了比较两次经过同一条路的差异，原版和补丁版都应用同一份观测记录器。它在地图和地点索引写出后另存用于诊断的观测。对照程序不开启原始包的 /tf 真值输入。只在离线环境运行。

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
for scene in library office building3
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
```

使用直接二进制构建时，在独立终端加载各自的共享库，在 replay.py 命令末尾添加 `--bin` 和该版本两个离线可执行文件所在目录。本地使用直接二进制方式，Release 构建，不包含 RViz 插件。报告位于 `$OUT/report`。自动核对建图、定位时的输入计数，定位时还检查输出、时间顺序、最长间隔与地图文件是否被改写。

## 4. 记录和版本

- [运行数据](evidence/runs.json)中，LibraryAX 是上游带记录器的对照，LibraryN6X 是本补丁带记录器的运行。LibraryN6、OfficeN6、OfficeN6B、MidN 是去掉记录器的复核运行。OfficeN6B 重复建图，不重复定位。原始数值标识 phase16 和 phase16x 只是本地构建标签。
- 不带记录器的实验在另一份干净源码中只应用算法补丁，使用相同配置执行离线程序。两边测得相同的关键帧位姿、导出点坐标、全局地图和地点索引。原版 LibraryAX 和本版 LibraryN6 的定位结果来自各自的地图。报告所用的 N6X 地图与 N6 一致。
- 主表对照只涉及两组。另附的[四种设置](evidence/common-four.json)是补充检查。首版 KX 和较密采样的 NX 均采用根目录的 [M20 配置](../config/m20-optimized.yaml)，点采样间隔为 3。KX 使用根目录首版补丁，NX 使用本目录算法。把四组按各自编号放在同一个 `measured` 目录下，可以用原版 tools/visit_metrics.py 配合根目录的 library-compare.json 复算这份交集。各组需要独立运行目录，配置不得和主表混用。
- 没有提交原始录制、点云文件、定位轨迹、绝对目录或用户信息。开发过程中使用过上述录制，尚需主办方使用未见数据检查泛化。
