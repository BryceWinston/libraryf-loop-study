# 从原始包复现

目标环境为 x86_64 Linux、Ubuntu 22.04、ROS 2 Humble、GCC 11 和 PCL 1.12。参考[上游构建说明](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/blob/9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf/README.md)，先备齐构建工具、ROS 2、Pangolin 以及相应依赖。分析需要 Python 3.10 或更新版本、NumPy 和 Matplotlib。几何检查还需 Eigen 3。

## 1. 输入与目录

从[上游数据入口](https://drive.google.com/drive/folders/12alT4TuZwYC_xWUrex2quWOoMKXzpbQ2?usp=drive_link)取得 M20 Pro LibraryF、M20 Pro Office 和 Livox Mid360 Building 3。见[上游数据说明](https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics/tree/0d38bbc14a7c32507a3eaf61ee5ad6140f316160)。每个子目录放原始 metadata.yaml 和一份 DB3。下列命令使用一份新建的工作目录。运行前将 BAGS 改为实际数据根目录。发布包里的 public-metadata.yaml 只是 LibraryF 统计窗口用的起始时刻，不能代替完整原始 metadata.yaml。

```text
BAGS/
    library/metadata.yaml
    library/libraryf_0.db3
    office/metadata.yaml
    office/lidar_data_bag_0.db3
    building3/metadata.yaml
    building3/building3_0.db3
```

目录名由复现脚本使用，算法里不读取这些名字。数据的字节数、SHA-256 与消息数在 [inputs.json](inputs.json)。脚本会核对原始 DB3。为了运行 ROS 2 rosbag 读取器，可在本机使用具备读写权限的独立工作副本。保留原件。

## 2. 两个干净的源码副本

从本仓库根目录执行。若只希望使用算法，给上游应用 mapping.patch 即可。下方测量流程会给两套源码都加上 viewsOnly.patch。它在写出原始 PCD 和 places.bin 后按环境变量另存一份未改动的观测，供检查两次通过的差异。不开启时不会写观测文件。

```bash
set -e
export KIT="$PWD"
sha256sum -c "$KIT/SHA256SUMS"
export RUN="$(mktemp -d)"
export BAGS=/path/to/recordings
export PIN=9eb9f9381ca5aea8d3d0008a3ca94e6265c9ecbf
git clone https://github.com/DeepRoboticsLab/lightning-lm-deep-robotics.git "$RUN/base"
git -C "$RUN/base" switch --detach "$PIN"
git -C "$RUN/base" worktree add --detach "$RUN/new" "$PIN"
git -C "$RUN/new" apply --check "$KIT/mapping.patch"
git -C "$RUN/new" apply "$KIT/mapping.patch"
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
printf 'Run directory %s\n' "$RUN"
```

上面使用上游的完整安装入口。实验时采用相同的 CMake Release 估计器与离线可执行目标，在两侧都不构建工作站 RViz 显示插件，单线程编译。若已有单独的编译目录，tools/replay.py 接受 `--bin` 指向同时有 run_slam_offline 和 run_loc_offline 的目录。须先在独立终端中加载对应 ROS 环境及该版本的共享库路径，避免两个编译目录混用。实验时使用这个直接二进制入口。

## 3. 几何单元检查与 PCD 读取器

```bash
g++ -std=c++17 -O2 -I"$RUN/new/src" -I/usr/include/eigen3 \
  "$KIT/tools/structural_test.cpp" -o "$RUN/structure"
"$RUN/structure"
g++ -std=c++17 -O2 "$KIT/tools/pcd_points.cc" \
  $(pkg-config --cflags --libs pcl_io) -o "$RUN/pcd_points"
```

合成检查包含 13°、44°、−63° 三个朝向、非正方形场地与起伏路径。只有存在两组足够强的墙面及重访证据时才允许调整。测试独立于指定记录。不要在单元检查中使用 NDEBUG。

## 4. 离线建图和定位

以下每个循环都在新子 shell 中加载自己的库。定位直接读取上一步生成的地图和同一份录制，各自输出到全新的目录。程序不会连接机器人。请在没有真实机器人接入的工作站环境下复现。若只核查两处指定区域，可先只运行 library。若一次运行中断，改用新的输出目录，不要复用不完整的结果。

```bash
export OUT="$RUN/experiment"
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
      python3 -B "$KIT/tools/replay.py" --build "$mode" --bag "$scene" \
        --recording "$BAGS/$scene" --out "$OUT" --extractor "$RUN/pcd_points"
    )
  done
done
```

每次运行会记录输入计数、地图和索引摘要、位姿、耗时以及定位回放。回放通过条件为输入数量一致、地图文件摘要没有变化、有效定位占比不低于 99%、输出数量相符、时间无倒退且最长间隔不超过一秒。这些是本仓库内部的功能检查条件，官方实机验收标准由主办方决定。

- 保持 with_ui、with_2dui、with_g2p5 和 pub_tf 关闭，with_height 和 force_2d 关闭。M20 新参数对建图和定位同时生效。
- 如果系统资源不足，优先减小编译并行数，分开运行各组。实验机用单个逻辑核绑定每个离线程序，OMP_NUM_THREADS、OMP_THREAD_LIMIT、OPENBLAS_NUM_THREADS 为 1。实验脚本每次运行结束后按单进程记录峰值常驻内存，复现脚本汇报实际运行时间。
- 两个源码版本必须使用不同地图目录。C++ 数值运算、编译版本、并行线程和传感器时间戳处理都可能影响边界处的回环判断。以复现结果为准，不要求不同计算机的 PCD 二进制完全一致。

## 5. 数字和对照图

```bash
python3 -B "$KIT/tools/report.py" "$OUT"
```

统计与图片输出到 `$OUT/report`。原始计算仍保存在 `$OUT/measured`。检查时先看两张图中的位置和比例是否相同，再看各个网格的有效样本数及高度差、各高程带的墙面结果。没有为候选重选边界。所有区域与高度带、取样范围和测量阈值均在 [library-compare.json](library-compare.json)。

## 6. 对照记录怎么读

- 原始版是 LibraryAX、OfficeA、MidA，候选是 LibraryKX、OfficeKX、MidKX。旧日志中的 phase12x 是候选程序加输出观察器，并载入与最终参数逐字一致的无界面配置。phase13 是将同一组 M20 配置作为默认值，并移去观察器的发行版本。构建和配置指纹可查 [checks.json](evidence/checks.json) 和 [control.json](evidence/control.json)。
- 用未加观察器的程序复算了两版 LibraryF，以及候选 Office、Building 3，并给原始 Office 加观察器复跑。上述对照里全部 XYZ 与位姿数值相同，附加字段可能导致 PCD 字节不同。若本地复算该项，请从新的干净上游副本重新构建，仅为改动版附加 mapping.patch，省略两边的 viewsOnly.patch，用相同的配置执行 run_slam_offline。无观测版本不能直接计算两次通过的对照数据。
- [replay.csv](evidence/replay.csv)列出六次带定位回放的核心试验。[no-observer.csv](evidence/no-observer.csv)列出发行版本独立重复的 LibraryF 建图、定位。已对原始实验日志使用 tools/replay.py 的两个读取函数复核上述七次运行。完整复现脚本另用 Office 候选从 DB3 重新跑通一次。三张对照图来自固定脚本重新计算，未手工改图。
- 调优用过 LibraryF 和 Office。Building 3 是更换场景与传感器后的检查，同样已公开。最终应在从未用于开发的新录制上复核。未覆盖多层同平面重叠、非直角密集城市、动态人群或长时间在线建图，特别需要检查错误回环、保存时的内存和实时性能。
