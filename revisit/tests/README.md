# 三项独立模块测试

这里的点、墙面、坡度和运动由确定性的生成器构造。测试不需要 ROS 录包或真实硬件。真实整机验证仍需使用厂方程序。C++ 标准库、Eigen 和编译器的数值细节可能令不同平台的最后几位略有变化。

## 复算

从仓库中的 `revisit/tests` 进入。令 `SRC` 指向已应用主补丁的 Lightning-LM 源码目录。需要支持 C++17 的编译器和 Eigen 3。输出写入新建目录。

```bash
set -eo pipefail
export SRC=/absolute/path/to/patched/source
out=$(mktemp -d)
d="$SRC/src/core/system"
l="$SRC/src/core/lio"
g++ -std=c++17 -O2 -I/usr/include/eigen3 -I"$d" nonrect.cc -o "$out/shapes"
"$out/shapes" > "$out/axes.csv"
sed -e 's/seed=0;seed<5/seed=5;seed<10/g' \
    -e 's/0\.,1\.,2\.5,6\.,15\.,35\./0.,.5,1.5,3.,8.,23./g' nonrect.cc > "$out/extra.cc"
g++ -std=c++17 -O2 -I/usr/include/eigen3 -I"$d" "$out/extra.cc" -o "$out/extra"
"$out/extra" > "$out/axes-extra.csv"
g++ -std=c++17 -O2 -I/usr/include/eigen3 -I"$d" plane_test.cc -o "$out/terrain"
"$out/terrain" > "$out/surface.csv"
g++ -std=c++17 -O2 -I/usr/include/eigen3 -I"$l" continuity_test.cc "$l/resume_scan.cc" -o "$out/continuity"
"$out/continuity" > "$out/motion.csv"
```

## 如何解释

- [方向组](axes.csv)和[更换种子与夹角](axes-extra.csv)各 65 个场景，覆盖单组墙、两组正交与斜交墙，测试多帧墙面模块。原始位置完全准确时，两批共 60 个场景都保留了输入。10 个只有一组长墙的场景也未改动。小幅真实倾斜与模拟航向漂移同时出现时，仍可能把真实倾斜当作漂移，个别位置误差变大。表中的 raw_rms、post_rms 为每个场景所有位姿到已知位置的三维均方根误差，单位米。
- [坡面](surface.csv)共 96 组，局部坡度涵盖 0%、4%、8.5%、16%。带回访偏移的 48 组全部采用修正且各自的相对高度均方根误差下降。无偏移的 24 组和上下分开 3.35 米的 24 组全部保留原始高度。该结果只涉及两次经过的相对高度。
- [扫描恢复](motion.csv)共 100 组。已知姿态正确的 20 组没有改动。两种持续运动下共 40 组均采用了新初值。快速停车的 20 组全部保守保留了输入，未消除初值误差。另有 20 组中断时长低于启动条件，不走重定位分支。这里检查的是一项初始化方法，未运行滤波器、整张地图或控制程序。

## ARM64 的局部检查

同一套测试还用 AArch64 GCC 13.2 做了静态编译，在 QEMU 8.2 用户态运行。通用模块使用 Eigen 头文件。没有在模拟器中运行整套 ROS、点云库、在线线程或硬件驱动，不以模拟耗时推断机载速度。上述 g++ 命令可在装有合适交叉工具链时换成 `aarch64-linux-gnu-g++ -static`，随后用 `qemu-aarch64-static` 启动对应的目标文件。

在各端重新生成的场景里，100 个局部恢复和 96 个坡度测试的采用判断一致。斜墙 65 组中有 1 个判断不同，发生在带模拟漂移、偏离正交 1° 的场景。跨平台生成输入本身也有小差别，不能要求浮点结果逐位相同。[逐项差异摘要](arm-check.json)

另做了相同输入对照。用[长墙探针](planes_test.cpp)和[坡度探针](grade_probe.cpp)读取同一份 views.xyzbin，各自对比桌面本机与 AArch64 模拟。入选的是两份 PR 10 相关观测、一份 PR 13 观测和两份不同室外、室内观测。5 份输入 × 2 个求解器共 10 次启用或跳过的决定都一致。实际执行修正的 6 项，逐分量数值最大差小于 1e-9。[数据指纹与分量差](same-input-arch.json)

探针编译命令和 nonrect.cc 一样，改用对应 .cpp 文件。运行目录下按 `readback/<标签>/maps/views.xyzbin` 存放测量版记录。依次传入标签、输出文件名。未触发几何修正时输出文件为空。上面几个标签的输入分别来自 PR 10、此前的 PR 10 组合试验、PR 13 及组合试验的其他场地。探针只单独检测几何模块，和完整版本测试分开。
