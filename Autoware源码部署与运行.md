# Autoware 源码部署与运行

> 说明：本文档在 2026-12-03 误删后重建。原文档部分章节（安装明细、报错截图记录）无法逐字还原，
> 这里保留的是经过实测确认的部分。环境相关的操作（apt/CUDA/TensorRT/acados）已完成且不在仓库内，未受影响。

## 一、环境

| 项 | 值 |
|---|---|
| 系统 | WSL2 / Ubuntu 22.04 |
| ROS | Humble |
| 仓库 | `~/ros2/autoware`（main，commit `9bec2e0`） |
| GPU | RTX 5060 Laptop 8 GB |
| CUDA / TensorRT | 12.8 / 10.8.0.43 |
| 内存 | 7.4 GB + `/swapfile` 16 GB（**WSL 重启后要手动 `swapon`**） |
| shell | 非交互 shell **不会**加载 `.bashrc`，见第七节 |

**WSL 重启后需重做两件事**：`sudo swapon /swapfile`、`sudo ip link set dev eth0 mtu 1280`（后者仅在下大文件时必要）。

## 二、源码结构

`src/` 由 `vcs import` 拉取，31 个独立仓库，约 26000 个文件：

```
src/
├── core/            autoware_core(14009) autoware_utils autoware_msgs agnocast ...
│   └── cuda/        autoware_cuda cuda_blackboard negotiated
├── launcher/        autoware_launch(727)
├── universe/        autoware_universe(6586) + external/{eagleye,llh_converter,muSSP,...}
└── sensor_component/ nebula(603) transport_drivers ros2_socketcan ...
```

## 三、数据目录

```
~/ros2/autoware/autoware_data/
├── maps/
│   ├── sample-map-planning/     planning_simulator 用
│   └── sample-map-rosbag/       logging_simulator 用
├── ml_models/                   感知模型（65 文件 / 481 MB）
│   ├── lidar_centerpoint/{base,short_range,sigma,tiny}
│   ├── tensorrt_yolox/
│   ├── traffic_light_fine_detector/
│   ├── traffic_light_classifier/
│   └── image_projection_based_fusion/
└── recordings/bags/sample-rosbag/
```

**上游默认路径是 `$(env HOME)/autoware_data`，本项目改成了工作区内路径。**
改动位置：`src/launcher` 下 **22 个文件、24 处**，把
`$(env HOME)/autoware_data` → `$(env HOME)/ros2/autoware/autoware_data`。
重新 `vcs import` 或 `git checkout` 后需要重做，命令：

```bash
cd ~/ros2/autoware
grep -rlF '$(env HOME)/autoware_data' src/launcher --include='*.xml' --include='*.yaml' \
  | xargs sed -i 's|\$(env HOME)/autoware_data|$(env HOME)/ros2/autoware/autoware_data|g'
```

模型下载源（`huggingface.co` 国内不通，必须走镜像）：

```
https://hf-mirror.com/AutowareFoundation/<仓库名>/resolve/<版本>/<文件路径>
```

## 四、编译

```bash
sudo swapon /swapfile          # WSL 重启后必须重做，否则 OOM
cd ~/ros2/autoware
source /opt/ros/humble/setup.bash
export CMAKE_BUILD_PARALLEL_LEVEL=2

colcon build --symlink-install --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=OFF \
  -DTINYXML2_LIBRARY=/usr/lib/x86_64-linux-gnu/libtinyxml2.so
```

三个参数都不是可选的：

| 参数 | 为什么必须有 |
|---|---|
| `CMAKE_BUILD_PARALLEL_LEVEL=2` | `--parallel-workers` 只管包级并发，每个包内部 make 仍按 `nproc` 全开 → 3 包 × 12 线程 = 36 个 cc1plus，7.5 GB 内存必被 OOM kill（报 `Killed signal terminated program cc1plus`） |
| `-DBUILD_TESTING=OFF` | 测试文件是内存大户，且跑仿真用不到；关掉能省大量内存和时间 |
| `-DTINYXML2_LIBRARY=...` | Humble 的 `tinyxml2_vendor` 缺陷：PCL 先找到 TinyXML2 时 `TINYXML2_LIBRARY` 变成 2 项（`.so` + `.so.9`），vendor 脚本只认 1 项或 4 项，直接 FATAL_ERROR。`autoware_lidar_marker_localizer` 会因此失败 |

`--symlink-install` 让 launcher 里的 XML/YAML 改动直接生效，不用重编。

> 改了 `--cmake-args` 会导致 colcon 判定全部包需重新配置，会多跑一遍约 10 分钟的
> 全量重配置。所以参数最好一次定好，别反复改。

## 五、运行

```bash
cd ~/ros2/autoware
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp   # 必须，理由见第七节
source install/setup.bash
ros2 launch autoware_launch planning_simulator.launch.xml \
  map_path:=$HOME/ros2/autoware/autoware_data/maps/sample-map-planning
```

### RViz 三步

1. `2D Pose Estimate` → 车所在位置，**拖出朝向**
2. `2D Goal Pose` → 目标点，**同样要拖朝向**（只点不拖，朝向为 0，常报 `Goal's footprint exceeds lane!`）
3. `AUTO` → 切自动驾驶

### 命令行替代（不用点 RViz）

| 文件 | 作用 |
|---|---|
| `aw_map_pose.py` | 从 lanelet2 地图算长直道的中心线起点 + 前方 70 m 目标点 |
| `aw_cli.py` | `init` 发位姿 / `goal` 发目标 / `auto` 切自动驾驶 / `watch` 打印状态 |

```bash
python3 aw_map_pose.py                 # 输出 START / GOAL 两行
python3 aw_cli.py init 3639.958 73595.331 -1.443942
python3 aw_cli.py goal 3648.803 73525.892 -1.444012
python3 aw_cli.py auto                 # -> True 表示接管成功
python3 aw_cli.py watch 10
```

正常基线：

```
routing.state  = 2      路线已生成
operation_mode = 2      自动驾驶
motion.state   = 3      行驶中
velocity       = 4.05 m/s
… 到达后 routing.state = 3，自动停车
```

## 六、感知

`logging_simulator` 默认就开感知（`perception:=true`），需要 `ml_models` 齐全：

```bash
ros2 launch autoware_launch logging_simulator.launch.xml \
  map_path:=$HOME/ros2/autoware/autoware_data/maps/sample-map-rosbag \
  vehicle_model:=sample_vehicle sensor_model:=sample_sensor_kit
ros2 bag play ~/ros2/autoware/autoware_data/recordings/bags/sample-rosbag --clock
```

首次启动会用 TensorRT 现场编译引擎（8 个，约 5 分钟），结果缓存在 `ml_models/**/*.engine`，
之后秒起。**删 `.engine` 不影响模型，只是要重编。**

**已知限制（2026-12-02 实测）**：`sample-rosbag` 这份数据在这套版本的 `logging_simulator`
下跑不出感知目标，两个硬伤：

1. **没有相机话题**（只有 3 路 `velodyne_packets` + GNSS/IMU + 车辆状态），红绿灯/相机检测无输入；
2. **时间基准错乱**：点云 header 是 `1585897272`（2020-04-03），而 `/clock` 是 `1614315764`（2021-02-26），
   差 329 天 → centerpoint 每次查 `map→base_link` 都在外推，`Fail to preprocess` 刷屏。

要验证感知，改用 AWSIM（`e2e_simulator.launch.xml` + `awsim_sensor_kit`），它能同时提供
相机、已解码点云和一致的时间基准。

## 七、RMW 必须两端一致（重要）

**现象**：`ros2 topic info` 显示 `Publisher count: 1`，但 `ros2 topic echo` 一条也收不到；
日志里栈自己也报 `/tf has not received`、`/planning/trajectory topic is timeout`。

**原因不是栈坏了，是 RMW 不一致。** `.bashrc` 里的
`export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp` **只在交互式 shell 生效**；用 `bash -lc`/
脚本/定时任务启动会落到默认的 Fast DDS，而栈是 CycloneDDS 起的。两者在 RTPS 层能互相发现
（所以 `topic info` 有发布者），但数据过不来。

**规则：启动栈的 shell 和查询的 shell 必须同一个 RMW**，显式写出来最保险。
Fast DDS 在 WSL 下还会刷 `[RTPS_TRANSPORT_SHM Error] Failed init_port ...`，本身就是共享内存传输失败的信号。

> **栈运行期间千万别 `rm /dev/shm/*`**。删掉已被进程持有的段会让它再也建不出端口，
> 之后只能整栈重启。要清就「先杀干净再清」。

## 八、已知坑

| 现象 | 原因 | 处理 |
|---|---|---|
| `Goal's footprint exceeds lane!` | 目标点不在车道中心线，或朝向没拖 | 用 `aw_map_pose.py` 取中心线坐标 |
| `behavior_planning_container` 段错误 exit -11 | 运行中用 `/initialpose` 瞬移起点，规划器状态错乱 | 改起点要整栈重启，别热跳 |
| `Extrapolation` / 查 TF 失败 | 时钟与消息时间戳不在同一基准 | 见第六节；`--clock` 每次回拨会清 TF buffer |
| `Failed init_port ... open_and_lock_file` | 栈运行期间清过 `/dev/shm` | 先杀进程再清 |
| `topic info` 有发布者但 `echo` 收不到 | 两端 RMW 不一致 | 两边都 export CycloneDDS |
| `agnocast-kmod ... skipped` | WSL 不支持内核模块 | 忽略 |
| 感知栈被 SIGKILL（exit -9） | 内存不够，`/swapfile` 没启用 | `sudo swapon /swapfile` |

## 九、代码误删后的恢复（2026-12-03 实战）

**症状**：`git status` 报 `not a git repository`，但 `.git` 目录还在 —— 因为只剩
`objects/pack`，`HEAD`/`config`/`refs` 被删了。**代码对象还在，能就地恢复。**

主仓库：

```bash
cd ~/ros2/autoware
git init                                     # 补回 HEAD/config/refs
git update-ref refs/heads/main 9bec2e0       # 已知的 tip
git symbolic-ref HEAD refs/heads/main
git reset --hard 9bec2e0
```

子仓库（31 个，同样只剩 pack）：没有 refs 时分支 tip 会以 dangling commit 形式出现，
用 `git fsck` 找出来、按提交时间取最新那个：

```bash
cd <子仓库>
git init -q
for c in $(git fsck --full --no-reflogs 2>/dev/null | awk '/dangling commit/{print $3}'); do
  echo "$(git show -s --format=%ct $c) $c"
done | sort -rn | head -1            # 取时间最大的
git update-ref refs/heads/main <那个SHA>
git symbolic-ref HEAD refs/heads/main
git reset --hard
```

> 注意：**别对已恢复的仓库重跑上面的循环**。一旦 HEAD 指向了某个 commit，它就不再是
> dangling，脚本会退而选中更旧的 tip。要精确还原就显式 `git reset --hard <已知SHA>`。

`cuda_blackboard` 的对象库是空的（0 对象），救不回来，按 `repositories/autoware.repos`
里记的版本重拉：`git clone --branch 0.5.0 https://github.com/autowarefoundation/cuda_blackboard.git`

恢复后**必须重做**的：`build/ install/` 重新编译、`autoware_data` 重下、第三节的 data_path 改写。

## 十、当前这份代码树上的本地改动（2026-12-03）

误删后代码是从残缺的 `.git`（只剩 `objects/pack`）里恢复的，恢复脚本按「最新提交时间」挑版本，
导致部分仓库取到了错误的分支/版本。以下是已经修正并保留的改动，**重新 `vcs import` 后需要重做**：

**1. 按 `repositories/autoware.repos` 的指定 commit 切回的 6 个仓库**

| 仓库 | 目标 | 说明 |
|---|---|---|
| `universe/external/morai_msgs` | `e2e75fc` | 原来取到了文档分支 |
| `universe/external/eagleye` | `575136e` | 该版本支持 ROS 2 Jazzy |
| `universe/external/rtklib_ros_bridge` | `ef09440` | **该版本是 ament**，旧提交是 ROS 1 catkin |
| `sensor_component/external/sensor_component_description` | `03ba094` | |
| `sensor_component/transport_drivers` | `39ebd8a` | |
| `sensor_component/ros2_socketcan` | `e39a814` | |

**2. `core/autoware_core` 从文档分支切回代码提交 `29db97df`**

那个仓库里同时有代码分支和 gh-pages 文档部署分支（提交信息 `Deployed xxx to latest with ProperDocs`），
文档提交更新。误取后会得到一堆 HTML，`common/autoware_agnocast_wrapper` 等 75 个包全部缺失，
表现为 66 个 CMakeLists 报 `Unknown CMake command "autoware_agnocast_wrapper_setup"`。

**3. 忽略两个包（`COLCON_IGNORE`）**

```bash
src/universe/external/llh_converter/COLCON_IGNORE   # ROS 1 catkin，无 ROS 2 版本可用
src/universe/external/eagleye/COLCON_IGNORE         # 只是 exec_depend，不影响编译
```

**4. 删掉一行过时依赖**

`src/universe/autoware_universe/system/autoware_default_adapi_universe/package.xml` 里的
`<depend>tier4_api_msgs</depend>` —— 该包已改名为 `tier4_external_api_msgs`，全仓没有代码引用旧名。

**5. 装了系统库**

```bash
sudo apt install -y libpng++-dev     # nebula_core_decoders 需要
```

