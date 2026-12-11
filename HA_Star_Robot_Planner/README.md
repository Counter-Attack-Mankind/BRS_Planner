# HA* 小车规划器交付包

本包的 ROS 节点为 `ha_star_planner`。下方提供统一接口说明；另一方法的节点在另一个 ZIP 中。两包的地图、车辆尺寸及路径输出协议一致。

## 先试纯 C++

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j
(cd build && ctest --output-on-failure)
# CLI 位于 build/ros/pocket_planner_core/native_sources/
build/ros/pocket_planner_core/native_sources/pocket_planner_cli --method HA --input examples/02_forward_reverse.json --output path.json
```

Ubuntu 20.04 自带 CMake 3.16 时，测试命令使用 `cd build && ctest --output-on-failure`。C++17 编译器和 CMake 足以构建核心；ROS 包另需已安装 Noetic。

`examples/README_布置说明.md` 给出盒子中心、起终点及车头朝向，`example_outputs/` 保存本机原生 C++ 生成的示例路径。`validation/geometry_audit.json` 保存独立积分与 1 mm 采样的全车身复核。没有速度剖面或实测跟踪结果。

# 室内小车几何路径规划接口

本包提供两种原生 C++17 几何规划器及 ROS Noetic 包装：BRS 与 hybrid A* search（HA*）。HA* 为前进/倒车搜索加 Reeds–Shepp 连接，不含 CG、优化或平滑。两者使用相同输入和输出格式，可由同一上层程序切换调用。

程序输出后轴中心路径、物理转向曲率、行驶方向及精确事件。它不配速度、不控制电机、不发布 `/cmd_vel`。实车试验尚未完成；室内四个接口示例和矿区20例图集用于接口检查与布置参考，不是实测结果。

## 文件组成

- `ros/pocket_planner_msgs`：共用消息和 `PlanPath` 服务。
- `ros/pocket_planner_core`：原生核心及 catkin 导出。
- `ros/brs_planner` 或 `ros/ha_star_planner`：方法节点、启动文件和相同室内示例。
- `docs/interface.md`：单位、坐标、JSON、消息、采样及事件语义。
- `docs/integration.md`：动捕与障碍物接入、跟踪器接线和记录要求。
- `ros/tools`：调用工具及构建、接口检查脚本。

两个 ZIP 各自可以使用。合并到同一 catkin 工作空间时，`pocket_planner_msgs` 和 `pocket_planner_core` 各保留一份；不要把两个同名包放进 `src`。两个方法节点分别位于 `/brs` 和 `/ha_star`，可以并存。

## ROS Noetic 构建和启动

在已安装 ROS Noetic 的 Ubuntu 20.04 环境中，将三种包目录复制到工作空间的 `src`。例如 BRS 包为 `pocket_planner_msgs`、`pocket_planner_core`、`brs_planner`。

```bash
source /opt/ros/noetic/setup.bash
cd ~/pocket_ws
catkin_make -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17
source devel/setup.bash
roslaunch brs_planner planner.launch
# 或：
roslaunch ha_star_planner planner.launch
```

启动文件默认计算 `examples/02_forward_reverse.json`，随后保留服务供再次查询。关闭启动计算用 `plan_on_start:=false`；选择自己的文件用 `request_file:=/absolute/path/request.json`。

两个包分别提供：

| 接口 | BRS | HA* |
|---|---|---|
| 服务 | `/brs/plan` | `/ha_star/plan` |
| 完整结果 | `/brs/planned_path` | `/ha_star/planned_path` |
| RViz 路径 | `/brs/path` | `/ha_star/path` |
| RViz 环境 | `/brs/environment` | `/ha_star/environment` |

```bash
python3 ros/tools/call_plan.py request.json --service /brs/plan --out brs_result.json
python3 ros/tools/call_plan.py request.json --service /ha_star/plan --out ha_result.json
```

RViz 中将 Fixed Frame 设为请求的 `frame_id`（默认 `map`），添加 Path 显示并选择对应话题。添加 MarkerArray 显示并选择对应 `environment` 话题，可显示工作区、障碍轮廓和S/G箭头。路径姿态是车头方向，倒车时不会人为翻转180°。完整环境位于服务返回 JSON 的 `environment`，不依赖隐藏地图文件。

## 不经过 ROS 的接入

学生程序可直接包含 `pocket_planner/planner.hpp` 并链接 `pocket_planner_core`：

```cpp
nlohmann::json result = pocket_planner::plan(request, "BRS");
// 同一 request 切换为 "HA" 即使用 HA*。
```

每个核心实例按串行方式调用。核心同时携带 nlohmann/json 公共头，不依赖 MATLAB、Navigation Toolbox、CasADi 或 Ipopt。原生 CLI 的实际参数见包内核心文档；ROS 与原生调用使用相同 JSON 内容。

## 验证状态

已准备消息/服务、XML、Python语法和源文件一致性的静态检查脚本：

```bash
python3 ros/tools/check_ros_contract.py
```

当前制作环境没有 ROS Noetic，未声称已经完成 catkin、ROS 图或 RViz 运行验证。学生可在 Noetic 环境运行 `ros/tools/verify_noetic.sh <workspace>` 完成构建、消息生成与服务检查；也可在ZIP解压后的包根目录执行 `docker build -f ros/Dockerfile.noetic -t pocket-planner-check .`。构建脚本识别包中实际存在的一种或两种包装节点。脚本的成功输出只代表对应软件检查通过，不代表实车测试完成。

源代码中第三方组件沿用各自许可。原创规划器与接口代码的使用、再分发遵循作者授权；包中未另行赋予新的开源许可证。
