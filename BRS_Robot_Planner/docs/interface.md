# 统一接口与坐标约定

## 调用和单位

原生 API 为 `nlohmann::json pocket_planner::plan(const nlohmann::json& request, const std::string& method)`，其中 `method` 只能为 `BRS` 或 `HA`。ROS 服务类型为 `pocket_planner_msgs/PlanPath`：

```text
string request_json
---
string response_json
```

JSON 和消息均使用米、弧度、秒；曲率单位为 m⁻¹。二维 `x,y,yaw` 指后轴中心位置及车头朝向。`frame_id` 是所有输入和输出的共同平面坐标系，节点不自动查询 TF，也不转换经纬度。

## 请求 schema_version 1

```json
{
  "schema_version": 1,
  "frame_id": "map",
  "workspace": [[0,0],[2.5,0],[2.5,4.5],[0,4.5]],
  "obstacles": [],
  "start": [1.25,1.0,1.5707963267948966],
  "goal": [1.25,0.5,1.5707963267948966],
  "vehicle": {
    "wheelbase": 0.143,
    "front_from_rear_axle": 0.179,
    "rear_from_rear_axle": 0.032,
    "width": 0.191,
    "max_steering_angle": 0.3491
  },
  "planning": {
    "sample_spacing": 0.01,
    "safety_margin": 0.01,
    "collision_step": 0.005,
    "terminal_reverse_distance": 0.20,
    "time_limit": 10.0
  }
}
```

`workspace` 必须是凸的简单多边形；`obstacles` 为可凸或可凹的简单多边形列表，不表示带孔区域。每个多边形至少三个有效顶点，按边界顺序给出；顺时针输入会在内部翻转，末尾重复首点可省略或保留。坐标均为世界坐标。自交、零长度边及退化多边形会被拒绝。

车体相对后轴中心的实体矩形为 `[-rear_from_rear_axle, front_from_rear_axle] × [-width/2,width/2]`。`safety_margin` 用于四侧规划缓冲，作用于所有方法；它不是车身实测尺寸。最大曲率由 `tan(max_steering_angle)/wheelbase` 决定。

`terminal_reverse_distance` 要求最后沿目标朝向直线倒车进入目标，不仅要求路径终点接近目标。`sample_spacing` 是输出等里程间距的上限；`collision_step` 控制内部几何复核，二者用途不同。`time_limit` 是一次原生规划查询的预算。

上例0.01 m缓冲、0.20 m末端倒车距离及采样设置是接口示例值，尚未作为实车标定结果；上车前填写经确认的共同配置。车辆尺寸和0.3491 rad规划转角来自所给小车材料。控制器0.60 rad转角限幅不是规划转角，不能替换上述输入。

## 响应

正常解析后的响应包括 `success,status,method,frame_id,planning_time,length,sample_spacing_actual,samples,events,pieces,environment`；方法还可返回诊断字段。ROS包装附加 `ros_sequence`，与消息 `Header.seq` 对应。失败响应的 `success=false`，几何数组为空，不得继续执行旧路径。

- `samples[i]`：`s,x,y,yaw,kappa,direction`。
- `events[j]`：`s,x,y,yaw,gear_before,gear_after,kappa_before,kappa_after,type`。
- `pieces[k]`：`length,kappa_start,kappa_end,direction`。
- `environment`：几何输入成功解析后提供；非法JSON或提前拒绝的请求可能不含此字段。本次请求的 `workspace,obstacles,start,goal,vehicle`。保存完整响应即可保留布局和路径的对应关系。
- `planning_time`：核心返回的计算耗时；ROS消息发布、传输和绘图不在其中。

`direction=+1` 表示前进、`-1` 表示倒车，绝不是 m/s。累计里程 `s` 沿整条执行路径单调增加。`kappa=tan(delta)/wheelbase` 为物理转向曲率；倒车并不更换其符号约定：

```text
dx/ds = direction * cos(yaw)
dy/ds = direction * sin(yaw)
dyaw/ds = direction * kappa
```

每个 piece 的曲率随自身无符号里程线性变化。BRS使用连续曲率曲段；HA*的圆弧接口可能出现曲率跳变，仍按原搜索结果输出，不作平滑。

## 等里程样本与精确事件

成功路径总长为 L 时，核心令 `N=ceil(L/sample_spacing)`、`ds=L/N`，输出从0到L的N+1个等里程样本。实际弧长间距为 `sample_spacing_actual`，不大于请求上限。曲线上的相邻点欧氏直线距离不必完全相同。事件另存精确里程，不插入 `samples` 破坏等距。

如果一个等距样本恰好位于内部事件，`direction,kappa` 取后段右侧值；终点取末段左侧值。事件保存两侧值，是控制器判断接口动作的依据。事件类型为：

| type | 含义 |
|---|---|
| `gear_change` | 前进与倒车换向 |
| `curvature_jump` | 同向曲率跳变，需要转向过渡 |
| `gear_and_curvature_jump` | 换向及转向变化在同一位置发生 |
| `initial_steering` | 起点静止转向至首段转角 |
| `terminal_steering` | 终点静止转向恢复终端约定 |

当前接口不提供速度轨迹或事件等待时长。跟踪器应在事件处精确结束当前运动段，停车完成所需换向/转向后再启动下一段。不能让纯追踪预瞄直接跨过事件，也不能在事件两侧对方向、曲率或速度作直线插值。HA*曲率跳变若以停车打轮方式执行，其实际等待时间由车辆执行模块记录。

## ROS消息一致性

`planned_path` 为一个完整 `PlannedPath` 消息，同时携带等距样本、精确事件、曲段和完整JSON，控制接入优先订阅它或读取服务结果。不可用独立方向数组按“最近一次消息”拼接位置。

`nav_msgs/Path` 只有Header和PoseStamped数组，没有曲率、方向、速度或事件字段；此处仅供RViz。它的显示副本额外插入精确事件位置，因此该RViz副本不再是等里程序列；完整消息中的 `samples` 仍严格保持均匀弧长序列。所有PoseStamped使用同一发布时刻，该时间戳不是预计到达时刻。标准Path与完整结果可用相同Header.seq关联，但控制器不应等待多个话题拼出完整路径。

每次失败会发布 `success=false` 的完整消息以及空的RViz Path，替换旧latched结果。节点使用单线程回调；连续请求串行处理。服务传输成功只表示响应已返回，仍须检查JSON中的 `success`。

官方定义参考：
- [nav_msgs/Path](https://raw.githubusercontent.com/ros/common_msgs/noetic-devel/nav_msgs/msg/Path.msg)
- [catkin消息与服务构建](https://raw.githubusercontent.com/ros/catkin/noetic-devel/doc/howto/format2/building_msgs.rst)

## 可选搜索参数

以下参数均在 `planning` 内；`brs` 和 `ha` 是各自子对象。设实际最小半径 `R=wheelbase/tan(max_steering_angle)`，`q=R/15`，则默认长度按车辆转弯半径缩放。输入、输出中的长度仍为米，核心内部归一化不会改变返回坐标。除明确带 `degrees` 的两个入口阈值外，角度均为弧度。

| planning 字段 | 默认值/含义 |
|---|---|
| `return_reserve` | `min(0.2,0.1*time_limit)` s，用于结束搜索后整理输出；必须小于总预算 |
| `position_tolerance, heading_tolerance` | `1e-6` m、`1e-7` rad，规划数值端点容差 |
| `heuristic_resolution` | `q` m，启发式网格 |
| `max_grid_cells, max_search_nodes` | 1000000、150000 |
| `max_output_samples` | 1000000，限制输出样本数量 |
| `event_curvature_tolerance` | `1e-8` m⁻¹，判断需要输出的转向跳变 |
| `selection_reverse_weight` | 1.35，完整几何候选的倒车长度权重 |
| `selection_gear_penalty` | `5q` m等效几何代价 |
| `selection_steering_weight` | `2q`，完整候选转向变化的几何权重 |

本几何接口按加权几何长度选择完整候选，`selection_cost` 不是论文中包含配速及额外停车的执行时间代价。调用方自行配置速度后才能统计执行时间，两种方法应采用同一配速/执行程序。

| planning.brs 字段 | 默认值 |
|---|---|
| `primitive_lengths, prefix_lengths` | 各为 `[4q,8q,12q]` m |
| `direct_ramps` | `[4q,8q]` m |
| `direct_radius_factors` | `[1,1.3,1.7]`，不得小于1 |
| `primitive_ramp, xy_resolution` | `q` m、`q` m |
| `yaw_resolution` | `5*pi/180` rad；核心对齐为整数个周向单元 |
| `shot_interval, reverse_weight` | 10、1.35 |
| `direct_candidate_limit, candidate_limit` | 3、30 |
| `selection_seconds` | 0.5 s |
| `small_search_seconds, medium_search_seconds` | 0.25、0.10 s |
| `small_angle_degrees, medium_angle_degrees` | 45、135，单位为度 |
| `prefix_depth, prefix_state_limit, maximum_cusps` | 2、128、3 |
| `levels, child_levels` | 3、1 |

| planning.ha 字段 | 默认值 |
|---|---|
| `xy_resolution, yaw_resolution` | `q` m、`5*pi/180` rad |
| `primitive_length, shot_interval` | `3q` m、5 |
| `steering_fractions` | `[-1,-0.5,0,0.5,1]`，范围[-1,1] |
| `reverse_weight` | 2 |
| `gear_penalty, steering_change_weight` | `10q`、`4q`，几何搜索权重 |

几何输入错误、尺寸/分辨率非法或多边形自交返回 `invalid_request`；缓冲后的起点/终点车身不可行分别返回 `invalid_start/invalid_goal`；预算用尽返回 `timeout`，有限搜索未找到路径返回 `no_path`。均需检查 `success=false`，不能将“没找到”直接解释为连续空间中无解。
