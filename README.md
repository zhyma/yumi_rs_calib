# YuMi 固定相机内外参标定

## 命令行菜单

新检出源码后先在标定包目录运行一次 `python3 setup.py build_ext --inplace` 编译本地碰撞检查模块。
使用 colcon 安装时构建过程会编译该模块。需要 C++17、pybind11-dev、libfcl-dev 和 Eigen。

```bash
cd ~/ros2_ws/src/yumi_camera_calibration
source /opt/ros/jazzy/setup.bash
source ~/ros2_ws/install/setup.bash
python3 cam_calib_main.py
```

也可在构建并加载工作空间后执行 `ros2 run yumi_camera_calibration cam_calib_main --root ~/ros2_ws/src/yumi_camera_calibration`。
打开菜单不会启动 ROS 节点或设备。输入 1–4 回车会执行实机操作，0 或 q 退出。
连续标定时按 **1 → 3 → 1 → 4**。内参标定结束时双臂停在相机起点，须先选 1 回到工作初始姿态。

| 选项 | 动作 | 关节目标与条件 |
| --- | --- | --- |
| 1 | 工作初始姿态 | `robot.work_init_rad` 对应 `strap_insertion_main` 选项 2 的 `walk_out_j[-1]` |
| 2 | 机械臂关节标定姿态 | `robot.joint_calib_rad` 对应 `pose_tool_main` 选项 1 最终的 `robot_default_l_low/r_low` |
| 3 | RGB 内参 | 14 轴须先在工作初始姿态，否则提示先选 1。经双臂过渡到 `robot.initial_positions_rad`，采集 40 个姿态，回到相机起点 |
| 4 | RGB 到 world 外参 | 与选项 3 一样，先核对工作初始姿态，再移动到相机起点，采集 35 个姿态并在回位后单独复查三帧 |

四项均在起点检查通过后、双臂运动前闭合左夹爪，即使双臂已在目标处也会执行。
选项 1、2 先用 5 N 向内闭合，确认闭合后发送 0 N 卸力并再次检查开度。
选项 3、4 在工作初始姿态以 5 N 向内闭合，过渡、采样和结束后保持该指令。
若选项 3、4 的初始姿态不符，不向夹爪或机械臂发送指令。程序不发布右夹爪指令。
菜单、自动采样、回位及手动初始化共用 `wrap_the_bear` 中 `j_ctrl.exec()` 对应的双臂 action
`/yumi/joint_traj_pos_controller_both/follow_joint_trajectory`。标定包直接使用控制器，
不加载原项目的关节控制类。双臂各按 1、2、7、3、4、5、6 排列，左臂在前。
菜单过渡从实测位置向目标发送一个零终速终点，未复现原项目的中间路点。
按静止到静止的三次插值估算，时长取最大轴角差乘以 1.5 再除以 0.15 rad/s，
过渡和手动初始化至少 8 秒，自动采样每段至少 2.5 秒。该估计不替代硬件限速。
菜单到位后按关节名核对实测值，默认每轴容差 0.003 rad。只有采集阶段固定右臂目标。

菜单各项都使用同级 `yumi/yumi_description` 的 URDF 限位与 STL 模型。
关节 2 的 URDF 范围约为 −2.504547 至 0.759218 rad，工作初值 −2.4226 rad 在范围内。
本地 FCL 检查非相邻连杆、机身、夹爪行程包围盒及板盒，排除夹爪内部和板安装件之间的接触。
每段至少采样 31 个状态，任一关节相邻采样间隔不超过 0.01 rad，并检查活动部件与 world 地面。
出现干涉时中止，不自动绕障。离散模型无法覆盖采样点之间的全部运动、线缆及其他未建模的环境障碍。

**装板时保持 `robot.board_mounted: true`。** 过渡阶段使用 `robot.transition_box`，须核对装板范围。
当前模型显示选项 2 的终点可能使板与机身相碰，程序会在夹爪动作前拦截。
只有物理拆板后才可将此项设为 `false` 进行选项 1、2 操作，此时禁用采集。
重新装板后须恢复为 `true`。选项 3、4 还使用下述相机话题与原项目的历史相机配置。

## 内参估计与选择

选项 3 用 CameraInfo 初始化 K，利用板角点重新估计焦距、主点与畸变。
每第五个姿态独立留出。其余图像再拆分训练和模型选择集，比较两项径向畸变和五项畸变模型。
当评分相差不超过 0.02 px 时优先简单模型。最终在全部非留出姿态上重拟合，
每张留出图像只求板的位姿。默认训练 RMS 和每张留出图像 RMS 均须在 0.8 px 内。
内参求解不需要手眼变换，自动运动规划仍用初始观测、TF 与历史外参估算视野和碰撞盒。

规划在原先的空间边界内增加角点覆盖。训练集角点的横纵跨度至少各占图像的 30%。
这项检查不能证明画面四角的精度。查看 `result/intrinsics.yaml` 中的 `bounds_px`、
`coverage_xy` 和 `holdout_rms_px`，未经覆盖区域的精度需要额外验证。

选项 4 默认使用 `camera.intrinsics: auto`，在包根目录按文件名时间倒序查找
同相机、图像话题和光学帧且 `quality_passed: true` 的内参。没有该相机的归档时使用 CameraInfo。
有归档但均不匹配或未通过时会中止。可以指定包内文件名、绝对路径或 `camera_info`。
采图时核对分辨率，所用 K、D 与来源写入外参结果。不会更新相机驱动或发布 TF。

相机固定在环境中，ChArUco 板刚性安装在 YuMi 一只手的末端。
板的格数、尺寸和字典均可通过 `board` 配置选择；当前为 **7×5 方格、方格 22 mm、marker 16 mm**。
采集多个姿态，同时估计相机到 robot base 的外参和未知的板到末端安装变换。
当前使用左臂安装标定板，右臂不装 marker，采样期间右臂目标保持不变。
手动模式会初始化双臂。独立自动执行模式从已就位的双臂开始，先闭合左夹爪，再改变左臂目标。

## 自动标定 RGB 到 world

已有相机、TF、关节反馈和双臂控制器运行时，
先让双臂就位到相机采集起点。以下底层命令从源码包目录执行。默认仅采首个姿态、规划并检查路径。
可加 `--kind intrinsics` 改做内参，默认 `--kind extrinsics`。这些命令不包含菜单的工作姿态过渡。
执行模式使用新会话目录。请确认标定板固定可靠，夹爪闭合行程内无障碍物。
需要工作空间的 `yumi_hw` 接口、`/yumi/gripper_states` 和 `/yumi/gripper_l_effort_cmd`。
闭合前核对驱动的 `grasp_force` 与配置一致，调用 `/yumi/yumi_gripper/do_grasp` 指定左夹爪。
该服务在双侧报文中将右侧力字段设为 0 N，避免发送驱动缓存的右侧默认闭合力。
右夹爪有负载时不适用。选项 1、2 随后通过左侧话题卸力。
预览不操作夹爪。独立执行时先核对相机起点，再按 `robot.left_gripper` 发送左夹爪向内 5 N 指令
（YuMi effort 为 `+5.0`）。菜单已在过渡前完成此动作，采集入口不会重复发送。
闭合检查要求连续三次新反馈的开度小于 10 mm 且变化小于 0.3 mm，超时则中止。
反馈只包含开度，无力传感器读数。

```bash
cd ~/ros2_ws/src/yumi_camera_calibration
args=(--config config/calibration.yaml --urdf ../yumi/yumi_description/urdf/yumi.urdf --prior ../wrap_the_bear/config/chest_camera.yaml)
python3 -m yumi_camera_calibration.automatic "${args[@]}" --session data/preview_03
python3 -m yumi_camera_calibration.automatic "${args[@]}" --session data/rgb_run_03 --execute
```

首帧的 14 个关节均须在初始值 0.003 rad 内。双臂控制器要求完整目标，每段右臂均填入
首帧的同一组角度。左臂在起点附近生成 30000 组候选，按 FK、板的预计可见性和空间范围筛选，
外参采集保留起点，其余候选要求板法线与观察射线夹角预计为 15°–45°。
两种任务均按关节距离排序。排序后，外参规划器按 `collection.extrinsic_avoid_left_rad`
识别曾经无法停稳的第 4 个采集姿态。七轴各相差不超过 0.04 rad 时，在同一批合格候选中
选取最接近、与已有姿态不同且第 4 轴偏离原目标至少 0.10 rad 的姿态。检查两侧过渡的可见性，
没有合格替代点时中止。此设置不改变内参路径、起点和回位点，也不放宽静止门限。
每段至少检查 31 个插值状态。板的包围盒由首帧与旧外参估计，
用于本地路径检查，整条路径包含回位段。
在动作完成后，自动采集仅接受 0.8 秒加 `collection.post_stop_delay_s`（当前 2 秒）之后曝光的帧。
另按图像时间戳核验连续 2.5 秒的左臂静止历史（原 0.5 秒加 2 秒），两个时间窗口重叠。
图像、静止窗口或 TF 暂不可用时仅重试采集。失败会中止，可能停在中间姿态。
每个姿态默认取 10 帧，按共同 ID 去除角点离群观测，每个角点至少保留 80%。
整组抖动 RMS 或前后半组漂移超出 0.45 px 时重新采集。
每个姿态只向求解器提交一组均值角点，并用该组均值重新计算 PnP。

`plan.json` 保存规划姿态，`world_base.json` 保存首帧时刻的固定基座 TF。
外参任务回位后在 `return_check/` 单独保存三帧，按 ID 对比首个姿态与每张复查帧的共同角点。
复查帧不参与拟合。若缺帧、共同角点不足或角点位移 RMS 超过
`solver.max_result_rms_px`（默认 2 px），则质量检查失败。旧会话没有
`required_return_frames` 字段，离线求解时沿用原检查。
每第五个姿态留出验证。求解器从新观测独立估计两个未知量，按
`T_world_camera = T_world_base @ T_base_camera` 输出到会话的 `result/calibration.yaml`。
通过全部质量阈值后另写兼容的 `result/chest_camera.yaml`，不会替换现用配置。
对 `data/<会话名>` 下的每次求解，另在本包根目录归档一份完整的 YAML，包括未通过质量检查的结果。
文件名采用 `chest_cam_intrinsics_YYYYMMDD_HHMMSS_微秒时区偏移.yaml` 或
`chest_cam_extrinsics_YYYYMMDD_HHMMSS_微秒时区偏移.yaml`，前缀来自 `camera.name`，时间取结果写入时的本地时间。
先核对 `quality_passed` 再使用。独立会话默认归档到会话内，离线命令可用 `--archive-dir` 指定目录。
在 world、基座或安装方式发生变化后需重新核对。RGB 像素需先用深度和内参反投影为光学系三维点。

## 目录与编程规范

```text
yumi_camera_calibration/
├── .agents/skills/code-comment-standard/
│   ├── SKILL.md                  # 从 wrap_the_bear 原样复制
│   └── references/python.md      # 从 wrap_the_bear 原样复制
├── AGENTS.md
├── cam_calib_main.py             # 主菜单入口
├── config/calibration.yaml       # 板、接口、关节顺序与质量阈值
├── yumi_camera_calibration/
│   ├── console.py                # 菜单分支与起点条件
│   ├── transitions.py            # 双臂过渡与到位检查
│   ├── path_checks.py            # URDF 限位、双臂 FK 与本地 FCL 检查
│   ├── gripper.py                # 左夹爪闭合确认与保持力设置
│   ├── intrinsics.py             # 内参拟合与留出验证
│   ├── results.py                # 归档及内参选择
│   ├── collector.py              # ROS 2 同步、静止检查、图像时刻 TF、capture 服务
│   ├── planning.py               # 基于 URDF 和相机视野选择左臂姿态
│   ├── automatic.py              # 路径检查、自动采样、回位复查和求解
│   ├── initialization.py         # 双臂按保存目标初始化一次
│   ├── board.py                  # ArUco + ChArUco + PnP
│   ├── geometry.py               # 无 ROS 的刚体运算
│   ├── quality.py                # 静止窗口检查
│   ├── dataset.py                # 新会话和原子提交样本
│   ├── solver.py                 # 手眼初始化及双变换联合优化
│   └── offline.py                # 离线求解入口和质量报告
└── tests/                       # 合成图像、数学与初始化 action 替身测试
```

注释规范见 [SKILL.md](.agents/skills/code-comment-standard/SKILL.md) 和
[Python reference](.agents/skills/code-comment-standard/references/python.md)。
新包不修改 `wrap_the_bear` 的程序、TF 或已保存标定。

## 坐标与求解模型

所有 `T_A_B` 均表示 **B → A**，即 `p_A = T_A_B @ p_B`。
平移用 **m**，关节与旋转向量用 **rad**，ROS 四元数顺序是 **xyzw**。

| 符号 | 数据/结果 | 方向 |
| --- | --- | --- |
| `G_i = T_base_ee` | 图像时间戳处的 ROS TF | 末端 → robot base |
| `C_i = T_camera_board` | ChArUco 角点 PnP | 标定板 → 相机 color optical |
| `X = T_base_camera` | 主要输出 | 相机 color optical → robot base |
| `Z = T_ee_board` | 同时估计的未知安装偏移 | 标定板 → 末端 |

每帧满足 `G_i @ Z = X @ C_i`。对 `G_i` 求逆后交给 OpenCV
`calibrateHandEye(..., PARK)` 初始化 `X`，再由
`Z_i = inverse(G_i) @ X @ C_i` 初始化安装偏移。
最后直接在原始角点像素域对 `X`、`Z` 共 12 个自由度进行 `soft_l1` 联合优化。
实现依据：[OpenCV hand-eye API](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html)
及 [ChArUco detection](https://docs.opencv.org/4.x/df/d4a/tutorial_charuco_detection.html)。

相机和板的安装在整个会话中须保持固定。需要绕不同轴转动并改变板在图像中的位置、
距离和倾角；单纯平移或只绕同一轴旋转不能充分确定这两个未知变换。
框架检查旋转分布和联合优化的 Jacobian 条件，并输出逐帧重投影、平移闭环、旋转闭环误差。
默认至少 10 个拟合姿态，实际建议采集 20–30 个分布良好的姿态，并用额外姿态做留出验证。

外参拟合固定采样时实际使用的内参与畸变。
输入应为匹配内参的原始 color 图像；不能把 rectified 图像与原始 `K/D` 混用。
支持 `plumb_bob` 和 `rational_polynomial`；ROI、binning、fisheye 输入需要另外适配。

## ChArUco 选择与待补充配置

编辑 [config/calibration.yaml](config/calibration.yaml)：

- `board.squares_x`、`board.squares_y`：棋盘格方格列数与行数，当前为 `7`、`5`，不是 marker 数或内角点数。
- `board.square_length_m`：棋盘格方格边长，当前为 `0.022`（22 mm）。
- `board.marker_length_m`：ArUco 黑色 marker 外边长，当前为 `0.016`（16 mm），必须小于方格边长。
- `board.dictionary`：OpenCV 完整字典名，当前为 `DICT_5X5_1000`，对应 calib.io 默认的 ChArUco 字典。可选其他受当前 OpenCV 支持且与实物一致的完整字典名。
- `board.start_id`：第一个 ArUco marker 的 ID，当前为 `23`；7×5 板含 17 个 marker，按 OpenCV 板顺序使用连续 ID `23–39`。这不是 ChArUco 内角点 ID，内角点仍编号 `0–23`。旧会话配置缺少此字段时按原先的 `0` 处理。
- `board.legacy_pattern`：与生成实物板时的 OpenCV 图案一致；模板为 `false`。
- `robot.arm`：安装标定板的手臂，当前为 `left`。
- `robot.fixed_arm`：保存的右臂初始化目标，含命名关节、7 个 rad 角度及来源时间戳。仅启动时使用一次，后续不更新目标、不比较右臂姿态。
- `robot.initialization`：现有 `FollowJointTrajectory` action、初始化最短运动时长（当前为 8 秒）及等待超时。
- `robot.initial_positions_rad`：按 `joint_names` 保存左臂实测值和原右臂目标，共 14 个角度（rad）。右臂值须与 `fixed_arm` 一致。
- `robot.planned_positions_rad`：保留字段，自动模式使用首帧重新规划。

calib.io 的界面使用 `AruCo DICT_5X5` 名称，其
[官方 libCalib 文档](https://downloads.calib.io/libcalib/doc/a00093.html)
说明默认 ChArUco 对应 `DICT_5X5_1000`，无需在生成器中额外选择容量。
当前配置为 7 列 × 5 行、22 mm 方格、16 mm marker、Start ID 23。

右臂参考于 **2026-12-11 20:22:02（America/New_York）** 从 `/yumi/joint_states`
读取，发布者为 `/yumi/joint_state_broadcaster`。读取窗口约 0.621 秒、30 帧，
最大关节跨度约 `4.79e-6 rad`。按 `[1, 2, 7, 3, 4, 5, 6]` 保存的角度（rad）为：

```text
[0.0406009778380394, -2.2915003299713135, -2.324500322341919,
 0.5284013748168945, 0.004599451087415218, 0.6579017639160156,
 -0.00009920389129547402]
```

启动手动 collect 入口时，程序等待新鲜 14 轴反馈，读取已保存的双臂初始角度，
向现有双臂控制器发送一次至少 8 秒的初始化轨迹。当前控制器不接受单臂 partial goal，
因此发送完整 14 轴目标，仅在旧配置未填写双臂初值时沿用左臂实时反馈。
收到轨迹成功结果后才允许采样，并清空初始化运动期间的图像与静止窗口缓存。
失败或拒绝时不进入采集，不自动重复运动。
初始化使用安装的 `yumi_description` 做本地检查，实机初始化路径尚未验证。
后续采样只检查左臂静止，不比较、更新或再次发送右臂目标。

14 关节数组明确采用**左臂在前，右臂在后**，每臂按机械链顺序
`[1, 2, 7, 3, 4, 5, 6]`，对应 YAML 的完整 `joint_names`。
修改 `board` 配置即可切换 ChArUco，无需修改检测代码；每次新会话会保存完整配置快照。
计划数组暂不用于运动。
初始化成功后，由操作员改变左臂姿态进行采样。

默认 base 是 `yumi_base_link`，末端是所选手的 `yumi_link_7_l/r`。
相机为 `/chest_cam/color/image_raw`、`/chest_cam/color/camera_info`，
对应 `chest_cam_color_optical_frame`。关节来自 `/yumi/joint_states`。
可修改配置以使用其他相机或末端 frame。

**robot base 和 `world` 不应混为一谈。** 当前 YuMi 默认 URDF 的
`world → yumi_base_link` 固定关节存在 0.1 m 的高度偏移；请以运行中的 TF 为准。
若以后要写入 `wrap_the_bear` 的 `T_world_camera`，应先组合
`T_world_camera = T_world_base @ T_base_camera`，并明确核对 color optical frame。
本工具只生成独立结果，不自动写入旧 YAML，也不发布标定 TF。

## 安装与手动采集

依赖 ROS 2 Jazzy 的 `rclpy`、`tf2_ros`、`message_filters`、`cv_bridge`、
`sensor_msgs`、`std_srvs`、`action_msgs`、`control_msgs`、`trajectory_msgs`、
`builtin_interfaces`，以及 NumPy、SciPy、PyYAML 和带 `aruco` 的 OpenCV。
实现兼容当前环境的 OpenCV 4.6 与较新的 board/detector API；切换 OpenCV 后应核对实物板图案。

```bash
cd ~/ros2_ws
colcon build --packages-select yumi_camera_calibration
source install/setup.bash
```

由操作员另外启动相机、机器人状态反馈和 robot_state_publisher；
本包不会启动设备；手动 collect 入口启动时会执行上述双臂初始化轨迹，不发送夹爪命令。
不要在采样过程中移动相机或改变板的固定方式。

确认配置后，在工作空间根目录启动采集（新建会话目录并执行一次双臂初始化运动）：

```bash
ros2 run yumi_camera_calibration collect \
  --config ~/ros2_ws/src/yumi_camera_calibration/config/calibration.yaml \
  --session ~/ros2_ws/src/yumi_camera_calibration/data/session_001
```

操作员让机械臂到达一个板清晰可见的姿态，静止至少 2.5 秒后，在另一个终端采样：

```bash
ros2 service call /yumi_calibration_collector/capture std_srvs/srv/Trigger '{}'
```

每换一个姿态重复一次。采集对 image、CameraInfo、JointState 作 50 ms 以内的近似同步；
精确读取**图像时间戳**处的 base-to-end-effector TF，不回退到最新 TF。
要求这些源使用同一 ROS 时钟与准确时间戳；时间偏差、陈旧图像、缺少历史 TF、
静止窗口不完整、左臂运动、角点不足或 PnP 误差过大均拒绝采样。
CameraInfo 需要随图像持续发布，而不是仅启动时发送一次。
等待新的同步帧后可重试；同一图像时间戳不能重复保存。
当前采集入口包含初始化运动；对已保存会话的重处理使用下面的离线求解入口。

## 数据格式

```text
data/session_001/
├── config.yaml                  # 采集时的配置快照
└── samples/<uuid>/
    ├── color.png                # 原始颜色内容，无损保存
    ├── detection.png            # 检测角点与坐标轴叠图
    └── sample.json
```

`sample.json` 版本为 `schema_version: 1`，主要字段：

| 字段 | 含义 |
| --- | --- |
| `image_stamp_ns`, `camera_info_stamp_ns`, `joint_state_stamp_ns`, `tf_stamp_ns` | ROS 源时间戳，整数纳秒 |
| `base_frame`, `end_effector_frame`, `camera_frame` | 实际使用的坐标系 |
| `T_base_ee`, `T_camera_board` | 4×4 行矩阵，m |
| `joint_names`, `joint_positions_rad` | YAML 指定顺序的全部 14 关节反馈 |
| `camera_matrix`, `distortion`, `distortion_model`, `image_size_wh` | 此帧的相机模型 |
| `charuco_ids`, `object_points_m`, `image_points_px` | 对应角点 ID、板坐标与图像坐标 |
| `pnp_rms_px`, `stability` | PnP 像素 RMS、左臂窗口最大关节跨度与差分速度；不含右臂姿态检查 |
| `opencv_version` | 检测环境版本 |
| `burst` | 多帧采集的时间戳、共同角点原始坐标、抖动、漂移与剔除计数。PNG、关节和 TF 来自末帧 |

每个样本保留原始 14 轴反馈供追溯；右臂反馈不用于更新目标或采样判定。

JSON 和两张图像在临时目录内完整写好后才原子移入 `samples`。
中断留下的 `.pending_*` 不参加求解；既有会话目录不会被复用或覆盖。
保留整个会话可供离线重处理；当前求解使用已经保存的角点和 PnP，不自动重新检测 PNG。

## 离线求解与检查

```bash
ros2 run yumi_camera_calibration solve \
  ~/ros2_ws/src/yumi_camera_calibration/data/session_001 \
  --output ~/ros2_ws/src/yumi_camera_calibration/results/session_001 \
  --holdout-every 5
```

也可在源码包目录通过 `python3 -m yumi_camera_calibration.offline ...` 运行，
该入口不导入 ROS 或连接硬件。`--holdout-every 5` 把读取顺序中每第 5 个样本留作验证，
其余样本参与拟合；读取顺序按图像时间戳排列。默认 `0` 使用全部姿态。
留出后仍须有至少 10 个拟合样本。

结果写入新的 `calibration.yaml` 和 `report.md`，包括 `T_base_camera`、`T_ee_board`、
拟合/留出数量、逐姿态误差、姿态分布与 Jacobian 诊断。
质量阈值失败时保留报告，`quality_passed: false` 且命令退出码为 2；
退化数据或样本不足直接拒绝求解。阈值是框架初始值，不代表机器人定位精度保证。
当前不自动剔除样本；可根据检测叠图及逐帧报告定位问题并重新采集。
没有计算完整标定不确定度，也没有完成真实镜头、板精度、运动学误差或硬件验证。

## 无硬件验证

在源码包目录执行：

```bash
python3 -m pytest -q
```

覆盖无噪声/含噪声的双未知变换恢复、独立留出姿态、退化姿态拒绝、异常点质量报告、
渲染板检测、静止窗口与丢帧检查，以及会话和输出目录的覆盖保护。
初始化使用内存 action 替身验证双臂保存目标与旧配置兼容性、仅发送一次，以及拒绝/失败后不重试。
另测原预设数值、菜单分支、角点离群与漂移、合成内参恢复和归档选择。
本地模型测试覆盖工作初值、双臂限位及装板干涉。加载 ROS 2 环境后额外验证轨迹消息、超时取消和模拟到位流程。测试不启动 ROS 节点、相机或机器人。

