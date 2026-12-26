# GELLO 零偏置 S-R-S 改件（适配天链标准版 TCB705 + V2 控制器）

本项目基于 [`wuphilipp/gello_mechanical/franka_fr3`](https://github.com/wuphilipp/gello_mechanical/tree/main/franka_fr3) 的成熟轴承关节架构，为 **天链 TCB705（标准版 7 轴）** 重新设计了 **3 个零偏置同轴 S-R-S 改件**，其余底座、6903 轴承座、通用转轴与扳机部件 **100% 直接复用 `franka_fr3` 原件**。

<p align="center">
  <img src="renders/gello_vs_tcb705_sync.gif" alt="GELLO vs TCB705 1:1 关节同步演示" width="49%"/>
  <img src="renders/gello_tcb705_demo.gif" alt="GELLO TCB705 单臂 7 轴运动演示" width="49%"/>
</p>
<p align="center">
  <img src="renders/tcb705_custom_parts_blueprint.png" alt="3 个零偏置改件三视图" width="98%"/>
</p>

---

## 一、运动学与尺寸对照（严格零偏置 S-R-S）

天链 TCB705 全 7 轴为纯零偏置 S-R-S 构型（伸直态轴序 `Z–Y–Z–Y–Z–Y–Z`，任意相邻两轴公垂距均为 `0.00 mm`）。本套改件按 **`0.6527×`（`1 : 1.532`）** 等比例缩放，全臂各段与真机严格同构：

| 臂段 | TCB705 真机（URDF） | 等比目标（`0.6527×`） | 本套 GELLO 实测 | 轴偏置 | 对应零件 |
|---|---:|---:|---:|---:|---|
| 基座 → J2 | 243.0 mm | 158.6 mm | ~158 mm | **0.00 mm** | 复用 `01` / `02` / `11`(#1) / `03` |
| 大臂（J2 → J4） | 269.8 mm | 176.1 mm | **176.1 mm** | **0.00 mm** | 复用 `04` / `12`(#1) / `11`(#2) + **`05_TCB705_A34_LINK`** |
| 小臂（J4 → J6） | 229.8 mm | 150.0 mm | **150.0 mm** | **0.00 mm** | 复用 `11`(#3) / `12`(#2) / `07` + **`06_TCB705_A45_LINK`** |
| 腕部（J6 → J7 握柄中心） | 152.8 mm | 99.7 mm | **~100 mm**（J7 舵盘 59.5 mm + 握柄偏移） | **0.00 mm** | **`08_TCB705_A67_CONNECTOR`** + 复用 `20` / `21` |

### 极限行程防干涉验证（B-Rep 实体求交）
- **J4 肘关节全行程 `[-233°, +53°]`（伸直态 `±143°`）**：`06_TCB705` 与 J4 舵机最小间隙 `+3.00 mm`，与 `05_TCB705` 最小间隙 `+0.25 mm`，实体干涉体积 `0.0000 mm³`。
- **J6 腕关节全行程 `[-223°, +43°]`（伸直态 `±133°`）**：`08_TCB705` 与 J6 舵机最小间隙 `+3.00 mm`，与 `07_A56` / `12_BEARING` 全程无干涉，实体干涉体积 `0.0000 mm³`。

---

## 二、目录结构

```text
gello_tcb705/
├── package.xml / CMakeLists.txt      # 标准 ROS 2 功能包描述（可直接 colcon build 在 RViz2 中加载）
├── gello_tcb705_all_stl.zip          # 一键打包的全套 STL 压缩包（可直接发给打印店/导入切片软件）
├── urdf/
│   ├── gello_tcb705.urdf             # ROS 2 版 URDF（package://gello_tcb705/stl/...，与 TCB705 1:1 同轴同限位）
│   └── gello_tcb705_standalone.urdf  # 独立版 URDF（相对路径 ../stl/...，免编译直接拖入 Foxglove/urdf-viz）
├── launch/
│   └── view_gello_tcb705.launch.py   # 一键启动 RViz2 + robot_state_publisher + 关节滑块 GUI
├── rviz/
│   └── gello_tcb705.rviz             # 预配置 RViz2 视图
├── stl/                              # 全套单臂 STL 统一归档（14 必打文件/17件 + 4 可选件）
│   ├── PRINT_LIST.md                 # 逐件打印数量、尺寸、摆放面与耗材清单
│   ├── LICENSE_franka_fr3            # FR3 原件许可声明
│   ├── 00_TABLE_BASE_MOUNT_SINGLE.stl
│   ├── 01_BASE.stl
│   ├── 02_BASE_BEARING.stl
│   ├── 03_A12_CONNECTOR.stl
│   ├── 04_A23_MOTOR_FLANGE.stl
│   ├── 05_TCB705_A34_LINK.stl        # [改件] 替代 05_A34_CORNER_LINK
│   ├── 06_TCB705_A45_LINK.stl        # [改件] 替代 06_A45_CORNER_LINK
│   ├── 07_A56_MOTOR_FLANGE.stl
│   ├── 08_TCB705_A67_CONNECTOR.stl   # [改件] 替代 08_A67_CONNECTOR
│   ├── 11_MOTOR_SHAFT_UNIVERSAL_x3.stl
│   ├── 12_BEARING_UNIVERSAL_x2.stl
│   ├── 20_TRIGGER_BODY.stl
│   ├── 21_TRIGGER_FINGER.stl
│   ├── 23_TRIGGER_STORAGE_45.stl
│   └── optional/                     # 按需打印（22 平放支架、29/30/31 J2 物理扭簧护罩）
├── step/                             # 3 个改件的标准 B-Rep 实体 STEP（支持 SolidWorks/Fusion 360 编辑）
│   ├── 05_TCB705_A34_LINK.step
│   ├── 06_TCB705_A45_LINK.step
│   └── 08_TCB705_A67_CONNECTOR.step
├── cad/
│   ├── build_tcb705_gello.py         # build123d 参数化 CAD 源码（可一键改公差/缩放比）
│   ├── verify_assembly.py            # 干涉扫描与总装渲染验证脚本
│   └── generate_urdf_and_gif.py      # URDF 生成、与 TCB705 运动学核对及 GIF 演示渲染脚本
├── renders/
│   ├── gello_tcb705_demo.gif                  # 单臂 360° 巡览 + 零偏置展开 + 7 轴运动演示 GIF
│   ├── gello_vs_tcb705_sync.gif               # GELLO 主手 vs 真机 TCB705 1:1 关节同步演示 GIF
│   ├── urdf_visual_check.png                  # URDF 4 视角细节核对图
│   ├── tcb705_custom_parts_blueprint.png      # 3 个改件的三视图尺寸图 + 3D 实体渲染
│   └── tcb705_full_assembly_verification.png  # 伸直态 / TCB705 零位门形 / 极限折叠态总装验证
└── README.md
```

---

## 二（续）、URDF 快速可视化

本目录本身就是一个标准 ROS 2 描述包，且额外提供了免编译独立版 URDF，所有 7 个关节名（`joint1`–`joint7`）、旋转轴正负号、门形零位与限位均已校验与 `tl_description/urdf/tcb705.urdf` **1:1 严格一致**（`axis_dot = 1.00000`）：

- **方式一：ROS 2 Humble + RViz2（带 7+1 关节滑块）**
  ```bash
  # 将 gello_tcb705 软链或复制到你的 ROS2 工作空间 src/ 下
  ln -s /path/to/gello_tcb705 ~/ros2_ws/src/gello_tcb705
  cd ~/ros2_ws && colcon build --packages-select gello_tcb705 && source install/setup.bash
  ros2 launch gello_tcb705 view_gello_tcb705.launch.py
  ```
  > 如需由实机 GELLO 的 `/joint_states` 实时驱动模型显示，加参数 `use_gui:=false`。
- **方式二：免 ROS 2 独立可视化**
  - 直接用 `urdf/gello_tcb705_standalone.urdf`（相对路径指向 `../stl/`），支持 **Foxglove Studio**、`urdf-viz`、`yourdfpy`、PyBullet 或在线 URDF Viewer 一键拖入（需同时拖入 `urdf/` 和 `stl/` 目录）。

---

## 三、完整 3D 打印与五金 BOM 清单

### 1. 本仓库新增改件（3 件，替代 FR3 原偏置件）
| 文件 | 数量 | 替代原件 | 体积 |
|---|---:|---|---:|
| `stl/05_TCB705_A34_LINK.stl` | 1 | `05_A34_CORNER_LINK.STL` | 15.5 cm³ |
| `stl/06_TCB705_A45_LINK.stl` | 1 | `06_A45_CORNER_LINK.STL` | 20.7 cm³ |
| `stl/08_TCB705_A67_CONNECTOR.stl` | 1 | `08_A67_CONNECTOR.STL` | 16.2 cm³ |

### 2. 直接复用的 `gello_mechanical/franka_fr3/` 原件
- `00_TABLE_BASE_MOUNT_SINGLE.STL` ×1（桌面底座）
- `01_BASE.STL` ×1
- `02_BASE_BEARING.STL` ×1
- `03_A12_CONNECTOR.STL` ×1
- `04_A23_MOTOR_FLANGE.STL` ×1
- `07_A56_MOTOR_FLANGE.STL` ×1
- `11_MOTOR_SHAFT_UNIVERSAL.STL` ×3（用于 J1、J3、J5）
- `12_BEARING_UNIVERSAL.STL` ×2（用于 J3、J5）
- `20_TRIGGER_BODY.STL` ×1、`21_TRIGGER_FINGER.STL` ×1、`23_TRIGGER_STORAGE_45.STL` ×1
- *(可选，仅当在 J2 装物理扭簧时打印)*：`29_SPRING_GUARD_J2_1.STL` ×2、`30_SPRING_GUARD_J2_2L.STL` ×1、`31_SPRING_GUARD_J2_2R.STL` ×1

> **不需要打印的原 FR3 零件**：`05_A34_CORNER_LINK`、`06_A45_CORNER_LINK`、`08_A67_CONNECTOR`、`09_LIMIT_STOP_BACK`（TCB705 的 J4 为双向对称行程，不能装单向挡块）、`32/33_SPRING_GUARD_J4_*`（J4 改用软件虚拟弹簧或无簧）。

### 3. 电控与标准五金（基本沿用 FR3 BOM）
- **舵机**：`DYNAMIXEL XL330-M288-T` ×7（关节 J1–J7）+ `XL330-M077-T` ×1（夹爪扳机，可选）
- **惰轮法兰**：`FPX330-H101` ×3（用于 J2、J4、J6 背面）
- **主控与供电**：`OpenRB-150`（或 `U2D2 + U2D2 Power Hub`）+ 5V 直流电源 + 360 mm 加长舵机线 ×3（用于 J1–J2、J3–J4、J4–J5）
- **轴承与卡簧**：`6903` 薄壁深沟球轴承（`17×30×7 mm`）×4 + `DIN 472 D30` 孔用卡簧 ×5
- **螺丝**（关键规格）：
  - `M3×12 ISO 10642`（90° 沉头内六角）：9 颗（每根 `11_MOTOR_SHAFT` 输出端 3 颗，对应 `03` / `05_TCB705` / `06_TCB705`）
  - `M2×10 ISO 4762`（圆柱头内六角）：用于 J2/J4/J6 叉耳锁舵盘与 `FPX330-H101`（叉耳厚 `7.30 mm`，旋入深度 `2.7 mm`，绝不顶坏舵机壳）
  - **`M2×8 ISO 10642`（90° 沉头螺丝，4 颗，重要！）**：用于 `05_TCB705_A34_LINK` 顶部 J4 舵机夹持鞍座，沉头后完全齐平于 `28.50 mm` 外宽内，确保 `06_TCB705` 叉耳（内宽 `29.00 mm`）在 J4 `±143°` 极限折叠时不刮蹭螺丝头
  - `M2×8`（XL330 原厂附带）或 `C2.2×13 TX6`：用于 `08_TCB705` 底板锁 J7 舵机（底板留有 2.0 mm 压紧壁 + 3.0 mm 沉孔）及其他 FR3 原件

---

## 四、3D 打印与装配指南

### 推荐切片参数
- **耗材**：PETG 或 PLA+（推荐 PETG，抗蠕变更好）
- **层高 / 壁厚 / 填充**：`0.20 mm` 层高、**4 圈壁厚（Walls ≥ 4）**、`25%~30%` Gyroid 填充
- **推荐摆放面**：
  - `05_TCB705_A34_LINK.stl`：底面（`Z = 0`，轴孔口朝下）直立打印，内部 45° 加强筋自支撑，**几乎无需支撑**（顶板 16 mm 跨距直接桥接或仅局部支撑）。
  - `06_TCB705_A45_LINK.stl`：沿 X/Y 翻转 **180°**（`Z = 44.5 mm` 轴孔顶面贴热床），叉耳垂直朝上，保证 `Ø17.20 mm` 轴孔正圆，仅在叉耳桥接底面加少量树状支撑。
  - `08_TCB705_A67_CONNECTOR.stl`：翻转 **180°**（`Z = 36.0 mm` 电机定位框顶面贴热床），叉耳朝上，仅在电机槽内加少量支撑。
- **攻丝提醒**：与 FR3 原版一致，3 根 `11_MOTOR_SHAFT_UNIVERSAL` 输出端的 3 个 `Ø2.5 mm` 孔请先用 **M3 丝锥手动攻丝**后再拧 `M3×12` 螺丝，防止胀裂。

### 关键装配顺序（防工具死角）
1. **先装 `05_TCB705_A34_LINK` 到 J3 转轴，再装 J4 舵机**：
   - 将 `05_TCB705` 底部 `Ø17.2 mm` 孔套入 J3 的 `11_MOTOR_SHAFT_UNIVERSAL` (#2)；
   - 从 `05_TCB705` 顶部底板预留的 **3 个 `Ø6.4 mm` 垂直工具通孔** 顺次投入 3 颗 `M3×12` 沉头螺丝，直接用 2 mm 内六角扳手垂直拧紧；
   - 再将 J4 `XL330-M288-T` 插入顶部夹持鞍座，用 4 颗 `M2×8 ISO 10642` 沉头螺丝从两侧锁紧。
2. **先装 `06_TCB705_A45_LINK` 到 J5 转轴，再卡到 J4 舵机**：
   - 将 `06_TCB705` 顶孔套入 J5 的 `11_MOTOR_SHAFT_UNIVERSAL` (#3)，直接透过敞开的 `29 mm` 叉耳开口用 2 mm 内六角拧紧 3 颗 `M3×12` 沉头螺丝；
   - 再将 `06_TCB705` 的 J4 叉耳套到 J4 舵盘与 `FPX330-H101` 上，两侧各拧 4 颗 `M2×10 ISO 4762`。
3. **先装 J7 舵机到 `08_TCB705_A67_CONNECTOR`，再卡到 J6 舵机**：
   - 将 J7 `XL330` 放入 `08_TCB705` 顶部定位框（线口朝侧面缺口），从底面拧入 4 颗 `M2×8`（前 2 颗经由 29 mm 叉耳开口拧入，后 2 颗沿左叉耳外侧预留的 `Ø4.8 mm` 垂直避让槽直入拧紧）；
   - 将 `08_TCB705` 卡入 J6 舵盘与 `FPX330-H101` 并锁紧 8 颗 `M2×10`；最后把 `20_TRIGGER_BODY` 锁在 J7 舵盘上。

---

## 五、TCB705 + V2 控制器软件适配要点（必读！）

你当前使用的是 **V2 控制器（老 PC 示教器）**，务必从 `tl_robot_ros2` 拉取 **`V2` 分支**（`git checkout V2`），**切勿使用 `master`（V3）分支**。

### 1. 修改 `gello_hardware.py` 中的关节限位（防上电角度错位）
将 [`franka_gello_state_publisher/gello_hardware.py`](https://github.com/wuphilipp/gello_software/blob/main/ros2/src/franka_gello_state_publisher/franka_gello_state_publisher/gello_hardware.py) 中的 `JOINT_POSITION_LIMITS` 替换为标准版 **TCB705 URDF 真实限位（单位：rad）**：

```python
JOINT_POSITION_LIMITS = np.array(
    [
        [-3.1226,  3.1226],  # J1: -178.9° ~ +178.9°
        [-2.3550,  2.3550],  # J2: -134.9° ~ +134.9°
        [-3.1226,  3.1226],  # J3: -178.9° ~ +178.9°
        [-4.0666,  0.9250],  # J4: -233.0° ~  +53.0° (中心在 -90° = -1.5708)
        [-3.1226,  3.1226],  # J5: -178.9° ~ +178.9°
        [-3.8921,  0.7505],  # J6: -223.0° ~  +43.0° (中心在 -90° = -1.5708)
        [-3.1226,  3.1226],  # J7: -178.9° ~ +178.9°
    ]
)
```

### 2. 零位标定姿态（门形 vs 伸直态）
运行 `get_offsets.py` 标定 `assembly_offsets` 时，推荐二选一：
- **方式 A（伸直态，最好肉眼对齐）**：将 GELLO 7 轴竖直拉成一条直线，传参 `--start-joints 0 0 0 -1.5708 0 -1.5708 0`；
- **方式 B（TCB705 零位门形）**：大臂竖直向上、小臂水平向前折 90°、末端垂直向下折 90°，传参 `--start-joints 0 0 0 0 0 0 0`。

### 3. V2 控制器 ServoJ 单位警告（极易踩坑！）
根据 `tl_robot_ros2` **`V2` 分支**接口说明书实测，V2 各接口的单位**不统一**，写桥接节点时务必做好换算：
- **读取真机状态 `/joint_states`**（`sensor_msgs/JointState`）：**弧度 `rad`**（V2 唯一做了度→弧度换算的接口）
- **开启跟踪 `/tl_driver/open_servoj`**（`tl_ros2_interface/srv/OpenServoJ`）：`vmax` / `amax` / `jmax` 为 **度制**（`°/s`、`°/s²`、`°/s³`），且必须传 **固定 7 元素数组**（建议联调初值 `vmax=[30]*7, amax=[300]*7, jmax=[3000]*7`）
- **发送跟踪位置 `/tl_driver/set_servoj_pos`**（`std_msgs/Float64MultiArray`）：**度制（`°`）**，固定 7 元素（与 V3 的 `rad` 不同！必须把 GELLO 输出的 `rad` 乘以 `180/π` 再发送！）
- **波特率与延迟**：在 YAML 中配 `baudrate: 1000000`、`publishing_rate: 100`，并配置 Linux 串口 `latency_timer=1`，先在 RViz（`ros2 launch tl_description tcb705_description.launch.py`）里核对 7 轴方向与零位无误后再上真机。
