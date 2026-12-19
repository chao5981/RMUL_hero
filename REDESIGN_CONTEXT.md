# Uni-Hero 构型改造上下文与方案（2026 赛季老英雄 → 新构型）

> 本文档用于在两台电脑之间同步上下文。它整理了本次构型改造的全部需求、问答结论、最终方案、
> 当前代码基线、需要修改的文件和尚未确定的硬件参数。**开始改代码前请先读完本文件。**
>
> 维护约定：每次有新的澄清或进度，追加到文末“进度与变更记录”，并同步修改对应章节。

---

## 0. 路径与参考

| 项目 | 路径 |
|---|---|
| 本仓库（内层为工程根） | `D:\pip_pull_hero\Uni-Hero-CosBehemoth\Uni-Hero-CosBehemoth` |
| 底盘板工程 | `UniversalChassis\`（STM32F407IGH6，Keil MDK 工程 `UniversalChassis\MDK-ARM\UniversalChassis.uvprojx`） |
| 云台板工程（改名为发射机构板） | `UniversalGimbal\`（STM32F407IGH6，Keil 工程 `UniversalGimbal\MDK-ARM\UniversalGimbal.uvprojx`） |
| 共享配置 | `RobotConfig.h`（两个工程共用） |
| 参考仓库（上一版改过的 NUC 协议、DM4310 MIT 等） | `D:\pip_pull_hero\Uni_BalanceRobot-main\Uni_BalanceRobot-main` |
| 参考仓库 NUC 协议 | `UniversalGimbal\ExHardware\NUC.c` / `NUC.h`（v6.2，0xCC 帧头，CmdId，CRC8/CRC16） |
| 参考仓库 DM4310 | `UniversalGimbal\ExHardware\DM4310.c/.h`（MIT 浮点位置/速度/力矩版本） |
| 参考仓库射击火控 | `UniversalGimbal\Task\ShootingTask.c`（使用 `NUC.FireCtrl.isFireAllowed`） |

当前电脑没有 Keil / arm-none-eabi-gcc，代码修改后无法在本机编译；需要另一台装有 Keil 的电脑编译验证。
两个工程均无 `.git`（不是 Git 仓库），改代码前请自行保留备份。

---

## 1. 当前代码基线（旧构型，改造前）

### 1.1 硬件配置与板级分工

- 四麦轮（M3508 ×4）：底盘板，CAN1，ID 1~4，`DjiMotor_CanID_0x200_List`。
- Yaw（GM6020 ×1）：电机物理接在底盘板 CAN1（ID 1），**但旧代码的 yaw 闭环在云台板**：
  - 云台板 `GimbalTask.c` 用云台板 IMU 的 `Inertial.Yaw` / `Inertial.Gyro` 算 PID，
    再通过 `ChassisBoard_SendYawOutput()`（CAN ID `0x020`）把电流指令发给底盘板；
  - 底盘板 `GimbalBoard_ReceiveYawOutput()` 收到后直接 `Gimbal.MotorYaw.Current.Set` 并输出；
  - 底盘板把 yaw 电机反馈经 `0x021` 回传云台板（`GimbalBoard_SendYawData` / 云台 `ChassisBoard_ReceiveYawData`）。
- Pitch（GM6020 ×1）：旧构型在云台板 CAN1（ID 2），PID 在云台板 `GimbalTask.c`，用云台板 IMU。
- 拨弹盘电机（M3508）：底盘板 CAN1（ID 7），`UniversalChassis\Task\ShootingTask.c`
  7 状态机 + 卡弹检测 + 致命错误处理（约 520 行，已完整实现）。
- 摩擦轮（M3508 ×2）：云台板 CAN1（ID 1、2），`UniversalGimbal\Task\ShootingTask.c`。
- 遥控接收机：旧代码接在云台板 USART3（DBUS 1 停止位 / WFLY SBUS 2 停止位，
  `UniversalGimbal\Task\ControllerTask.c` 按 stop bits 自动选择 DBUS/SBUS）；
  云台板把 DBUS/SBUS/VTM 数据拆帧经 CAN（0x010~0x01A）转给底盘板。
- NUC（小电脑）：接云台板 USART1，旧协议为 88 字节固定帧（帧头 `A9 C8 B3 E5`，
  上行带四元数等，下行含 `Yaw_ControlMode/Yaw/Pitch_ControlMode/Pitch/ShootingPremision` 等）。
- 云台 IMU：DM-IMU-L1，接在旧云台板；yaw/pitch 闭合都依赖它。
- 继电器：旧代码没有（本次新增）。

### 1.2 旧构型控制数据流（关键）

- **遥控输入**：DT7/WFLY → 云台板 `ControllerTask` → 云台板 `Controller` 结构体
  （底盘运动由云台板遥控数据经 CAN 转给底盘板 `Controller`）。
- **yaw/pitch**：云台板 `ControllerTask` 计算 `Controller.View.Yaw/Pitch`（遥控或 NUC），
  云台板 `GimbalTask` 做 PID 输出电流；yaw 电流经 CAN 发底盘执行，pitch 直接发云台板 CAN1。
- **摩擦轮/拨弹**：
  - 云台板 `ShootingTask` 控制摩擦轮并决定何时开火；
  - 开火条件（旧代码 `UniversalGimbal\Task\ShootingTask.c:111-117`）：
    `Controller.ShootingOn && Controller.FrictionOn && isFeederReady && 热量<105 &&
     距上次开火>周期 && (!AimingOn || (AimingOn && NUC.ShootingPremision == ENABLE_TO_SHOOT))`；
  - 满足时每周期发一次 `GIMBAL_CMD_SHOOT_ONE` 给底盘板；
  - 底盘板 `ChassisShooting_OnCANReceive()`（`UniversalChassis\Task\ShootingTask.c:489-520`）
    只负责执行（`GIMBAL_CMD_ENABLE/DISABLE/SHOOT_ONE`）。
- **使能/状态**：旧码 `S2`（DBUS）中位=键鼠、上=遥控、下=失能；
  `Controller.isEnable` 由 S2 非中位决定，`isMaster = isEnable && !Daemon.ErrorFlag`。
- **旧开火的人机分工**：
  - 遥控器：长按 S1 上档切换摩擦轮开/关；按住 S1 下档开火（`ControllerTask.c:234-242`）。
  - 键鼠：长按键盘 R 切换摩擦轮；鼠标左键开火；鼠标右键进入自瞄（`ControllerTask.c:381-412`）。
  - 小电脑在旧协议里只提供额外门控 `ShootingPremision`（0xA8 允许 / 其它禁止），
    并且只在 `AimingOn` 时生效；另可转发键鼠给下位机（`ComputerDataSource = FROM_PC` 时）。
  - 结论：**“只开摩擦轮就自动开火”不成立**，必须有人按住开火键；小电脑不会自动发开火指令。

### 1.3 板间 CAN 报文清单（现状，保留不改）

见 `RobotConfig.h:64-104`：

| CAN ID | 方向 | 内容 |
|---|---|---|
| 0x010/0x011/0x012 | 云台→底盘 | DBUS pad/mouse/key 拆包 |
| 0x013/0x014/0x015 | 云台→底盘 | VTM mouse/key/pad 拆包 |
| 0x016/0x017 | 云台→底盘 | 小电脑键鼠（NUC RC Mouse/Key） |
| 0x018~0x01A | 云台→底盘 | SBUS raw 拆包 |
| 0x020 | 云台→底盘 | yaw 电流输出 |
| 0x021 | 底盘→云台 | yaw 电机反馈 |
| 0x030/0x031 | 底盘→云台 | 底盘错误、底盘状态（spin） |
| 0x032/0x033 | 云台→底盘 | 云台错误、云台状态（摩擦/开火/瞄准/视觉模式等） |
| 0x034 | 云台→底盘 | 射击命令 GIMBAL_CMD_* |
| 0x035 | 底盘→云台 | 拨弹错误标志 |
| 0x040 | 底盘→云台 | 底盘里程计速度 |
| 0x041 | 云台→底盘 | FusionINS 速度 |
| 0x043 | 云台→底盘 | 调试数据 |
| 0x045 | 云台→底盘 | UI 数据（`Inertial.Pitch/Yaw`，10 ms 周期，底盘存到 `Gimbal.Pitch/Yaw`） |
| 0x300+ | 底盘→云台 | 裁判系统数据分包 |

> 用户明确要求：**这些报文先全部保留，不做修改**；新功能以新增报文实现。

---

## 2. 用户原始需求（逐条原文）

### 2.1 首轮需求（原文）

> 这个是RoboMaster老英雄的仓库代码，它的结构是四个脉轮，一个yaw，一个pitch，一个波旦盘电机，两个摩擦轮电机，发射机构是直接固连在云台上的。现在我要改下构型，四个脉轮不变，一个yaw不变，pitch改成两个，一个大pitch，一个小pitch。大pitch是控制整个脖子的转动，小pitch用来微调发射机构。小pitch和大pitch都移到底盘板子，通过can总线控制。两个pitch轴电机用的是达妙4310。这些电机的PID控制逻辑全部移到底盘板。云台板改成发射机构板，只用来控制摩擦轮转速，以及上下板通信。上下版通信的内容是除了之前的内容以外，发射机构板读取小电脑数据，然后将小电脑发送的yaw和pitch的控制信息传发给底盘板，用来控制yaw和小pitch。并且转发底盘读取的yaw和pitch，并回传给小电脑。然后大致跟你说一下，整车的控制逻辑。这个车分为两个状态，一个是没有接发射机构的状态，一个是接了发射机构的状态。没有接发射机构的时候，只有底盘，以及yaw和两个pitch和一个继电器（也就是底盘和脖子俩个部分）。当准备接上发射机构的时候，底盘板给继电器发控制信号，让发射机构接到云台的那一段脖子上，这时候，通过36聘的磁吸接口发射机构就能供电了，底盘板和云台板只能通信了，并且云台版就能上电并控制两个摩擦轮了。然后遥控器的控制逻辑也得改，我遥控器用的是dt 7，小陀螺的按键改成继电器控制按键。使能按键改一改：右边的坡杆保持中位为失能，右边拨杆拨到上位为使能且为没装发射机构的状态，这时候只能控制底盘，yaw和大pitch和拨旦盘电机和继电器开关，小pitch使能但不控制；右边拨杆拨到下为使能且为装了发射结构的状态，这时候能控制的电机为底盘，yaw，小pitch，摩擦轮，拨旦盘电机，大pitch直接失能。对于pitch的切换控制，我的想法是原本遥控器的控制pitch轴的映射摇杆根据控制逻辑（即右边拨杆的位置）去判断控制大pitch还是小pitch 这是后续需要修改的内容，请你先不要改代码，理解后重新梳理文本输出给我，我判断你是否理解有误

### 2.2 第二轮问答（原文）

> 1.遥控接收机物理接底盘板 2.状态A完全不需要NUC，但是状态B需要，但其实状态B就是让小电脑控制yaw和pitch，人不做控制，我建议是加一个调试宏定义，只要这个宏定义开启，那么就不用小电脑控而是人和遥控器操控 3.对，NUC的pitch只控制小pitch，4.通信协议见这个仓库 @D:\pip_pull_hero\Uni_BalanceRobot-main\Uni_BalanceRobot-main/ 这个仓库之前改过一版 5.状态A时yaw和pitch的来源与电机的编码器，而切到状态B的话，那么就用发射机构的imu了 6.小pitch使能并保持当前位置 7.大pitch保持位置 8.继电器的开关是只要检测到原本的小陀螺遥感波动则一直开启，而不关闭了。并且你之前提到的小陀螺和摩擦轮开关冲突不符，第一，现在这个仓库的遥控器是天地飞而不是dt7，要改成dt7是需要修改dbus的停止位的，然后dt7的小陀螺遥感在说明书上没有写，而是在遥控器左侧有一个拨杆，而不是dt7左上角的拨杆。 9.见第八条回答 10.没有发射机构不允许拨弹，后面的问题：拔盘状态机、卡弹检测和致命错误处理是否保留，我想问如果保留这一个，代码会很大吗？如果不大就保留 11.报文数据先保留，不做修改。yaw 的 PID 也要移到底盘板是对的，yaw ，大pitch，小pitch的pid计算全部移到底盘板，发射机构板在这里yaw和pitch的逻辑只做接收和转发数据给NUC

### 2.3 第三轮（问开火，原文）

> 稍等啊，对于开火部分我有点恍惚了，麻烦你看一下这一版老英雄的代码，告诉我上位机是如何控制开火的。我只记得人只需要开启摩擦轮好像就可以

### 2.4 第四轮（提出状态B自动切键鼠，原文）

> 似乎有点区别，是这样的，我记得是有遥控器切换到键鼠的操作。我对想法是用遥控器对接完发射机构后，并把大pitch放到固定角度。切换到状态B，这时候直接从遥控器切换到键鼠控制（这里记得有一个调试宏，根据是否开启去判断是否切换到键鼠控制），你看这样行不行

### 2.5 第五轮（纠正 S2 上中下位，原文）

> 呃呃呃需要注意的是，我这里说的上中下位和dt7数据定义的上中下位是不一样的：我说的上中下是相对于遥控器的，遥控器的S2遥感在中间是失能，在上面是使能，在下面是状态B且键鼠控制（在调试宏关闭的情况下）。但你这里似乎改了很多。至少失能位是的键位是不用懂的。然后其余的问题回答：“键鼠”对应哪一路是小电脑键鼠，关于2 和 3 ，这里就是遥控器S2按键你理解的偏差出现的问题了：按照遥控器的实际按键来讲，我S2拨到上使能，对接完毕后如果我要跳到状态B，那么必须得先拨到中位，这时候已经全车失能了，然后再拨到下位，全车再次使能进入状态B，所以有缓冲时间，2和3的问题就不会太明显；4的联锁先不需要，后续我如果提了再加，5开火许可这个我不是拨到状态B了吗，如果调试宏没有开启则交给键鼠控制，那么摩擦轮的开启和波胆盘开火键就由电脑开启了，这个就不需要我们做其他修改了，6.这个大pitch固定角度是我会移动到固定角度，然后在切换到状态B，不需要全自动。先不要改代码，你在给我输出一遍，确保你听明白了

### 2.6 第六轮（继电器 GPIO + 写上下文 md，原文）

> 补充一点，继电器的开关用GPIO引脚控制。然后在改代码之前把这些对话全部打包写进md，我后续会切换电脑办公，得给另外一台电脑同步一下上下文；完成后你就可以修改代码 了

---

## 3. 最终确定方案（以第五/第六轮为准）

### 3.1 构型与电机

| 部件 | 规格/接口 | 控制板 | 反馈源（状态 A / 状态 B） |
|---|---|---|---|
| 四麦轮 | M3508 ×4，不变 | 底盘板 CAN1 | 电机反馈 |
| Yaw | GM6020 ×1，不变，电机物理接底盘板 CAN1 | 底盘板（PID 移到底盘板） | A：yaw 电机编码器；B：发射机构 IMU |
| 大 Pitch | 新增，DM4310，**底盘板 CAN2** | 底盘板 | A：自身编码器闭环；B：保持**进入失能瞬间锁存的编码器角度**（见 3.3 装机构流程） |
| 小 Pitch | 新增，DM4310，**底盘板 CAN2** | 底盘板 | A：保持位置（自身编码器）；B：发射机构 IMU pitch |
| 拨弹盘 | M3508 ×1，不变 | 底盘板 CAN1 | 电机反馈 |
| 摩擦轮 ×2 | M3508 ×2，不变 | 发射机构板（原云台板） | 电机反馈 |
| 继电器 | 新增，**GPIO 引脚控制**（引脚待指定） | 底盘板 | — |
| 36pin 磁吸接口 | 新增 | 发射机构接上后供电 | — |
| DT7 接收机 | 从云台板改到**底盘板**，DBUS | 底盘板 | — |
| 发射机构 IMU | 原云台板 IMU，随发射机构走 | 发射机构板 | 状态 B 的 yaw/pitch 反馈 |

- yaw、大 pitch、小 pitch 的 PID 计算全部在底盘板；发射机构板不再有 yaw/pitch 控制逻辑，
  只做 NUC 数据接收和转发（以及摩擦轮控制）。
- 小 pitch 和大 pitch 的“保持位置”都用自身编码器位置保持（PID 在底盘板）。
- **重要补充（用户后续纠正）：两个 pitch 的 DM4310 接在底盘板 CAN2，与上下板通信同一条总线；
  CAN2 不能关闭，必须一直工作。** 因此 CAN2 既是 pitch 电机控制/反馈总线，又是上下板通信总线；
  DM4310 的控制帧、反馈帧和上下板报文共用 CAN2，ID 必须避开 0x010~0x07F 的板间报文段。
  DM4310 驱动输出因此用 `hcan2`；底盘 CAN2 接收默认分支调用 `DM4310_TryUpdate()`；
  不再对 CAN2 发送做“状态 A 停发/继电器延迟”门控（pitch 电机本身会 ACK，CAN2 保持常开）。

### 3.2 遥控器（DT7）映射

- 当前仓库遥控器为天地飞（SBUS，2 停止位）；换 DT7 需改 **DBUS 串口参数（停止位 1）**，
  接收机物理接底盘板。
- **右侧拨杆（S2）**（按遥控器实际方向）：
  - 中间：**失能**（与原来一样，不改）；
  - 上：**使能，状态 A（未装发射机构）**；
  - 下：**使能，状态 B（已装发射机构）；调试宏关闭时自动为小电脑键鼠控制**。
- **DT7 DBUS 开关数值**（已核对）：`1 = 上，2 = 下，3 = 中`（旧代码注释里写的“2=中、3=下”是错的，
  本次以实际 DBUS 值为准）。因此新的 S2 判定为：`1 → 状态 A`，`2 → 状态 B`，`3 → 失能`。
- **左侧拨杆（原“小陀螺”控制）**：DT7 左上方的**俯仰拨轮**（DBUS CH4，位于遥控器左侧上方，
  不是 S1/S2 开关），旧代码里 `CH4 > 1624` 即小陀螺。本次只要检测到该拨轮“波动/动作”一次，
  继电器就吸合，并**一直保持开启、不再关闭**（上电复位后才会重新归零；目前不做软件联锁、不做关闭动作）。
  S1（左上角三档开关，`1=上 2=下 3=中`）仍可用于原来的摩擦轮开关（长按上）和开火（下），
  在状态 B 调试宏开启时由遥控器控制摩擦轮/开火。
- **接收机**：C 板 DBUS 接口为 USART3（PC10/PC11），DBUS 参数：100000、8E1、1 停止位。
- **Pitch 摇杆**（左摇杆纵向 CH3）按状态分流：
  - 状态 A → 控制大 pitch，**增量式**：摇杆偏转按 `BIG_PITCH_MANUAL_SPEED_DEG`（满杆默认 120 deg/s）
    积分目标角，摇杆回中后目标保持、不再回正（与 yaw 相同的操作手感）；
  - 状态 B（调试宏开启时）→ 控制小 pitch，仍为位置映射（中心 ±`SMALL_PITCH_MANUAL_RANGE_DEG`，松手回中）。
- 状态 B 正常（调试宏关闭）时，人的键鼠操作全部来自**小电脑键鼠**（NUC 转发的 PC HID）：
  - 摩擦轮开启、拨弹盘开火等由电脑那边的键鼠触发，下位机沿用原链路，不需要额外改动。
- 状态 A→B 必须经过 S2 中位（全车失能）再拨到下位，天然有缓冲时间；
  不需要为切换做特殊握手/过渡逻辑；yaw/小 pitch 目标角初始化到当前姿态即可。
- **大 pitch 特例（用户确认的新逻辑）**：中位失能时大 pitch 不保持（发 Disable）；
  在**进入失能的瞬间**锁存大 pitch 编码器角度（“失能位置”），切到状态 B 时大 pitch
  保持到该锁存角度，而不是进入 B 时的当前角。操作流程：状态 A 用左摇杆把大 pitch
  移到失能位置 → S2 中位失能（锁存）→ S2 下位状态 B（保持到锁存角）。

### 3.3 两个状态

**状态 A：未装发射机构（仅底盘和脖子两大部分）**
- 使能；可控：底盘、yaw、大 pitch、继电器；小 pitch **使能并保持当前位置**；
- 反馈：yaw、大 pitch、小 pitch 均用**电机编码器**；
- **禁止拨弹**；
- 状态 A 完全不需要 NUC（发射机构板不在，NUC 链路不存在）；
- 遥控器控制 yaw（左摇杆横向 CH2）和大 pitch（左摇杆纵向 CH3，增量式：偏转积分、松手保持）；右摇杆（CH0/CH1）控制底盘左右/前后平移。
- **禁止小陀螺**（状态 A 本来就没有跟随/自转，状态 B 也不再允许 Ctrl 自转）。

**状态 B：已装发射机构**
- 正常模式（调试宏关闭）：
  - yaw 和小 pitch 由**小电脑**控制，人不控制云台姿态（NUC 的 pitch 只控制小 pitch）；
  - yaw/pitch 反馈用**发射机构 IMU**；
  - 大 pitch **保持失能位置**（进入失能瞬间锁存的自身编码器角度）；
  - **禁止小陀螺**（键盘 Ctrl 不再触发底盘自转，只保留正常底盘跟随）；
  - 人的操作通过**小电脑键鼠**：底盘、摩擦轮、开火；
  - 发射机构板上电，控制摩擦轮，并转发 NUC 数据；
  - 拨弹按原火控逻辑（保留状态机、卡弹检测、致命错误处理）。
- 调试宏开启（调试模式）：
  - 不使用小电脑的 yaw/pitch 指令，改由人 + 遥控器操控 yaw 和小 pitch；
  - 大 pitch 同样保持失能位置；同样**禁止小陀螺**；
  - 其余按状态 B 逻辑执行。

**装发射机构流程**：
1. 状态 A 下用 pitch 摇杆手动把大 pitch 移到固定角度（不需要自动到位）；
2. 左侧拨杆动作 → 继电器动作（GPIO）吸合并保持；
3. 发射机构接到脖子上 → 36pin 磁吸接口供电 → 发射机构板上电 → 小电脑上线、摩擦轮可控；
4. S2 先拨回中位（全车失能）再拨到下位 → 状态 B 使能；
5. 调试宏关闭时控制源自动切到小电脑键鼠；调试宏开启时保持遥控器控制。

### 3.4 控制矩阵

| 部件 | S2 中位：失能 | S2 上：状态 A | S2 下：状态 B（宏关） | S2 下：状态 B（宏开） |
|---|---|---|---|---|
| 四麦轮 | 失能 | 遥控 | 小电脑键鼠 | 遥控 |
| 底盘自转 | 失能 | 禁止（不跟随） | 禁止小陀螺（仅正常跟随） | 禁止小陀螺（仅正常跟随） |
| Yaw | 失能 | 遥控 / 编码器反馈 | 小电脑 / 发射机构 IMU | 遥控 / 发射机构 IMU |
| 大 Pitch | 失能（不保持） | 遥控 / 编码器反馈 | 保持失能位置（进入失能瞬间锁存的编码器角） | 同左 |
| 小 Pitch | 失能 | 使能并保持当前位置 | 小电脑 / 发射机构 IMU | 遥控 / 发射机构 IMU |
| 拨弹盘 | 失能 | **禁止** | 原火控逻辑（由小电脑键鼠触发） | 原火控逻辑（遥控触发，调试） |
| 摩擦轮 | 无 | 无（板不在） | 发射机构板控制（小电脑键鼠开启） | 发射机构板控制（遥控开启，调试） |
| 继电器 | 保持 | 左侧拨杆动作后吸合并保持 | 保持吸合 | 保持吸合 |

> 关于中断/缓冲：S2 中位失能后电机不输出，切到 B 时 NUC/IMU 已有时间上线，
> 目标角初始化到当前姿态即可，不做复杂过渡逻辑。

### 3.5 通信方案

**原则：原有上下板 CAN 报文全部保留不改，新增报文承载新功能。**

新增报文（`RobotConfig.h` 已定义）：

| CAN ID | 方向 | 内容 |
|---|---|---|
| 0x036 | 底盘→发射机构板 | 状态通知：[0]RobotState，[1]isMaster，[2]relayOn，[3]debug宏，[4]isEnable |
| 0x046 | 发射机构板→底盘 | 发射机构 IMU 角速度（度/秒）：[0..3]yaw，[4..7]pitch，2 ms |
| 0x047 | 发射机构板→底盘 | 发射机构 IMU 姿态（度）：[0..3]yaw，[4..7]pitch，2 ms（状态 B 闭环用） |
| 0x050 | 发射机构板→底盘 | NUC 位置指令（rad）：yaw、pitch（pitch 只给小 pitch） |
| 0x051 | 发射机构板→底盘 | NUC 速度指令（rad/s）：yaw、pitch |
| 0x052 | 发射机构板→底盘 | NUC 加速度指令（rad/s²）：yaw、pitch |
| 0x053 | 发射机构板→底盘 | NUC 指令模式/使能/状态：[0]yaw模式，[1]yaw标志，[2]pitch模式，[3]pitch标志，[4]NUC running，[5]序号 |
| 0x060 | 底盘→发射机构板 | 底盘读取的 yaw/pitch（度）：[0..3]yaw，[4..7]pitch，2 ms（供组装 NUC 回传） |
| 0x061 | 底盘→发射机构板 | 底盘四元数 q0,q1 |
| 0x062 | 底盘→发射机构板 | 底盘四元数 q2,q3 |
| 0x070~0x072 | 底盘→发射机构板（仅调试宏开启的状态 B） | DT7 原始 DBUS 三帧（格式同原 0x010~0x012，但使用新 ID 不打断旧报文） |

说明：NUC 回传给小电脑的“云台姿态”按参考仓库 v6.2 用四元数发送；
`InertialTask` 用底盘回传的 yaw/pitch（0x060）+ 本地 roll 组装四元数；
角速度用发射机构本地 IMU（0xAA02），底盘姿态/线速度分别用 0x061/0x062 和既有 0x040。

新功能数据流：
- **NUC → 发射机构板（USART1，协议 v6.2）**：
  - 0xB101 GimbalCommand（yaw/pitch 控制模式、位置 rad、速度 rad/s、加速度 rad/s²）；
  - 0xB102 FireControl（isLocked/isFireAllowed）；
  - 0xB201/0xB202 键鼠；
  - 其他按参考仓库协议。
- **发射机构板 → 底盘板（新增 CAN 报文）**：NUC 的 yaw/pitch 控制信息（位置/速度/加速度/模式/在线标志）；
- **发射机构板 → 底盘板（原有 0x045）**：IMU 的 pitch/yaw（`GIMBAL_UIDATA`，已在旧码中发送，10 ms 周期）；
  状态 B 下底盘用它作为 yaw/pitch 反馈。
- **底盘板 → 发射机构板（新增 CAN 报文）**：底盘读取的 yaw/pitch（供发射机构板回传 NUC）；
- **发射机构板 → NUC（USART1，协议 v6.2）**：用底盘回传的 yaw/pitch 组装姿态等数据回传（字段按参考仓库协议）。
- **发射机构板 → 底盘板（原有 0x016/0x017）**：NUC 键鼠（供底盘状态 B 键鼠控车）。
- **底盘板 → 发射机构板（新增 0x070~0x072，格式同原 0x010~0x012）**：状态 B 调试宏开启时转发遥控器原始数据给发射机构板，用于调试模式下的摩擦轮/开火判断（旧 0x010~0x012 报文不动）。

**NUC 协议（参考 `Uni_BalanceRobot` v6.2）**：
- 帧格式：帧头 `0xCC`，长度（2B），序号，CRC8（前 5 字节），CmdId（2B），数据（≤32B），CRC16（末尾）；
- 下位机→NUC 命令码：0xAA01 云台姿态四元数(16B)、0xAA02 云台角速度(12B)、0xAC01 底盘四元数、
  0xAC02 底盘线速度、0xA101 自瞄模式、0xEE02 握手应答、0x0001~ 裁判系统数据等；
- NUC→下位机命令码：0xB101 云台指令(26B)、0xB102 火控(1B)、0xB201 键盘(2B)、
  0xB202 鼠标(7B)、0xC101 哨兵导航、0xEE01 握手请求(9B)。
- 参考仓库用 `NUC_Process()` 在 VisionTask 中周期处理，`NUC_SendConfig()` 发送云台/底盘姿态与速度。

**开火逻辑（任务保留，协议字段适配）**：
- 保留底盘板拨弹盘状态机、卡弹检测、反转恢复、致命错误处理（约 520 行，保留不会明显增加代码量）；
- 状态 A 明确禁止拨弹（由状态门控）；
- 状态 B 下发射机构板保留原 `ShootingTask` 摩擦轮控制与开火判断，
  开火门控改用参考仓库的 `NUC.FireCtrl.isFireAllowed`（配合 `AimingOn`）语义；
- 扳机仍由人触发（状态 B 正常＝小电脑键鼠；调试宏开启＝遥控器），小电脑不会自动发开火指令。

### 3.6 调试宏

- 宏名建议：`DEBUG_STATE_B_MANUAL_CTRL`（放在 `RobotConfig.h`），0=正常（状态 B 用小电脑键鼠 + NUC 控 yaw/小 pitch），
  1=调试（状态 B 忽略 NUC 的 yaw/pitch，改由人 + 遥控器控 yaw/小 pitch）。
  **当前已设为 1（调试模式开启）**。
- 状态 B 下宏关闭时“控制源自动切到小电脑键鼠”，无需再按切换键。

### 3.7 明确暂缓/不做

- 继电器不做到位反馈、不做软件联锁（用户后续需要再加）；
- 大 pitch 固定角度由人手动调整，不做自动预设；
- 不做状态切换的复杂缓冲/握手（S2 中位失能天然提供缓冲）；
- 原有上下板 CAN 报文不修改字段（只新增报文）；
- 不自动提交/不改 Git（本仓库本身不是 Git 仓库）。

---

## 4. 旧代码实现参考（改代码时用）

### 4.1 关键文件

底盘板：
- `UniversalChassis\Core\Inc\header.h`：头文件集合。
- `UniversalChassis\Core\Src\freertos.c`：任务创建（Daemon/Chassis/Shooting/Vision/Inertial/Debug/Controller/BoardComm/Power/Ui/UiComm）。
- `UniversalChassis\Core\Src\usart.c`：USART1（115200，DMA）、USART6（115200，DMA，裁判系统回调）。
- `UniversalChassis\Core\Src\can.c`：改造前 CAN1（M3508、GM6020、0x051 超级电容）、CAN2（板间报文）；
  **新构型中两个 DM4310 pitch 电机接 CAN2，与上下板通信共总线，CAN2 必须常开**；
  CAN2 接收默认分支调用 `DM4310_TryUpdate()`（CAN1 不处理 DM4310）。
- `UniversalChassis\Core\Src\gpio.c`：LED/IMU SPI 等；PC10/PC11 已配置为 USART3 AF（但 USART3 未初始化）。
- `UniversalChassis\ExHardware\Gimbal.c/.h`：yaw 电机状态 `Gimbal.MotorYaw`、板间收发函数。
- `UniversalChassis\ExHardware\DM4310.c/.h`：已换成参考仓库的浮点 MIT 版本（含 MIT_Data），
  输出总线为 `hcan2`（原旧版为原始 16 位/12 位值，已在本次替换）。
- `UniversalChassis\ExHardware\DjiMotor.c/.h`：GM6020/M3508 驱动与 CAN 输出。
- `UniversalChassis\Task\ControllerTask.c`：旧遥控逻辑（S2上=遥控/中=键鼠/下=失能；长按切键鼠数据源）。
- `UniversalChassis\Task\ChassisTask.c`：四麦轮、跟随环（用 yaw 编码器）、spin 模式。
- `UniversalChassis\Task\ShootingTask.c`：拨盘 7 状态机、卡弹检测、致命错误。
- `UniversalChassis\Task\BoardCommTask.c`：CAN2 TX 邮箱队列。
- `UniversalChassis\Task\DaemonTask.c`：错误标志同步、重启逻辑。

发射机构板（原云台板）：
- `UniversalGimbal\Core\Inc\header.h`、`Core\Src\freertos.c`、`usart.c`（改造前 USART1=NUC、USART3=遥控、USART6=VTM）、
  `can.c`（改造前 CAN1 电机 + DM4310_TryUpdate；CAN2 板间；新构型 pitch 已移到 底盘板 CAN2）、`gpio.c`。
- `UniversalGimbal\Task\GimbalTask.c`：旧 yaw/pitch PID（本次要移到底盘，基本停用/删除）。
- `UniversalGimbal\Task\ControllerTask.c`：旧遥控/键鼠/自瞄/WASD 逻辑。
- `UniversalGimbal\Task\ShootingTask.c`：摩擦轮控制 + 开火门控 + 向底盘发 `GIMBAL_CMD_*`。
- `UniversalGimbal\Task\VisionTask.c`：旧 NUC 数据 → Controller.View；NUC_Init 在这里调用。
- `UniversalGimbal\Task\InertialTask.c`：BMI088/EKF；每 10 ms 发 `ChassisBoard_SendUIData()`（0x045，pitch/yaw）。
- `UniversalGimbal\ExHardware\NUC.c/.h`：旧 88 字节协议（本次需换成参考仓库 v6.2）。
- `UniversalGimbal\ExHardware\Chassis.c/.h`：板间收发函数（含 0x016/0x017 键鼠、0x045 UI data 等）。
- `UniversalGimbal\Task\DaemonTask.c`：旧遥控掉线重启逻辑（改后需去掉/改掉）。
- `UniversalGimbal\ExHardware\DM4310.c/.h`、`UniversalMotor.h`：参考仓库的 DM4310 浮点 MIT 版本可移植到底盘。

参考仓库：
- `Uni_BalanceRobot\UniversalGimbal\ExHardware\NUC.c/.h`（v6.2，792 行，含 FIFO、DMA 重启、CRC 校验、HID→Mouse/Keyboard 映射、CMD 收发队列）。
- `Uni_BalanceRobot\UniversalGimbal\ExHardware\DM4310.c/.h` 和 `UniversalMotor.h`（MIT 浮点位置/速度/力矩）。
- `Uni_BalanceRobot\UniversalGimbal\Task\ShootingTask.c`（新火控门控条件）。
- `Uni_BalanceRobot\UniversalGimbal\ExHardware\Referee.c`（把裁判数据转发给 NUC）。
- `Uni_BalanceRobot\UniversalGimbal\Task\VisionTask.c`（NUC_Process 在 1 ms 信号循环中调用）。

### 4.2 旧代码中 yaw/pitch 控制细节（可迁移参考）

`UniversalGimbal\Task\GimbalTask.c`：
- yaw 位置环 PID：输入 `Inertial.Yaw` 与 `Controller.View.Yaw`，输出目标角速度；
  速度环 PID：输入 `Inertial.GyroLPF[AZ]`，输出电流；另有加速度项。
- pitch 位置环 PID：输入 `Inertial.Pitch` 与 `Controller.View.Pitch`，输出目标角速度；
  速度环 PID：输入 `Inertial.Gyro[AX]`，输出电流；含重力前馈与阻尼。
- 新底盘板需要实现等价但不依赖云台板 IMU 的控制（A 用编码器，B 用发射机构 IMU）。

### 4.3 旧开火与火控条件（参考行号）

- `UniversalGimbal\Task\ShootingTask.c:107-117`：开火条件、每周期发 `SHOOT_ONE`；
- `UniversalGimbal\Task\ShootingTask.c:123-132`：摩擦轮使能与速度设定（FrictionOn、无致命错误、isMaster、isFeederReady）；
- `UniversalGimbal\Task\ShootingTask.c:178-203`：读取底盘错误标志、判断 isFeederReady/isFatalError；
- `UniversalGimbal\Task\ShootingTask.c:205-230`：摩擦轮速度 PID 与输出；
- `UniversalChassis\Task\ShootingTask.c:489-520`：底盘拨弹命令接口（ENABLE/DISABLE/SHOOT_ONE）；
- `UniversalChassis\Task\ShootingTask.c` 全文：7 状态机、卡弹检测、反转恢复、致命错误。

---

## 5. 实现计划（分阶段，开工后逐项勾选）

> 状态：`[ ]` 未开始 / `[~]` 进行中 / `[x]` 已完成

### 阶段 0：文档与备份
- [x] 本文档 `REDESIGN_CONTEXT.md`
- [x] 修改前备份：`D:\pip_pull_hero\Uni-Hero-CosBehemoth\Uni-Hero-CosBehemoth_backup_before_redesign.zip`
      （含 RobotConfig.h、两个工程 Core/Task/ExHardware/UserLibrary；不含 Drivers/MDK 工程文件）

### 阶段 1：共享配置（`RobotConfig.h`）
- [x] 新增状态定义（失能/A/B）、调试宏 `DEBUG_STATE_B_MANUAL_CTRL`
- [x] 新增继电器 GPIO 宏（占位 GPIOB/PIN_1，需按实际接线修改）
- [x] 新增 DM4310 大/小 pitch 的 CAN ID、方向、力矩限幅宏（ID 为占位，需按达妙上位机修改）
- [x] 新增上下板 CAN 报文 ID：0x036 状态、0x046 IMU速率、0x047 IMU姿态、0x050~0x053 NUC 指令、
      0x060 yaw/pitch 反馈、0x061/0x062 底盘四元数
- [x] 新增大/小 pitch 与 yaw 的 PID 参数宏（大/小 pitch 各自独立一套，初始值待分别整定）

### 阶段 2：底盘板
- [x] USART3 初始化为 DBUS（100000 8E1 1 停止位），RC_DBUS_Init 启动 DMA，回调接 RC_DBUS_RxCallback，补 IRQ
- [x] 底盘 **CAN2** 接收增加 `DM4310_TryUpdate()` 分发（pitch 电机在 CAN2，与板间通信共总线；CAN2 常开）
- [x] 移植参考仓库 DM4310 浮点 MIT 驱动（MIT_Data + float_to_uint/uint_to_float）
- [x] 继电器 GPIO 初始化与锁存控制（CH4 俯仰拨轮动作检测，吸合后保持）
- [x] 重写底盘 ControllerTask：S2=1(A)/3(失能)/2(B)；状态 A 遥控、状态 B 正常键鼠/调试遥控；
      yaw/pitch 摇杆分配；状态切换目标锁存；继电器触发；新报文收发
- [x] 新增 yaw/大 pitch/小 pitch 闭环（写在底盘 Gimbal.c，ChassisTask 2ms 调用；
      A 编码器反馈、B 发射机构 IMU 反馈；大 pitch B 保持；小 pitch A 保持）
- [x] 开火与拨弹门控：状态 A 禁止拨弹；状态 B 沿用原链路；保留底盘 7 状态机/卡弹/致命错误
- [x] 板间新增报文收发：接收 NUC yaw/pitch 指令、接收发射机构 IMU 姿态/角速度、发送底盘 yaw/pitch 反馈与状态/四元数
- [x] 状态 B 键鼠控车（RC_Vision 键鼠来自发射机构板，EnableKeyBoardCtrl 按状态置位）
- [x] yaw 控制从云台板迁移（旧 0x020 接收改为空操作；旧报文保留）
- [x] 停车/失能安全：中位失能时 DM4310 Disable（不保持，用户已确认）；
      进入失能瞬间锁存大 pitch 编码器角度，状态 B 大 pitch 保持该“失能位置”
- [x] 状态 B 禁止小陀螺：键盘 Ctrl 不再触发；状态 B 只保留正常底盘跟随（状态 A 仍为 CCW_CW=0）

### 阶段 3：发射机构板
- [x] 停用旧 yaw/pitch 控制：GimbalTask 改为空任务（保留链接桩函数），不再驱动 GM6020/不做惯量辨识
- [x] 移植参考仓库 NUC v6.2 协议（NUC.c/h），USART1 RxEvent 改为 NUC_UART_RxCallback，VisionTask 周期 NUC_Process
- [x] NUC yaw/pitch（0xB101）→ 0x050~0x053 转发给底盘
- [x] 底盘回传 yaw/pitch（0x060）+ 底盘四元数（0x061/0x062）→ InertialTask 组装 NUC 上行帧（0xAA01/0xAA02/0xAC01/0xAC02）
- [x] NUC 键鼠（0xB201/0xB202）→ 全局 Mouse/Keyboard；ChassisBoard_SendRcVision 用新字段保持 0x016/0x017 转发给底盘
- [x] 重写 ControllerTask：使能/状态来自 0x036；宏关=小电脑键鼠、宏开=底盘转发的 DT7 原始 DBUS（S1 控制摩擦轮/开火）
- [x] ShootingTask：摩擦轮控制保留；开火门控改为 `NUC.FireCtrl.isFireAllowed` + running；仅状态 B 使能
- [x] InertialTask：继续 0x045 发 pitch/yaw；新增 0x046 角速度、0x047 姿态（2ms）给底盘
- [x] DaemonTask：去掉基于本地遥控掉线的重启逻辑；保留错误/状态同步
- [x] 保留原有其余上下板报文发送（0x030~0x035 等；0x033 的 ShootingPremision 字段改用 FireCtrl 映射 0xA8/0xB0）
- [x] Referee.c：裁判负载按 NUC v6.2 转发给小电脑
- [x] DebugTask：停用 USART1 旧二进制调试帧（避免干扰 NUC 协议）

### 阶段 4：联调与验证
- [x] 两个工程 Keil 编译通过（本机 Keil MDK Plus 5.36 / ARMCC 5.06 update 7，0 Error；日志：
      `chassis_build.log`、`gimbal_build.log`）。注意：为让云台工程找到共享 `RobotConfig.h`，
      把 `UniversalGimbal.uvprojx` 的 include 路径从旧的 `../../../Uni-Hero` 改为 `../../`。
- [ ] 状态 A：遥控控制底盘/yaw/大 pitch；小 pitch 保持；拨弹禁止；继电器触发
- [ ] 继电器吸合/发射机构供电/发射机构板上电/NUC 上线
- [ ] 状态 B：NUC 控 yaw/小 pitch；大 pitch 保持；小电脑键鼠控底盘/摩擦轮/开火
- [ ] 调试宏开启：状态 B 遥控控 yaw/小 pitch、S1 控摩擦轮/开火
- [ ] 编码器/IMU 反馈源切换无跳变
- [ ] 旧报文兼容性检查（未改动旧报文格式）
- [ ] 实机确认/修改硬件占位参数（继电器引脚、DM4310 ID/方向、PID 增益）

### 实现约定/假设（代码中已按此实现）
- DT7 DBUS 开关值：`1=上, 2=下, 3=中`；S2 状态判定为 `1=A, 2=B, 3=失能`。
- 继电器触发：CH4（遥控器左侧上方俯仰拨轮，原小陀螺）值变化超过 100 即锁存吸合。
- 状态下目标角初始化：进入 A 用编码器当前角；进入 B 用发射机构 IMU 当前姿态（IMU 未就绪时等待，不输出）。
  大 pitch 例外：进入失能瞬间锁存编码器角（`Controller.ViewBigPitchDisableHold`），进入 B 保持该值
  （未锁存过则退回进入 B 时的当前角并补锁存）。
- 状态 B 反馈：yaw/小 pitch 控制用发射机构 IMU（0x047），角速度用 0x046；0x045 仍保留给 UI；大 pitch 用自身编码器保持。
- 状态 A：yaw/大 pitch 用编码器；小 pitch 编码器位置保持。
- 状态 A 下底盘跟随自转关闭（因为 yaw 反馈变为相对底盘编码器，跟随会打架）；
  状态 B 保留正常底盘跟随，但同样禁止小陀螺（键盘 Ctrl 不再触发自转，`Controller.isSpinMode` 恒为 0）。
- 状态 A 禁止拨弹（底盘 ShootingTask 内加状态门控）。
- 调试宏开启时，底盘板把 DT7 原始 DBUS 经新增 0x070~0x072 转发（格式同原 0x010~0x012，旧报文不动）；
  发射机构板用 S1 控制摩擦轮/开火，yaw/小 pitch 由遥控摇杆在底盘板控制。
- PID 为初始经验值，必须在实机上整定；DM4310 力矩限幅保守取 3 N·m。
  大 pitch 与小 pitch 的 PID 参数已拆成两套独立宏（`BIG_PITCH_*` / `SMALL_PITCH_*`），
  在 `Gimbal_ControlInit()` 里分别初始化，不能共用同一组参数。
- **CAN2 不能关闭**：两个 pitch 的 DM4310 在底盘板 CAN2 上，与上下板报文共总线；CAN2 一直保持工作、
  报文一直发送（不做状态 A/继电器门控）。pitch 电机本身会对 CAN2 报文产生 ACK。
- 状态 A 的底盘错误判断只检查低 16 位（忽略发射机构板错误），避免发射机构板未上电/初始化时影响底盘。
- 状态 A 不使用发射机构板回传的 FusionINS 速度做打滑抑制（否则速度=0 会把底盘限到 ±1m/s）。
- 状态 A 的 yaw/大 pitch 控制器只依赖编码器，发射机构板掉线不影响。

---

## 6. 待用户提供/确认的硬件参数

| 项 | 说明 | 当前处理 |
|---|---|---|
| 继电器 GPIO | 端口+引脚、有效电平、是否上拉 | 代码占位：`GPIOB / GPIO_PIN_1`，低电平断开、高电平吸合（`RELAY_ON_LEVEL`），需按实际接线修改 |
| 大 pitch DM4310 | CAN2，RxID（反馈）/TxID（控制）、减速比、零点、方向、限位、PID | 代码占位：RxID `0x003`、TxID `0x001`；方向 `BIG_PITCH_DM4310_DIR` 默认 +1；**不能与 0x010~0x07F 板间报文冲突** |
| 小 pitch DM4310 | 同上，CAN2 | 代码占位：RxID `0x004`、TxID `0x002`；方向 `SMALL_PITCH_DM4310_DIR` 默认 +1；**不能与 0x010~0x07F 板间报文冲突** |
| DM4310 控制模式 | 旧驱动是原始值 MIT，参考仓库是浮点 MIT；本次用参考仓库浮点 MIT | 已移植到底盘板 DM4310.c/h，MIT 内 kp/kd 置 0，外部 PID 下发力矩前馈 |
| 底盘接收机串口 | C 板 DBUS 接口为 USART3（PC10/PC11）；原工程 gpio.c 已配 AF，但 usart.c 未初始化 | 已新增 USART3 初始化（100000 8E1 1 停止位）+ DMA1_Stream1 接收 |
| 大 pitch 固定角度 | 用户手动调到固定角度，无需配置 | 无（状态A遥控摇杆手动调，切B后保持） |
| 状态 B 调试宏名称 | 计划 `DEBUG_STATE_B_MANUAL_CTRL` | 已在 RobotConfig.h 定义，**当前为 1（已开启调试模式）**，改 0 并重新编译两块板即回正常模式 |
| 状态 B 调试宏开启时的摩擦轮/开火来源 | 目前理解：调试模式下由底盘板转发 DT7 原始 DBUS 给发射机构板，S1 上长按切摩擦轮、S1 下按住开火；调试宏关闭时用小电脑键鼠 | 已按此实现 |
| PID 参数 | yaw/大小 pitch 位置环、速度环增益 | yaw 一套；**大/小 pitch 各自独立一套**（`BIG_PITCH_*`、`SMALL_PITCH_*`，见 RobotConfig.h），需分别实机整定 |
| 失能位（S2 中）大 pitch 是否保持 | **用户已确认：不保持**（DM4310 发 Disable）。改后进入失能瞬间锁存大 pitch 编码器角，状态 B 保持到该“失能位置” | 已实现（`Controller.ViewBigPitchDisableHold`） |
| pitch 摇杆通道 | 用户已确认：左摇杆横/纵 = yaw/pitch（CH2/CH3）；右摇杆 = 底盘平移（CH0/CH1） | 与代码一致 |
| pitch 摇杆映射 | 大 pitch 已改为增量式（摇杆偏转按速度积分、松手保持不回正）；小 pitch（状态 B 调试）仍为位置映射、松手回中 | 大 pitch 增量速度宏 `BIG_PITCH_MANUAL_SPEED_DEG`（默认 120 deg/s 满杆）；小 pitch 范围 `SMALL_PITCH_MANUAL_RANGE_DEG`（10°） |

---

## 7. 术语

- **状态 A**：未装发射机构（S2 上），仅有底盘 + 脖子（yaw + 大/小 pitch + 继电器）。
- **状态 B**：已装发射机构（S2 下），发射机构板上电，摩擦轮可控，小电脑接入（宏关）。
- **大 pitch**：DM4310，控制整个脖子俯仰；状态 B 保持位置。
- **小 pitch**：DM4310，微调发射机构；状态 A 保持，状态 B 由小电脑（或调试时遥控器）控制。
- **发射机构板**：原云台板，改名；只做摩擦轮控制和上下板/NUC 数据转发。
- **NUC**：小电脑，自瞄/上位机；协议使用 `Uni_BalanceRobot` 的 v6.2 版。
- **S2**：DT7 右侧拨杆，中间失能、上=状态 A、下=状态 B（按遥控器实际方向）。
- **左侧拨杆**：DT7 遥控器左侧的拨杆，原“小陀螺”控制；本次作为继电器触发（动作一次后锁存）。

---

## 8. 进度与变更记录

- 2026-XX-XX（本轮 · 大 pitch 增量式 + 开启调试宏）
  - 大 pitch 手动控制（状态 A）：由“位置映射、松手回中”改为**增量式**（与 yaw 一致）——
    `Controller_UpdateManualGimbal()` 里按摇杆偏转量 × `BIG_PITCH_MANUAL_SPEED_DEG`（满杆 120 deg/s）
    × 10ms 积分到 `Controller.View.BigPitch`；摇杆回中后目标不再变化，大 pitch 停在松开时的位置。
    原 `BIG_PITCH_MANUAL_RANGE_DEG` 宏已删除（小 pitch 的 `SMALL_PITCH_MANUAL_RANGE_DEG` 保留）。
  - `RobotConfig.h`：`DEBUG_STATE_B_MANUAL_CTRL` 由 0 改为 **1**（开启状态 B 调试模式：
    底盘转发的 DT7 原始 DBUS 用于遥控器控 yaw/小 pitch，发射机构板用 S1 控摩擦轮/开火；
    需要重新编译两块板生效；CAN2 会增加 0x070~0x072 约 2.8~3.2% 负载）。

- 2026-XX-XX（上一轮 · 大/小 pitch PID 参数分离）
  - `RobotConfig.h`：原来的共用 `PITCH_POS_* / PITCH_SPEED_*` 删除，拆成
    `BIG_PITCH_POS_* / BIG_PITCH_SPEED_*` 与 `SMALL_PITCH_POS_* / SMALL_PITCH_SPEED_*` 两套独立宏
    （位置环 kP 沿用当前调试中的 0；速度环 kP 大 pitch 0.02、小 pitch 0.015，需分别整定）。
  - `UniversalChassis/ExHardware/Gimbal.c` 的 `Gimbal_ControlInit()`：大/小 pitch 的位置环、速度环
    改为分别用各自宏初始化，不再把同一个 `PID_InitParam` 同时赋给两个 pitch 的 PID。
  - 注意：`RobotConfig.h` 里 `YAW_POS_KP` 当前文件值为 0（非本次改动），保留未动。

- 2026-XX-XX（上一轮 · 确认点后的追加修改）
  - 用户确认：中位失能大 pitch 不保持；pitch 摇杆用左摇杆横/纵（右摇杆是底盘前后/左右平移）；
    状态 A 关闭底盘跟随自转理解正确；硬件占位参数/PID/NUC 坐标系/pitch 映射等联调项理解一致。
  - 新增逻辑 1（大 pitch 保持“失能位置”）：`Controller_LatchView()` 在进入失能时锁存
    大 pitch 编码器角度（`Controller.ViewBigPitchDisableHold`，`ViewBigPitchDisableHoldValid` 标记是否有效）；
    进入状态 B 时大 pitch 保持目标取该锁存值（未锁存过则退回当前角并补锁存）。
    上电后一直失能时，等大 pitch 反馈上线后锁存一次。编码器反馈需在线才锁存（避免上电锁 0）。
  - 新增逻辑 2（状态 B 禁止小陀螺）：`Controller_UpdateMouseKeyboard()` 中键盘 Ctrl 不再置位
    `isSpinMode`，主循环统一强制 `isSpinMode = RESET`；`ChassisTask.c` 状态 B 只保留正常跟随环，
    原小陀螺分支以注释保留（含恢复方法说明）。
  - 新增调试注释：状态/锁存变量含义、状态 B 观察点（`Controller.View.BigPitch` 与
    `Controller.ViewBigPitchDisableHold` 应一致、`Controller.isSpinMode` 应恒为 0）。
  - 改动文件：`UniversalChassis/Task/ControllerTask.c`、`ControllerTask.h`、`ChassisTask.c`。
  - 未做实机验证（本机无 Keil，需在装有 Keil 的电脑编译并实机联调）。

- 2026-XX-XX（上一轮）
  - 创建 `REDESIGN_CONTEXT.md`；改写第 3.2 节补充 DT7 DBUS 实际开关值（1=上 2=下 3=中）与 CH4 俯仰拨轮；
  - 底盘板：USART3 DBUS 初始化/DMA/IRQ；DM4310 浮点 MIT 驱动移植；**DM4310 输出与反馈分发在 CAN2**；
    Gimbal.h/c 新增三轴控制、继电器、NUC 指令接收、状态/反馈/四元数发送；
    ControllerTask 重写（状态 A/B、继电器 CH4 触发、宏关键鼠/宏开遥控、NUC 目标）；
    ChassisTask 接入 Gimbal_ControlUpdate（2ms）并关闭状态 A 底盘跟随；
    DaemonTask 去掉旧云台在线/图传判断；ShootingTask 增加状态 A 禁拨弹门控；
  - 发射机构板：NUC.c/h 换为参考仓库 v6.2；VisionTask 只做 NUC_Process + yaw/pitch 转发；
    ControllerTask 重写（状态来自底盘 0x036；宏关 NUC HID、宏开底盘转发 DBUS）；
    ShootingTask 门控改用 NUC.FireCtrl.isFireAllowed；InertialTask 增加 0x046/0x047 并调用 NUC_SendConfig；
    Chassis.c 适配新 NUC 字段并新增 0x036/0x060/0x061/0x062/0x070~0x072 接收与转发函数；
    Referee.c 增加裁判负载转发 NUC；DaemonTask 去掉本地遥控重启；GimbalTask 改为空任务；
    DebugTask 停用 USART1 调试帧；RC_DBUS.c 停用本地 DMA 与向底盘转发；
  - 已备份改动前源码（见阶段 0）。
  - 编译：底盘工程 0 Error / 46 Warning；发射机构板工程 0 Error / 53 Warning
    （Keil MDK Plus 5.36，ARMCC 5.06 update 7）。编译日志见仓库根目录
    `chassis_build.log`、`gimbal_build.log`。
  - 修复：云台工程 include 路径 `../../../Uni-Hero` 改为 `../../`（原路径找不到共享 RobotConfig.h）；
    `ChassisBoard_SendNucGimbalCommand` 里对 `__packed` 成员取地址的 memcpy 改为先拷贝到普通 float 局部变量。
  - 额外修正：底盘板 `ControllerTask` 的打滑抑制原先依赖发射机构板回传的 FusionINS 速度（0x041），
    状态 A 无发射机构板时会因速度=0 被限制到 ±1m/s；已改为仅在状态 B 且速度新鲜时启用打滑抑制。
  - 用户补充纠正：**两个 pitch 的 DM4310 接底盘板 CAN2，CAN2 不能关闭**。
    已把 DM4310 的发送句柄从 `hcan1` 改为 `hcan2`，CAN2 接收默认分支调用 `DM4310_TryUpdate()`；
    已删除之前对 CAN2 发送的状态 A/继电器门控（`BoardCommTask` 恢复为始终发送）；
    DM4310 占位 ID 改为 0x003/0x004（反馈）与 0x001/0x002（控制），避开 0x010~0x07F 板间报文；
    状态 A 的 `Controller_IsNormalControlEnabled` 仍只检查低 16 位错误标志。
  - 额外修正：底盘 `Gimbal_ControlUpdate` 受 `Controller_IsNormalControlEnabled` 门控（有错误时失能三轴）。
  - 未完成：实机调参、硬件占位参数确认、实机联调。
  - 待确认的设计点：
    1) 中位失能时 DM4310 发 Disable，大 pitch 不保持；若过渡时脖子下坠，需改为中位保持；
    2) pitch 摇杆仍是“位置映射、松手回中”；若想“点动到固定角后松手保持”需改为速度积分；
    3) 状态 A 关闭了底盘跟随自转，状态 B 保留原跟随/小陀螺（键盘 Ctrl）。

- 2026-XX-XX（上一阶段）
  - 完成需求澄清与三轮方案确认；
  - 明确旧开火链路；确认 S2 上下位含义；确认状态 B 自动切小电脑键鼠；确认继电器 GPIO 与锁存行为。

---

## 9. 本轮修改文件清单

新增：
- `REDESIGN_CONTEXT.md`（本文档）
- `chassis_build.log`、`gimbal_build.log`（编译日志）
- `..\Uni-Hero-CosBehemoth_backup_before_redesign.zip`（改动前源码备份）

共享：
- `RobotConfig.h`

底盘板（`UniversalChassis/`）：
- `Core/Inc/usart.h`、`Core/Src/usart.c`、`Core/Src/main.c`、`Core/Src/stm32f4xx_it.c`
- `Core/Src/can.c`（CAN2 增加 DM4310 反馈分发和新报文分发；CAN2 常开）
- `Task/ControllerTask.c`、`Task/ControllerTask.h`
- `Task/ChassisTask.c`（接入 Gimbal_ControlUpdate、状态 A 关闭跟随、增加 0x060 发送）
- `Task/DaemonTask.c`、`Task/ShootingTask.c`、`Task/BoardCommTask.c`
- `ExHardware/Gimbal.c`、`ExHardware/Gimbal.h`
- `ExHardware/DM4310.c`、`ExHardware/DM4310.h`（换为浮点 MIT 驱动）
- `ExHardware/UniversalMotor.h`、`UserLibrary/Universal.h`、`UserLibrary/Universal.c`
- `ExHardware/RC_DBUS.c`（启动 USART3 DMA；不再把 DT7 键鼠写入全局）

发射机构板（`UniversalGimbal/`）：
- `Core/Src/usart.c`、`Core/Src/can.c`、`USB_DEVICE/App/usbd_cdc_if.c`
- `Task/ControllerTask.c`、`Task/ShootingTask.c`、`Task/VisionTask.c`、`Task/VisionTask.h`
- `Task/InertialTask.c`、`Task/DaemonTask.c`、`Task/DebugTask.c`、`Task/GimbalTask.c`
- `ExHardware/NUC.c`、`ExHardware/NUC.h`（换为参考仓库 v6.2）
- `ExHardware/Chassis.c`、`ExHardware/Chassis.h`、`ExHardware/Referee.c`
- `ExHardware/RC_DBUS.c`（停用本地 DMA、键鼠写入、向底盘转发）
- `MDK-ARM/UniversalGimbal.uvprojx`（include 路径改为 `../../` 以找到共享 RobotConfig.h）

编译命令（Keil MDK Plus 5.36）：
```
UV4.exe -b UniversalChassis\MDK-ARM\UniversalChassis.uvprojx -j0 -o chassis_build.log
UV4.exe -b UniversalGimbal\MDK-ARM\UniversalGimbal.uvprojx -j0 -o gimbal_build.log
```
结果：两个工程均 0 Error。
