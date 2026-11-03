#include "app_chassis_force.h"
#include "app_cfg.h"
#include "app_chassis_force_def.h" // 宏 + 类型（实体定义在本文件）
#include "app_chassis_feedback.h"
#include "app_chassis_fsm.h"
#include "app_chassis_force_loop.h"
#include "app_chassis_output.h"
#include "app_chassis_power.h"
//
#include "app.h"       // gimbal2chassis_data_t / chassis2gimbal_data_t / robot_mode
#include "robot_def.h" // IMU 安装方向与位置宏
#include "lib_math.h"
#include "lib_pid.h" // 云台跟随：角度误差 → 自转角速度
#include "bsp_sys_status.h"
#include "bsp_gpio.h"
#include "hal_gpio.h" // 光电门引脚运行期切成输入（CubeMX 里是 PWM 复用脚）
#include "bsp_dwt.h"
#include "bsp_log.h"
#include "drv_djimotor_broadcast.h"
#include "drv_lkmotor_broadcast.h"
#include "drv_rsmotor.h" // 云台 yaw RS05：本板只读反馈，不发送

#include "drvlib_bmi088_kalman.h"
#include "drvlib_motor.h"
#include "lib_chassis.h" // LibChassisInstance_s / 半舵几何
#include "lib_chassis_half_rudder.h"

#include "drv_comm.h"
#include "comm_media_can_idseq.h"
#include "comm_proto_ext.h"
#include "drv_vofa.h"
#include "drv_super_cap_yq2027.h"

#include <string.h>

/* 换向决策里用 g_chassis_feedback.wheel[i] 按舵轮序号取轮向反馈：两套轮序必须一致 */
_Static_assert((int)LIB_CHASSIS_HALF_RUDDER_L == (int)APP_WHEEL_L, "wheel order mismatch: L");
_Static_assert((int)LIB_CHASSIS_HALF_RUDDER_R == (int)APP_WHEEL_R, "wheel order mismatch: R");

/* 日志实例（校准超时/故障上报；LOG_UART 未开时不发射代码） */
LOG_INSTANCE_DEF(g_chassis_log, "chassis", 20);

/*============================ 全局变量 / 常量 ============================*/
/* 原 app_chassis_force_def.c 的实体定义集中在这里：
 * 类型与宏在 app_chassis_force_def.h，实体只在真正使用它们的 .c 中定义。 */

/*---------------- 云台↔底盘通信 ----------------*/
/* CAN1 / IDSEQ / PROTO_EXT。底盘 tx_id=0x110 段、rx_id=0x100 段（云台侧对调）；
 * 线上帧 = [0xA5][seq][汉明编码区 E][CRC8][0x5A]，payload 就是下面两个业务结构体。
 * 云台→底盘 18B（enabled + vx/vy/w/yaw + power_boost；w 是速度前馈，yaw 是目标偏角），
 * 底盘→云台 12B（vx/vy/w）。
 * CAN1 上还有经典 CAN 的 RS05，故介质必须 CLASSIC，不能开 FD。 */
COMM_DEF(gimbal_comm, MEDIA_CAN_IDSEQ, EXT, EXT, gimbal2chassis_data_t, 18, chassis2gimbal_data_t, 12, UNPACK_IN_ISR);

gimbal2chassis_data_t g_gimbal2chassis_data = {0};      // 云台→底盘：速度指令 + 档位
volatile robot_mode g_gimbal_mode_rx = robot_mode_stop; // 接收回调写的档位原始副本
chassis2gimbal_data_t g_chassis2gimbal_data = {0};      // 底盘→云台：速度反馈

/*---------------- 常量 ----------------*/
/* 4x4 齐次变换：p_chassis = R · p_imu + t。
 * R 的三列 = IMU 的 x/y/z 轴在底盘系中的方向（宏在 robot_def.h）：
 *     x_imu = (−1, 1, 0)/√2   y_imu = (1, 1, 0)/√2   z_imu = (0, 0, −1)
 *     t     = IMU 中心在底盘系的位置。
 * 陀螺/加速度是方向量，用 Lib_Math_Mat4MulDir（不带平移）；
 * 点是位置量，用 Lib_Math_Mat4MulPoint（带平移）。 */
const matrix4_t g_imu_to_chassis = {
    .data =
        {
            {CHASSIS_IMU_X_AXIS_X, CHASSIS_IMU_Y_AXIS_X, CHASSIS_IMU_Z_AXIS_X, CHASSIS_IMU_POS_X},
            {CHASSIS_IMU_X_AXIS_Y, CHASSIS_IMU_Y_AXIS_Y, CHASSIS_IMU_Z_AXIS_Y, CHASSIS_IMU_POS_Y},
            {CHASSIS_IMU_X_AXIS_Z, CHASSIS_IMU_Y_AXIS_Z, CHASSIS_IMU_Z_AXIS_Z, CHASSIS_IMU_POS_Z},
            {0.0f, 0.0f, 0.0f, 1.0f},
        },
};

/* 底盘车架上那颗 BMI088 的静态零偏（2026-10-17，ignore/chassis_data/imu.csv）
 * 录制条件：静置 112s、约 33℃、IMU 倒装（+z 朝下）。地面轻微不平按水平处理；
 * 陀螺零偏与安装倾角无关，故这里只标零偏，acc 的六位置标定尚未做。 */
const BMI088_Calib_s g_bmi088_calib = {
    .gyro = {.bias = {-0.000721f, -0.000027f, -0.000445f}},
};

/*---------------- 运行状态 ----------------*/
/* 反馈处理结果：底盘系 IMU、驱动轮反馈、正解状态、twist。
 * 滤波/差分等内部状态封装在 app_chassis_feedback.c。 */
ChassisFeedback_s g_chassis_feedback;

/*---------------- 力控 ----------------*/
/* 闭环（PID + 前馈）在 app_chassis_force_loop.c，方案开关见 app_chassis_force_def.h 的
 * CHASSIS_CLOSED_LOOP_SCHEME 与 CHASSIS_FORCE_* 宏。
 * 前馈三组系数（摩擦/惯性/重力）按用户要求先全 0；
 * 标定后在这里改，或运行期用调试器改。 */
ChassisForceCfg_s g_chassis_force_cfg = {
    .friction_x = 0.0f, // N
    .friction_y = 0.0f, // N
    .friction_w = 0.0f, // N·m

    .mass = 0.0f,      // kg
    .inertia_z = 0.0f, // kg·m²

    .gravity_x = 0.0f, // N
    .gravity_y = 0.0f, // N
};

/* 实测底盘速度：vx/vy 来自轮速正解，w 由 IMU 底盘系 z 轴角速度覆盖 */
vector3_t g_chassis_twist_fb;
/* 力控输出广义力 (fx, fy, mw) */
vector3_t g_chassis_wrench;
/* 输出：速度逆解目标、±180° 分支状态、轮缘力矩分配结果。
 * 几何/分配计算在 app_chassis_output.c，这里只保存结果供下发与遥测。 */
ChassisOutput_s g_chassis_output;
/* 功率预测输出：只给 VOFA/调试，不参与任何控制计算 */
ChassisPowerOutput_s g_chassis_power;
/* 功率限幅输出：本拍诊断；tau_out 在驱动轮下发前写回 setref */
ChassisPowerLimitOutput_s g_chassis_power_limit;

/*---------------- 校准 ----------------*/

uint8_t g_rudder_l_gate_state; // 上一拍光电门电平（判 1→0 下降沿）
uint8_t g_rudder_r_gate_state;
uint8_t g_rudder_l_inited; // 1 = 左舵已在光电门沿完成零点标定
uint8_t g_rudder_r_inited;

float g_rudder_l_setref; // 本拍舵向给定（电机侧 rad 或速度，取决于状态）
float g_rudder_r_setref;
float g_wheel_l_setref; // 本拍驱动轮给定力矩 (Nm)
float g_wheel_r_setref;

/*============================ 电机实例 ============================*/
// 舵向：DJI M3508（C620），id2 / id4，共用 0x200 广播帧
DRV_DJIMOTOR_BROADCAST_INSTANCE_DEF(rudder_l_motor);
DRV_DJIMOTOR_BROADCAST_INSTANCE_DEF(rudder_r_motor);
DRV_DJIMOTOR_BROADCAST_GROUP_DEF(rudder_motor_group);

// 驱动轮：LK MF7015 直驱，id1 / id2，共用 0x280 转矩广播帧
DRV_LKMOTOR_BROADCAST_INSTANCE_DEF(wheel_l_motor);
DRV_LKMOTOR_BROADCAST_INSTANCE_DEF(wheel_r_motor);
DRV_LKMOTOR_BROADCAST_GROUP_DEF(wheel_motor_group);

// 舵向控制核：位置/速度两级级联（drvlib_motor 只算控制量，不碰协议）
DRVLIB_MOTOR_INSTANCE_DEF(rudder_l_ctrl);
DRVLIB_MOTOR_INSTANCE_DEF(rudder_r_ctrl);

// 云台 yaw：RS05，与云台共用一个 CAN1；本板只注册接收，从不 Send
DRV_RSMOTOR_INSTANCE_DEF(gimbal_yaw_motor);

// 超级电容：YQ2027，CAN2，命令/新格式反馈都用 0x052
SUPER_CAP_YQ2027_INSTANCE_DEF(super_cap);

/* 超级电容最新反馈（每拍刷新，供调试器/后续功率策略使用） */
SuperCapYq2027Data_s g_super_cap_data;
/* 周期下发的使能命令：drv 不自动发送，内容在此固定 */
static SuperCapYq2027Command_s s_super_cap_cmd;

// 半舵运动学内核：正解（轮速+舵角 → vx/vy）与后续的力分配共用
static LibChassisInstance_s s_chassis;

#if CHASSIS_POWER_LIMIT_ENABLE && (CHASSIS_POWER_LIMIT_SOURCE == CHASSIS_POWER_LIMIT_SOURCE_RULE)
/**
 * @brief 比赛功率上限来源（预留）
 * TODO(比赛): 接裁判系统 0x0201 chassis_power_limit / 0x0202 buffer_energy，
 *             或按 2027 规则表查表。2027 数值未定，v1 先返回固定值。
 */
static float Power_LimitFromRule(void)
{
    return CHASSIS_POWER_LIMIT_FIXED_W;
}
#endif

/*============================ 光电门 ============================*/
/* DJI_C：左舵 PI6（TIM8_CH2）→ GPIO_PWM_6，右舵 PI7（TIM8_CH3）→ GPIO_PWM_7。
 * 这两脚在 CubeMX 里配成 TIM8 的 AF_PP 复用输出，TIM8 没启动时引脚被推挽拉低，
 * 光电门电平读不出来 ⇒ 初始化时用 hal_gpio 切成输入（不配中断，控制任务轮询）。
 * 回调置 NULL，不占 EXTI 分发；取 1→0 下降沿作零点。 */
GPIO_INSTANCE_DEF(rudder_l_gate_io);
GPIO_INSTANCE_DEF(rudder_r_gate_io);

/**
 * @brief 把光电门引脚从 CubeMX 的 TIM8 复用输出切成浮空输入
 * @param gpio_e 板载 GPIO 枚举（GPIO_PWM_6/7，映射见 bsp_map）
 * @note 光电门自己推挽驱动，故 NOPULL；若改用开漏传感器要改成 GPIO_PULLUP。
 */
static void ChassisGatePinInit(BoardGPIO_e gpio_e)
{
    GPIO_InitTypeDef gate_pin = {0};
    gate_pin.Mode = GPIO_MODE_INPUT;
    gate_pin.Pull = GPIO_NOPULL;
    gate_pin.Speed = GPIO_SPEED_FREQ_LOW;
    BSP_ASSERT_APP_CALL(HalGpioReconfigure(gpio_map[gpio_e].port, gpio_map[gpio_e].pin, &gate_pin));
}

/*============================ 云台↔底盘通信 ============================*/
/* 实例、收发数据与类型都在本文件/def.h；
 * 这里只保留接收回调（ISR 上下文，必须短小）。 */
static void GimbalRecvOnFrame(const uint8_t *payload)
{
    gimbal2chassis_data_t frame;

    memcpy(&frame, payload, sizeof(frame));
    g_gimbal_mode_rx = frame.enabled;
    g_gimbal2chassis_data = frame;
}

/**
 * @brief 云台相对底盘的实测夹角 θ (rad)，逆时针为正
 *
 * 直接读共享 CAN1 上 RS05 的反馈，不走云台帧里的角度字段：
 *   - drv 层给的是协议原值 raw ∈ [-pos_max, +pos_max]；
 *   - 云台侧 drvlib 配了 feedback_direction = REVERSE，内部关节角 = wrap(-raw)；
 *   - 两板再各自扣同一个机械偏置 ⇒ θ = wrap(-raw - offset)。
 * 必须保持与云台侧同源，否则跟随会差一个符号/偏置角。
 *
 * timestamp_us == 0 表示还没收到过反馈。此时返回 0（不跟随），
 * 比返回一个"raw=0 的假角度"安全：raw=0 会算成 -offset，白给一个转动指令。
 */
static float ChassisGimbalThetaActual(void)
{
    const DrvRSMotorData_s data = DrvRSMotorGetData(&gimbal_yaw_motor);

    if (0 == data.timestamp_us)
        return 0.0f;

    return Lib_Math_WrapAngleNegPIToPI(-data.position - CHASSIS_GIMBAL_OFFSET);
}

/* 云台跟随 PID：输入角度误差，输出自转角速度 (rad/s)。
 *   error = θ_实测 − θ_ref（lib_pid 内部是 setpoint − measure，
 *           故调用时把 θ 传 setpoint、θ_ref 传 measure，见 ChassisWCommand）。
 *   - error_normalize_range = 2π：把 ±π 边界折叠成最短角；
 *   - 死区只作用于 PID 反馈部分；前馈 w 在库外相加，不会被死区吃掉；
 *   - 输出限幅 ±CHASSIS_FOLLOW_W_LIMIT，防止 PID 自身发散；
 *   - D 默认 0：θ/θ_ref 做了 ±π 折叠，跨边界测量值会跳 2π（见 def.h）。 */
static PIDInstance s_gimbal_follow_pid;
static const PID_Init_Config_s s_gimbal_follow_pid_cfg = {
    .kp = CHASSIS_FOLLOW_KP,
    .ki = CHASSIS_FOLLOW_KI,
    .kd = CHASSIS_FOLLOW_KD,
    .integral_limit = CHASSIS_FOLLOW_I_LIMIT,
    .deadband = CHASSIS_FOLLOW_DEADZONE,
    .error_normalize_range = 2.0f * (float)M_PI,
    .out_max = CHASSIS_FOLLOW_W_LIMIT,
    .out_min = -CHASSIS_FOLLOW_W_LIMIT,
    .config_mask = PID_ENABLE_ERROR_NORMALIZE |
                   PID_ENABLE_DEADBAND |
                   PID_ENABLE_INTEGRAL_LIMIT |
                   PID_ENABLE_OUTPUT_LIMIT,
};
static robot_mode s_gimbal_follow_mode_last = robot_mode_stop;

/**
 * @brief 底盘自转角速度给定 (rad/s)：云台速度前馈 + 本板 yaw 角度 PID
 *
 *   e     = wrap(θ_实测 − θ_ref)
 *   w_out = w_前馈 + PID(e)      （w 与 PID 输出同量纲，直接相加）
 *
 *   normal/hole：θ_ref = 0，把实测角拉回 0；合成量统一限幅
 *   gyro       ：θ_ref 随云台帧斜坡变化，PID 只修残差；前馈是定值自转，
 *                可能大于跟随限幅，故只限幅 PID 输出，不压前馈
 *   stop/其他  ：0，并清 PID 状态
 *
 * θ_实测 由本板直接读 RS05（ChassisGimbalThetaActual），θ_ref 与 w_前馈来自云台帧。
 * 模式取 g_gimbal_mode_rx（接收回调写的原始档位），与状态机判据同源：
 * SAFE 动作会清 g_gimbal2chassis_data 的指令，不能拿它判模式。
 *
 * @param dt_s 控制周期 (s)，PID 积分/微分用
 * @param run  1 = 底盘处于 RUN，允许跟随；0 = 清 PID 状态并输出 0
 */
static float ChassisWCommand(float dt_s, uint8_t run)
{
    const robot_mode mode = g_gimbal_mode_rx;
    const uint8_t follow_mode =
        (uint8_t)((robot_mode_normal == mode) || (robot_mode_hole == mode) || (robot_mode_gyro == mode));

    if ((0u == run) || (0u == follow_mode))
    {
        LibPIDReset(&s_gimbal_follow_pid);
        s_gimbal_follow_mode_last = mode;
        return 0.0f; // stop / 未运行 / 未知档位
    }

    // 档位切换（normal ↔ gyro ↔ hole）：清掉上一档的积分与滤波状态
    if (mode != s_gimbal_follow_mode_last)
    {
        LibPIDReset(&s_gimbal_follow_pid);
        s_gimbal_follow_mode_last = mode;
    }

    const float theta = ChassisGimbalThetaActual();
    const float target = Lib_Math_WrapAngleNegPIToPI(g_gimbal2chassis_data.yaw);

    /* lib_pid 的 error = setpoint − measure；本环要 e = θ − θ_ref，
     * 所以把实测 θ 传 setpoint、目标 θ_ref 传 measure（积分/微分随之一致）。 */
    const float pid_out = LibPIDCalculate(&s_gimbal_follow_pid, theta, target, 0.0f, dt_s);

    // w 是速度前馈：放在库外相加，PID 死区内也保留前馈
    float w = g_gimbal2chassis_data.w + pid_out;

    // normal/hole 的合成量整体限幅，防打滑也防标定发散的抖动；
    // gyro 的前馈是自转指令本身，不能被跟随限幅压掉
    if (robot_mode_gyro != mode)
        w = Lib_Math_Clamp(w, -CHASSIS_FOLLOW_W_LIMIT, CHASSIS_FOLLOW_W_LIMIT);

    return w;
}

/*============================ 底盘 IMU ============================*/
BMI088_KALMAN_INSTANCE_DEF(bmi088);

/*============================ 杆臂补偿 ============================*/
/* a_imu = a_center + α×r + ω×(ω×r)（r = IMU 相对底盘中心的位置）
 * ⇒ a_center = a_imu − α×r − ω×(ω×r)
 * α 由底盘系 gyro 差分得到；差分对噪声敏感，先经一阶低通再乘 r。
 * 滤波/限幅参数见 app_chassis_force_def.h 的 CHASSIS_IMU_ALPHA_*；
 * 安装矩阵/IMU 标定值/观测状态都在本文件。 */

/*============================ 云台链路在线 ============================*/
/* 看门狗实例内嵌在 media 基类里，收帧时由 comm 层统一喂狗。
 * daemon_reload 为 0 时后端会把阈值提升为 100ms；未挂 daemon 则按在线处理。 */
static uint8_t GimbalCommIsOnline(void)
{
    const CommMedia *media = (const CommMedia *)gimbal_comm.media; // 首成员即 CommMedia 基类
    return (uint8_t)((media != NULL && media->daemon != NULL) ? DaemonIsOnline(media->daemon) : 1);
}

/*============================ 舵向零点标定 ============================*/
/**
 * @brief 光电门跳变沿处重标零点：把当前读数改成"正前方 + 机械偏置"对应的位置
 * @param rudder 舵向控制核（位置后处理在它内部，M3508 增量编码器上电无绝对零点）
 * @param offset_deg 跳变沿 → 正前方 的舵轮角度偏置（°，见 robot_def.h）
 * @note position = wrap((多圈累加 + position_offset) * feedback_direction)，故要让读数等于
 *       target，position_offset 的增量须除以 feedback_direction。
 * @note data.position 是 SetRef 时刷新的缓存；标定发生在 SetRef 之后，需同步改本拍缓存，
 *       否则下一拍（已切 RUN）会拿旧偏置的位置去解算。
 * @note 下降沿由控制任务（2ms）轮询得到，采样滞后最多 2ms；扫描 24rad/s（电机侧）
 *       对应最大零点误差 0.048rad ≈ 0.34°（舵轮），对力控足够，不做补偿。
 */
static void RudderCalibrateOffset(DrvlibMotorInstance *rudder, float offset_deg)
{
    const float position_now = (float)rudder->data.position; // 触发瞬间读数（已含方向/偏置/归一化）
    const float target = STEER_WHEEL_DEG_TO_MOTOR_RAD(offset_deg);
    rudder->cfg.position_offset += (target - position_now) / (float)rudder->cfg.feedback_direction;
    rudder->data.position += (double)(target - position_now);
}

static void RudderCalibrateOffset_l(void)
{
    RudderCalibrateOffset(&rudder_l_ctrl, RUDDER_ZERO_OFFSET_L_DEG);
    g_rudder_l_inited = 1;
}

static void RudderCalibrateOffset_r(void)
{
    RudderCalibrateOffset(&rudder_r_ctrl, RUDDER_ZERO_OFFSET_R_DEG);
    g_rudder_r_inited = 1;
}

/**
 * @brief 校准判据：光电门 1→0 下降沿处重标零点并置完成标志
 * @note 必须在舵向 SetRef **之后**调用：标定读的是控制核本拍刚刷新的 data.position。
 */
static void ChassisCalibPollGate(void)
{
    if ((g_rudder_l_gate_state == 1) && (GPIORead(&rudder_l_gate_io) == 0))
    {
        RudderCalibrateOffset_l();
    }
    if ((g_rudder_r_gate_state == 1) && (GPIORead(&rudder_r_gate_io) == 0))
    {
        RudderCalibrateOffset_r();
    }
    // 记录本次电平，供下拍判边沿
    g_rudder_l_gate_state = (uint8_t)GPIORead(&rudder_l_gate_io);
    g_rudder_r_gate_state = (uint8_t)GPIORead(&rudder_r_gate_io);
}

/*============================ 顶层状态机回调（app 侧动作） ============================*/
/* 状态迁移/计时/派发在 app_chassis_fsm.c；这里只提供四个条件采样和进入动作，
 * 模块不直接碰电机/通信实例。
 *
 * 状态 = 底盘"现在能干的事"，不是云台下发的档位：
 *   CAL   上电校准：两舵轮扫描找光电门零点（此时不理会云台在线与否）
 *   FAULT 校准失败（连续超时）：失能 + 给定清零，终态（需复位重启再标）
 *   SAFE  已标定但不可动：云台掉线 或 云台下发 stop —— 失能 + 给定清零 + 作废指令
 *   RUN   已标定且可动：力控/解算入口（正解 → 广义力 → 分配 → 换向决策 → 下发）
 * ⚠ 校准是"上电即可做、与云台无关"的第一步：云台常没上电，故 CAL 不受 online 影响。 */

/*---------------- 状态条件采样 ----------------*/
static uint8_t ChassisInputCalibrated(void *user)
{
    (void)user;
    return (uint8_t)(g_rudder_l_inited && g_rudder_r_inited);
}

static uint8_t ChassisInputOnline(void *user)
{
    (void)user;
    return (uint8_t)GimbalCommIsOnline();
}

static uint8_t ChassisInputStopped(void *user)
{
    (void)user;
    /* 档位取 g_rudder_mode_rx（接收回调写的原始副本），**不能取 g_gimbal2chassis_data.enabled**：
     * 采样发生在状态动作之后（SAFE 先把指令清零作废，再走到这里），若判据用同一份数据，
     * SAFE 每拍都会读到自己刚写下的 stop ⇒ stopped 恒 1 ⇒ 永远出不去。
     * 档位是"对端说了什么"，只能由接收回调更新，与"本拍要不要执行"必须分开存。 */
    return (uint8_t)(g_gimbal_mode_rx == robot_mode_stop);
}

/*---------------- 状态进入动作 ----------------*/
/* 进入运行态：舵向从"纯速度环扫描"切回"位置+速度环"（只改掩码，不重配 PID）。 */
static void ChassisActionRunEntry(void *user)
{
    (void)user;
    rudder_l_ctrl.cfg.loop_type = DRVLIB_MOTOR_LOOP_ANGLE | DRVLIB_MOTOR_LOOP_SPEED;
    rudder_r_ctrl.cfg.loop_type = DRVLIB_MOTOR_LOOP_ANGLE | DRVLIB_MOTOR_LOOP_SPEED;
}

/* 进入故障（终态）：上报一次。失能 + 给定清零在主循环 FAULT 分支里做。 */
static void ChassisActionFaultEntry(void *user)
{
    (void)user;
    BSPLOG(&g_chassis_log, LOG_LEVEL_ERROR, "cal fault: no photogate edge after %u retries x %u ticks; chassis disabled, reset MCU to retry",
           (unsigned)CHASSIS_CAL_MAX_RETRIES, (unsigned)CHASSIS_CAL_TIMEOUT_TICKS);
}

/* 单次校准超时：只重试，不判死。 */
static void ChassisActionCalTimeout(uint8_t retries, void *user)
{
    (void)user;
    BSPLOG(&g_chassis_log, LOG_LEVEL_WARNING, "cal timeout #%u/%u, keep scanning", (unsigned)retries, (unsigned)CHASSIS_CAL_MAX_RETRIES);
}

/*---------------- 电机使能 ----------------*/
/* 驱动轮是纯力矩协议（无使能开关），"失能"= 每拍 SetRef(0)+GroupSend；
 * 这里只管舵向控制核的软件使能。检查 enable 是为了不每拍重置 PID / 低通状态。 */
static void ChassisRudderDisable(void)
{
    if (rudder_l_ctrl.enable)
    {
        DrvlibMotorDisable(&rudder_l_ctrl);
    }
    if (rudder_r_ctrl.enable)
    {
        DrvlibMotorDisable(&rudder_r_ctrl);
    }
}

void AppChassisInit(void)
{
    /* ---- 云台跟随 PID：角度误差 → 自转角速度（参数见 def.h 的 CHASSIS_FOLLOW_*）---- */
    LibPIDInit(&s_gimbal_follow_pid, &s_gimbal_follow_pid_cfg);

    /* ---- 半舵运动学内核：几何尺寸全部来自 robot_def.h ----
     * 内侧按"每组 1 个舵轮 2 行约束"组装，2 组共 4 行 3 未知量；
     * 正解即最小二乘里程计，后续力分配共用同一份几何。 */
    LibChassisHalfRudderGeom_s chassis_geom = {
        .l_pos_x = CHASSIS_RUDDER_L_POS_X,
        .l_pos_y = CHASSIS_RUDDER_L_POS_Y,
        .r_pos_x = CHASSIS_RUDDER_R_POS_X,
        .r_pos_y = CHASSIS_RUDDER_R_POS_Y,
        .radius = CHASSIS_WHEEL_RADIUS,
    };
    BSP_ASSERT_APP_CALL(LibChassisHalfRudderInit(&s_chassis, &chassis_geom));

    /* ---- 输出：速度逆解 + 力投影（复用同一份几何内核） ---- */
    const ChassisOutputCfg_s output_cfg = {
        .chassis = &s_chassis,
    };
    ChassisOutputInit(&output_cfg);

    /* ---- 舵向：DJI 广播 ---- */
    BSP_ASSERT_APP_CALL(DrvDJIMotorBroadcastRegister(&rudder_l_motor));
    BSP_ASSERT_APP_CALL(DrvDJIMotorBroadcastRegister(&rudder_r_motor));

    DrvDJIMotorBroadcastConfig_s rudder_l_cfg = {
        .group = &rudder_motor_group,
        .can_e = CAN_2,
        .model = DRV_DJI_MODEL_M3508,
        .motor_id = 2,
        .torque_constant = 1, // 待标定
        .reload_count = 100,
        .fault_action = DAEMON_FAULT_NONE,
        .timeout_ms = 1,
    };
    DrvDJIMotorBroadcastConfig_s rudder_r_cfg = {
        .group = &rudder_motor_group,
        .can_e = CAN_2,
        .model = DRV_DJI_MODEL_M3508,
        .motor_id = 4,
        .torque_constant = 1, // 待标定
        .reload_count = 100,
        .fault_action = DAEMON_FAULT_NONE,
        .timeout_ms = 1,
    };
    BSP_ASSERT_APP_CALL(DrvDJIMotorBroadcastConfig(&rudder_l_motor, &rudder_l_cfg));
    BSP_ASSERT_APP_CALL(DrvDJIMotorBroadcastConfig(&rudder_r_motor, &rudder_r_cfg));

    /* ---- 驱动轮：LK 广播（纯转矩，力控由 app 直接给） ---- */
    BSP_ASSERT_APP_CALL(DrvLKMotorBroadcastRegister(&wheel_l_motor));
    BSP_ASSERT_APP_CALL(DrvLKMotorBroadcastRegister(&wheel_r_motor));

    DrvLKMotorBroadcastConfig_s wheel_l_cfg = {
        .group = &wheel_motor_group,
        .can_e = CAN_2,
        .motor_id = 1,
        .torque_constant = 0.28f, // MF7015-24V-23T
        .reload_count = 100,
        .fault_action = DAEMON_FAULT_NONE,
        .timeout_ms = 1,
    };
    DrvLKMotorBroadcastConfig_s wheel_r_cfg = {
        .group = &wheel_motor_group,
        .can_e = CAN_2,
        .motor_id = 2,
        .torque_constant = 0.28f,
        .reload_count = 100,
        .fault_action = DAEMON_FAULT_NONE,
        .timeout_ms = 1,
    };
    BSP_ASSERT_APP_CALL(DrvLKMotorBroadcastConfig(&wheel_l_motor, &wheel_l_cfg));
    BSP_ASSERT_APP_CALL(DrvLKMotorBroadcastConfig(&wheel_r_motor, &wheel_r_cfg));

    /* ---- 超级电容：YQ2027（CAN2，命令 0x061 / 反馈 0x052）----
     * 2026-10-21 起只有这一套格式：主控发 0x061，超电固定回 0x052。 */
    BSP_ASSERT_APP_CALL(SuperCapYq2027Register(&super_cap));

    const SuperCapYq2027Config_s super_cap_cfg = {
        .can_e = CAN_2,
        .tx_id = SUPER_CAP_YQ2027_TX_ID_DEFAULT, // 0x061
        .rx_id = SUPER_CAP_YQ2027_RX_ID_DEFAULT, // 0x052
        .timeout_ms = 1,
        .reload_count = 100,
        .fault_action = DAEMON_FAULT_NONE,
    };
    BSP_ASSERT_APP_CALL(SuperCapYq2027Config(&super_cap, &super_cap_cfg));

    s_super_cap_cmd = (SuperCapYq2027Command_s){
        .enable_dcdc = 1,
        .clear_error = 1,
        .enable_active_charging_limit = 1,
        .active_charging_limit_ratio = 255,
        .referee_power_limit = CHASSIS_SUPER_CAP_REFEREE_POWER_LIMIT_W,
        .referee_energy_buffer = 0,
    };

#if CHASSIS_POWER_PREDICT_ENABLE || CHASSIS_POWER_LIMIT_ENABLE
    /* ---- 功率预测 + 限幅：RLS 只辨识 k1/k2（k3 需静态标定）----
     * 预测输出 P_fb/P_cmd 给遥测；限幅在驱动轮下发前裁 τ_cmd。
     * 只开限幅时 RLS 初值即固定参数模型，见 app_chassis_power.h。 */
    const ChassisPowerCfg_s power_cfg = {
        .k3_w = CHASSIS_POWER_RLS_K3_W,
        .k1_init_nm = CHASSIS_POWER_RLS_K1_INIT_NM,
        .k2_init_w_per_nm2 = CHASSIS_POWER_RLS_K2_INIT_W_PER_NM2,
        .mech_gain = CHASSIS_POWER_MECH_GAIN,
        .lambda = CHASSIS_POWER_RLS_LAMBDA,
        .p_init = CHASSIS_POWER_RLS_P_INIT,
        .p_min = CHASSIS_POWER_RLS_P_MIN,
        .p_max = CHASSIS_POWER_RLS_P_MAX,
        .param_min = CHASSIS_POWER_RLS_PARAM_MIN,
        .param_max = CHASSIS_POWER_RLS_PARAM_MAX,
        .innovation_limit_w = CHASSIS_POWER_RLS_INNOV_LIMIT_W,
        .lpf_rc_s = CHASSIS_POWER_RLS_LPF_RC_S,
        .rls_period_s = CHASSIS_POWER_RLS_PERIOD_S,
        .meas_min_abs_w = CHASSIS_POWER_RLS_MEAS_MIN_ABS_W,
        .meas_min_w = CHASSIS_POWER_RLS_MEAS_MIN_W,
        .meas_max_w = CHASSIS_POWER_RLS_MEAS_MAX_W,
        .motion_min_sum_radps = CHASSIS_POWER_RLS_MOTION_MIN_RADPS,
        .torque_gate_max_nm = CHASSIS_POWER_RLS_TORQUE_GATE_NM,
        .cmd_torque_limit_nm = CHASSIS_POWER_RLS_CMD_TORQUE_LIMIT_NM,
        .wheel_timeout_us = CHASSIS_POWER_RLS_WHEEL_TIMEOUT_US,
        .supercap_timeout_us = CHASSIS_POWER_RLS_SUPERCAP_TIMEOUT_US,
        .warmup_ticks = CHASSIS_POWER_RLS_WARMUP_TICKS,
        .reversal_holdoff_ticks = CHASSIS_POWER_RLS_REVERSAL_TICKS,
        .update_enable = CHASSIS_POWER_RLS_UPDATE_ENABLE,
        .limit_fixed_w = CHASSIS_POWER_LIMIT_FIXED_W,
        .limit_margin_w = CHASSIS_POWER_LIMIT_MARGIN_W,
        .limit_min_w = CHASSIS_POWER_LIMIT_MIN_W,
        .limit_tau_eps_nm = CHASSIS_POWER_LIMIT_TAU_EPS_NM,
    };
    BSP_ASSERT_APP_CALL(ChassisPowerInit(&power_cfg));
#endif

    /* ---- 舵向控制核（drvlib_motor）：左右舵同参数 ----
     * loop_type   ANGLE|SPEED 两环都建（校准期临时收窄成 SPEED，进 RUN 时恢复）
     * 位置模式    WRAP 360°：窗口 ±π×减速比，跨度 = 舵轮整圈 2π（电机 16π）
     *             换向决策的 φ/φ+180° 两个等价解都在窗口内，可连续绕整圈
     * position_span 单圈 2π（M3508 编码器跨度），供多圈累加
     * 方向        见 CHASSIS_RUDDER_x_DIR（motor/feedback 成对）
     * 低通        速度/电流 20ms（沿用旧整定）
     * Config 会自动给位置/速度环补 TRAPEZOID_INTEGRAL，WRAP 下再给位置环补误差归一化。 */
    DrvlibMotor_Config_s rudder_ctrl_cfg = {
        .loop_type = DRVLIB_MOTOR_LOOP_ANGLE | DRVLIB_MOTOR_LOOP_SPEED,
        .motor_direction = (DrvlibMotorDirection_e)CHASSIS_RUDDER_L_DIR,    // 输出方向
        .feedback_direction = (DrvlibMotorDirection_e)CHASSIS_RUDDER_L_DIR, // 反馈方向
        .position_mode = DRVLIB_MOTOR_POS_WRAP,
        .angle_limit_min = CHASSIS_STEER_WRAP_MIN, // 舵轮 −180°（电机侧 −8π）
        .angle_limit_max = CHASSIS_STEER_WRAP_MAX, // 舵轮 +180°（电机侧 +8π）
        .position_span = M_2PI,                    // 单圈 2π，供多圈累加
        .position_offset = 0.0f,                   // 光电门标定时由 RudderCalibrateOffset 改写
        .lpf_enable = DRVLIB_MOTOR_LPF_ENABLE,
        .lpf_rc = 0.02f,
        .angle_feedforward_src = DRVLIB_MOTOR_FF_DISABLE,
        .speed_feedforward_src = DRVLIB_MOTOR_FF_DISABLE,
        .current_feedforward_src = DRVLIB_MOTOR_FF_DISABLE,
        .pid =
            {
                [DRVLIB_MOTOR_STAGE_SPEED] =
                    {
                        .kp = CHASSIS_RUDDER_PID_SPEED_KP,
                        .ki = CHASSIS_RUDDER_PID_SPEED_KI,
                        .kd = CHASSIS_RUDDER_PID_SPEED_KD,
                        .integral_limit = CHASSIS_RUDDER_PID_SPEED_INTEGRAL_LIMIT,
                        .coef_a = CHASSIS_RUDDER_PID_SPEED_COEF_A,
                        .coef_b = CHASSIS_RUDDER_PID_SPEED_COEF_B,
                        .d_lpf_rc = CHASSIS_RUDDER_PID_SPEED_D_LPF_RC,
                        .out_lpf_rc = CHASSIS_RUDDER_PID_SPEED_OUT_LPF_RC,
                        .deadband = CHASSIS_RUDDER_PID_SPEED_DEADBAND,
                        .error_normalize_range = CHASSIS_RUDDER_PID_SPEED_ERR_NORM_RANGE,
                        .out_max = CHASSIS_RUDDER_PID_SPEED_OUT_MAX,
                        .out_min = CHASSIS_RUDDER_PID_SPEED_OUT_MIN,
                        .config_mask = PID_ENABLE_TRAPEZOID_INTEGRAL |   // 梯形积分
                                       PID_ENABLE_INTEGRAL_LIMIT |       // 积分限幅
                                       PID_ENABLE_CHANGING_INTEGRATION | // 变速积分
                                       PID_ENABLE_DERIVATIVE_ON_MEAS |   // 微分先行
                                       PID_ENABLE_DERIVATIVE_FILTER,     // 微分滤波
                    },
                // 位置环：只上 P+D（无积分），误差归一化（WRAP 下由 Config 自动开）
                [DRVLIB_MOTOR_STAGE_ANGLE] =
                    {
                        .kp = CHASSIS_RUDDER_PID_ANGLE_KP,
                        .ki = CHASSIS_RUDDER_PID_ANGLE_KI,
                        .kd = CHASSIS_RUDDER_PID_ANGLE_KD,
                        .integral_limit = CHASSIS_RUDDER_PID_ANGLE_INTEGRAL_LIMIT,
                        .coef_a = CHASSIS_RUDDER_PID_ANGLE_COEF_A,
                        .coef_b = CHASSIS_RUDDER_PID_ANGLE_COEF_B,
                        .d_lpf_rc = CHASSIS_RUDDER_PID_ANGLE_D_LPF_RC,
                        .out_lpf_rc = CHASSIS_RUDDER_PID_ANGLE_OUT_LPF_RC,
                        .deadband = CHASSIS_RUDDER_PID_ANGLE_DEADBAND,
                        .error_normalize_range = CHASSIS_RUDDER_PID_ANGLE_ERR_NORM_RANGE,
                        .out_max = CHASSIS_RUDDER_PID_ANGLE_OUT_MAX,
                        .out_min = CHASSIS_RUDDER_PID_ANGLE_OUT_MIN,
                        /* 微分先行的测量值：drvlib_motor 在 WRAP 下用连续位置，
                         * 跨 ±180° 不会因整周期跳变打出 D 冲击；再加一阶滤波压编码器噪声。
                         * 用 D-on-measure 而不是 D-on-error：换向决策会让目标角阶跃
                         * ±180°，D-on-error 会对这个阶跃打一拳。 */
                        .config_mask = PID_ENABLE_ERROR_NORMALIZE |    // 启用误差归一化
                                       PID_ENABLE_OUTPUT_LIMIT |       // 输出限幅
                                       PID_ENABLE_DERIVATIVE_ON_MEAS | // 微分先行
                                       PID_ENABLE_DERIVATIVE_FILTER,   // 微分滤波
                    },
            },
        .dt_max = 0.01f,  // 单帧 dt 上限 (s)
        .vofa_enable = 0, // VOFA 通道由 app 统一写
    };
    // 左右舵方向一致（本次实测两舵反馈同号）
    BSP_ASSERT_APP_CALL(DrvlibMotorRegister(&rudder_l_ctrl));
    BSP_ASSERT_APP_CALL(DrvlibMotorRegister(&rudder_r_ctrl));
    BSP_ASSERT_APP_CALL(DrvlibMotorConfig(&rudder_l_ctrl, &rudder_ctrl_cfg));
    BSP_ASSERT_APP_CALL(DrvlibMotorConfig(&rudder_r_ctrl, &rudder_ctrl_cfg));

    /* ---- 光电门（控制任务轮询：回调 NULL，不占 EXTI 分发） ---- */
    /* 先把 PI6/PI7 从 TIM8 AF 输出切成输入，否则读到的是被拉低的固定电平 */
    ChassisGatePinInit(GPIO_PWM_6);
    ChassisGatePinInit(GPIO_PWM_7);
    rudder_l_gate_io.parent = &rudder_l_motor; // parent 仅作身份绑定，轮询不用它
    rudder_r_gate_io.parent = &rudder_r_motor;
    BSP_ASSERT_APP_CALL(GPIORegister(&rudder_l_gate_io));
    BSP_ASSERT_APP_CALL(GPIORegister(&rudder_r_gate_io));

    GPIO_Config_s gate_l_cfg = {
        .gpio_e = GPIO_PWM_6, // PI6 (TIM8_CH2) —— 左舵光电门
        .callback = NULL,
    };
    GPIO_Config_s gate_r_cfg = {
        .gpio_e = GPIO_PWM_7, // PI7 (TIM8_CH3) —— 右舵光电门
        .callback = NULL,
    };
    BSP_ASSERT_APP_CALL(GPIOConfig(&rudder_l_gate_io, &gate_l_cfg));
    BSP_ASSERT_APP_CALL(GPIOConfig(&rudder_r_gate_io, &gate_r_cfg));

    /* ---- 云台 yaw 反馈：共享 CAN1 上的 RS05，本板只读 ----
     * 与云台侧同一颗电机、同一套量程（灵足上位机：±12.57rad / ±50rad/s / ±5.5Nm）。
     * 本板不发送任何帧，reload_count = 0 关掉通信看门狗（没有发送就没有本地判据）；
     * 反馈新鲜度由使用处检查 timestamp_us。 */
    BSP_ASSERT_APP_CALL(DrvRSMotorRegister(&gimbal_yaw_motor));
    DrvRSMotorConfig_s gimbal_yaw_cfg = {
        .can_e = CAN_1,
        .can_id = 0x01,     // 仅登记，本板不发送
        .master_id = 0xfd,  // 电机反馈 ID
        .pos_max = 12.57f,  // RS05 默认量程
        .vel_range = 50.0f, // RS05 默认量程
        .t_range = 5.5f,    // RS05 默认量程
        .reload_count = 0,  // 只读，不挂看门狗
        .fault_action = DAEMON_FAULT_NONE,
        .timeout_ms = 1,
    };
    BSP_ASSERT_APP_CALL(DrvRSMotorConfig(&gimbal_yaw_motor, &gimbal_yaw_cfg));

    /* ---- 云台通信（CAN1 / IDSEQ / EXT）---- */
    // 一个实例双向：底盘在 tx_id 段发、rx_id 段收（idseq 后端支持收发异段）。
    CommMediaCanIdseqConfig_s gimbal_comm_media_cfg = {
        .can_e = CAN_1,
        .tx_id = 0x110, /* 底盘→云台 ID 段基址 */
        .rx_id = 0x100, /* 云台→底盘 ID 段基址 */
        .frame_type = CAN_STANDARD_DATA_FRAME,
        .mode = CAN_FRAME_FORMAT_CLASSIC, /* CAN1 上挂经典 CAN 的 RS05，不可用 FD */
        .timeout_ms = 1,
    };
    CommConfig_s gimbal_comm_cfg = {
        .media_cfg = &gimbal_comm_media_cfg,
        .on_frame = GimbalRecvOnFrame,
        .daemon_fault = DAEMON_FAULT_BUZZER_MINOR,
        .daemon_reload = 10, /* 对端每 2ms 发一帧，超 10ms 判离线 */
    };
    BSP_ASSERT_APP_CALL(CommRegister(&gimbal_comm));
    BSP_ASSERT_APP_CALL(CommConfig(&gimbal_comm, &gimbal_comm_cfg));

    /* ---- 底盘 IMU：BMI088 + 线性卡尔曼（纯观测） ---- */
    BSP_ASSERT_APP_CALL(BMI088KalmanRegister(&bmi088));
    BMI088Kalman_Config_s bmi088_cfg = {
        .imu =
            {
                .spi_e = SPI_BMI088,
                .cs_acc_e = GPIO_BMI088_CS_ACCEL,
                .cs_gyro_e = GPIO_BMI088_CS_GYRO,
                .int_acc_e = GPIO_BMI088_INT_ACCEL,
                .int_gyro_e = GPIO_BMI088_INT_GYRO,
                .daemon_reload = 20,
                .daemon_fault = DAEMON_FAULT_NONE,
                .acc_range = BMI088_ACC_RANGE_3G,
                .acc_bwp = BMI088_ACC_BWP_NORMAL,
                .acc_odr = BMI088_ACC_ODR_400,
                .gyro_range = BMI088_GYRO_RANGE_2000,
                .gyro_conf = BMI088_GYRO_CONF_1000_116,
                .work_mode = BMI088_MODE_INT,
                .spi_mode = BSP_DMA_MODE,
                .spi_timeout_ms = 10,
            },
        .calib = &g_bmi088_calib,
        .q_tilt = 1e-5f,
        .q_bias = 0.0f,
        .r_tilt = 4e-4f,
        .dt_max = 0.01f,
        .temp_lpf_alpha = 0.01f,
        /* IMU 自己发 VOFA 会占用 CH1~CH15（标定脚本布局）。当前遥测改成
         * 底盘数据（舵向/轮向，100Hz，见 AppChassisRun 末尾），通道只能给一方；
         * 需要重新标定 IMU 时把这里改回 1，并同时去掉底盘 VOFA 发送。 */
        .vofa_enable = 0,
    };
    BSP_ASSERT_APP_CALL(BMI088KalmanConfig(&bmi088, &bmi088_cfg));

    /* ---- 反馈处理：配置 + 复位 ----
     * IMU 安装位置由模块从齐次变换算出（原点经旋转+平移），滤波/差分状态在模块内部。 */
    ChassisFeedbackCfg_s feedback_cfg = {
        .imu_to_chassis = &g_imu_to_chassis,
        .chassis = &s_chassis,
        .wheel_dir = {(float)CHASSIS_WHEEL_L_DIR, (float)CHASSIS_WHEEL_R_DIR},
        .steer_gear_ratio_inv = CHASSIS_STEER_GEAR_RATIO_INV,
        .drive_reduction = CHASSIS_DRIVE_REDUCTION,
    };
    ChassisFeedbackInit(&feedback_cfg);

    /* ---- 闭环：PID 反馈 + 前馈 ----
     * 前馈系数引用全局配置，运行期仍可用调试器改。 */
    const ChassisForceLoopCfg_s force_loop_cfg = {
        .force_cfg = &g_chassis_force_cfg,
    };
    ChassisForceLoopInit(&force_loop_cfg);

    /* ---- 顶层状态机：上电从校准起，等两个光电门标定完再判在线/使能 ----
     * 迁移/计时/派发在 app_chassis_fsm.c，这里只提供条件采样与进入动作。 */
    const ChassisFsmCfg_s chassis_fsm_cfg = {
        .is_calibrated = ChassisInputCalibrated,
        .is_online = ChassisInputOnline,
        .is_stopped = ChassisInputStopped,
        .on_cal_timeout = ChassisActionCalTimeout,
        .on_run_entry = ChassisActionRunEntry,
        .on_fault_entry = ChassisActionFaultEntry,
        .user = NULL,
    };
    ChassisFsmInit(&chassis_fsm_cfg);
}

void AppChassisRun(float dt, uint64_t time_stamp)
{
    (void)time_stamp;

    /* IMU 纯观测：每拍更新。vofa_enable=1 时 Update 内部会顺带发一帧 VOFA，
     * 直接用 VOFA+ 录 CSV，喂 bmi088_calib.py 标定陀螺零偏。 */
    BMI088KalmanUpdate(&bmi088);
    const BMI088Kalman_Data_t imu = BMI088KalmanGetData(&bmi088);

    /* 反馈处理：IMU 安装矩阵旋转 → 底盘系、角加速度差分+低通、杆臂补偿到质心 */
    const ChassisFeedbackImuInput_s feedback_imu = {
        .gyro = {imu.gyro[0], imu.gyro[1], imu.gyro[2]},
        .acc = {imu.acc[0], imu.acc[1], imu.acc[2]},
        .euler = {imu.euler.roll, imu.euler.pitch, imu.euler.yaw},
        .yaw_rate = imu.yaw_rate,
        .dt = imu.dt,
        .timestamp_us = imu.time_stamp_g,
        .valid = imu.valid,
    };
    ChassisFeedbackUpdateImu(&feedback_imu, &g_chassis_feedback);

    /*============================ 电机反馈 ============================*/
    /* 每拍都读、都喂给控制核：失能期间也必须持续处理反馈，否则手动转动舵向电机后
     * 多圈累加与真实位置脱节，再使能的第一拍位置会跳。
     * 方向：反馈一律先取协议原始量，舵向由 drvlib 的 feedback_direction 统一修正；
     *       驱动轮不走 drvlib，由 feedback 模块按 CHASSIS_WHEEL_x_DIR 换算到 app 正方向。 */
    const DrvDJIMotorBroadcastData_s rudder_l_data = DrvDJIMotorBroadcastGetData(&rudder_l_motor);
    const DrvDJIMotorBroadcastData_s rudder_r_data = DrvDJIMotorBroadcastGetData(&rudder_r_motor);
    const DrvlibMotorFeedback_s rudder_l_fb = {
        .position = rudder_l_data.position,
        .speed = rudder_l_data.speed,
        .current = rudder_l_data.current,
        .timestamp_us = rudder_l_data.timestamp_us,
    };
    const DrvlibMotorFeedback_s rudder_r_fb = {
        .position = rudder_r_data.position,
        .speed = rudder_r_data.speed,
        .current = rudder_r_data.current,
        .timestamp_us = rudder_r_data.timestamp_us,
    };

    const DrvLKMotorBroadcastData_s wheel_l_data = DrvLKMotorBroadcastGetData(&wheel_l_motor);
    const DrvLKMotorBroadcastData_s wheel_r_data = DrvLKMotorBroadcastGetData(&wheel_r_motor);
    const ChassisFeedbackWheelInput_s feedback_wheel = {
        .wheel =
            {
                [APP_WHEEL_L] =
                    {
                        .speed = wheel_l_data.speed,
                        .torque = wheel_l_data.torque,
                        .current = wheel_l_data.current,
                        .temperature = wheel_l_data.temperature,
                        .error = wheel_l_data.echo,
                        .timestamp_us = wheel_l_data.timestamp_us,
                    },
                [APP_WHEEL_R] =
                    {
                        .speed = wheel_r_data.speed,
                        .torque = wheel_r_data.torque,
                        .current = wheel_r_data.current,
                        .temperature = wheel_r_data.temperature,
                        .error = wheel_r_data.echo,
                        .timestamp_us = wheel_r_data.timestamp_us,
                    },
            },
    };
    ChassisFeedbackUpdateWheels(&feedback_wheel, &g_chassis_feedback);

    /*============================ 按状态生成给定 ============================*/
    /* 顺序约定：① 状态给定（舵向在本拍喂反馈 + 算下发量）→ ② 校准判光电门（用 ① 刚刷新
     * 的 data.position）→ ③ 采样条件并（变化时）派发 → ④ 下发。
     * ⚠ 每拍每个舵向只跑一次 SetRef；状态变化从下一拍生效。 */
    const ChassisState_e state = ChassisFsmCurrent();
    const float dt_s = dt * 0.001f; // APP_TASK_DEF 的 dt 是 ms，drvlib 要秒

    float rudder_l_ref = 0.0f;
    float rudder_r_ref = 0.0f;
    g_wheel_l_setref = 0.0f;
    g_wheel_r_setref = 0.0f;

    switch (state)
    {
    case CHASSIS_STATE_CAL:
        // 扫描：舵向用纯速度环（位置环留到运行态），两舵轮以恒定速度转着找光电门
        rudder_l_ctrl.cfg.loop_type = DRVLIB_MOTOR_LOOP_SPEED;
        rudder_r_ctrl.cfg.loop_type = DRVLIB_MOTOR_LOOP_SPEED;
        DrvlibMotorEnable(&rudder_l_ctrl);
        DrvlibMotorEnable(&rudder_r_ctrl);
        rudder_l_ref = CHASSIS_STEER_ZERO_SCAN_SPEED;
        rudder_r_ref = CHASSIS_STEER_ZERO_SCAN_SPEED;
        break;

    case CHASSIS_STATE_RUN:
        /* 已校准 + 云台在线且使能（守卫保证）。
         * 给定取**上一拍**的换向决策（正解/力控/分配/决策在本函数后半段，晚于 SetRef）；
         * 2ms 滞后对 500Hz 控制可忽略。
         * ⚠ 首次进入 RUN 时决策还是 0 初始化（angle_target=0 是电机侧 0 rad，
         *   不是标定零点），不能直接下发；valid==0 时保持当前舵角、轮向 0 力矩，
         *   本拍后半段算出的决策从下一拍开始生效。 */
        rudder_l_ctrl.cfg.loop_type = DRVLIB_MOTOR_LOOP_ANGLE | DRVLIB_MOTOR_LOOP_SPEED;
        rudder_r_ctrl.cfg.loop_type = DRVLIB_MOTOR_LOOP_ANGLE | DRVLIB_MOTOR_LOOP_SPEED;
        DrvlibMotorEnable(&rudder_l_ctrl);
        DrvlibMotorEnable(&rudder_r_ctrl);

        if (g_chassis_output.sel.valid != 0u)
        {
            /* 舵向：决策给的是舵轮侧 rad，控制核要电机侧 rad */
            rudder_l_ref = g_chassis_output.sel.angle_target[LIB_CHASSIS_HALF_RUDDER_L] * CHASSIS_STEER_GEAR_RATIO;
            rudder_r_ref = g_chassis_output.sel.angle_target[LIB_CHASSIS_HALF_RUDDER_R] * CHASSIS_STEER_GEAR_RATIO;

            /* 轮向：带符号轮缘力矩 × max(cos(目标−实际), 0)（余弦优化）。
             * 比例取上一拍决策算好的值（2ms 滞后可忽略）；误差 ≥90° 时降为 0。 */
            g_wheel_l_setref = g_chassis_output.sel.wheel_torque[LIB_CHASSIS_HALF_RUDDER_L] * g_chassis_output.sel.wheel_align[LIB_CHASSIS_HALF_RUDDER_L] /
                               CHASSIS_DRIVE_REDUCTION;
            g_wheel_r_setref = g_chassis_output.sel.wheel_torque[LIB_CHASSIS_HALF_RUDDER_R] * g_chassis_output.sel.wheel_align[LIB_CHASSIS_HALF_RUDDER_R] /
                               CHASSIS_DRIVE_REDUCTION;
        }
        else
        {
            /* 决策尚未产生：舵向保持当前电机侧位置（data.position 是上一拍刷新的），轮向不出力 */
            rudder_l_ref = (float)rudder_l_ctrl.data.position;
            rudder_r_ref = (float)rudder_r_ctrl.data.position;
        }
        break;

    case CHASSIS_STATE_FAULT:
    case CHASSIS_STATE_SAFE:
    default:
        /* 故障 / 掉线 / 云台 stop：舵向失能、给定清零。
         * SAFE 把收到的指令一并作废，防止"链路刚恢复"那一拍拿掉线前的旧帧执行；
         * ⚠ 只清指令，勿动档位 g_gimbal_mode_rx（状态机的 stopped 判据要靠它）。 */
        ChassisRudderDisable();
        if (state == CHASSIS_STATE_SAFE)
        {
            g_gimbal2chassis_data.enabled = robot_mode_stop;
            g_gimbal2chassis_data.vx = 0.0f;
            g_gimbal2chassis_data.vy = 0.0f;
            g_gimbal2chassis_data.w = 0.0f;
            g_gimbal2chassis_data.yaw = 0.0f;
        }
        break;
    }

    g_rudder_l_setref = rudder_l_ref;
    g_rudder_r_setref = rudder_r_ref;

    /* ⚠ 无论什么状态都调 SetRef：失能时输出恒 0，但反馈（多圈累加/偏置/低通）照常处理；
     *   这样"失能时手动转舵向电机 → 再使能"位置仍然连续。 */
    const float rudder_l_cmd = DrvlibMotorSetRef(&rudder_l_ctrl, rudder_l_ref, &rudder_l_fb, dt_s);
    const float rudder_r_cmd = DrvlibMotorSetRef(&rudder_r_ctrl, rudder_r_ref, &rudder_r_fb, dt_s);

    // 校准判据：用上面 SetRef 刚刷新的 data.position
    if (state == CHASSIS_STATE_CAL)
    {
        ChassisCalibPollGate();
    }

    // 采样四个条件 + 变化才派发；状态变化从下一拍生效
    ChassisFsmUpdate();

    /*============================ 反馈正解 + 力控 ============================*/
    /* 轮速正解：舵角取本拍 SetRef 刚刷新的 data.position（电机侧 rad），
     * 轮速用 app 正方向；w 由 IMU 覆盖，均在 feedback 模块内完成。 */
    const float steer_motor_pos[LIB_CHASSIS_HALF_RUDDER_NUM] = {
        [LIB_CHASSIS_HALF_RUDDER_L] = (float)rudder_l_ctrl.data.position,
        [LIB_CHASSIS_HALF_RUDDER_R] = (float)rudder_r_ctrl.data.position,
    };
    ChassisFeedbackUpdateKinematics(steer_motor_pos, dt_s, &g_chassis_feedback);
    g_chassis_twist_fb = g_chassis_feedback.twist;

    /* 速度指令 → 广义力 → 舵角/轮向力矩。
     * 闭环在 app_chassis_force_loop.c：非 RUN 时模块内部清 PID 状态并输出 0，
     * 但每拍仍记录指令供下一拍算惯性前馈。
     * 舵角：由 (vx,vy,w) 的速度逆解直接给出，力分配不再改变它；
     * 轮向：用目标舵向构造 J 的驱动行，把 3 个广义力投影到这两个方向上，
     *       只下发驱动行力矩，侧向力丢弃。结果见 g_chassis_output.sel，
     *       下一拍由 RUN 分支下发。 */
    /* 自转给定：云台帧里的速度前馈 w + 本板 yaw 角度 PID。
     * 只在 RUN 更新 PID（非 RUN 清状态），合成后只算一次，力控/逆解/遥测共用。 */
    const float w_cmd = ChassisWCommand(dt_s, (uint8_t)(CHASSIS_STATE_RUN == state));

    const ChassisForceLoopInput_s force_loop_in = {
        .cmd = {g_gimbal2chassis_data.vx, g_gimbal2chassis_data.vy, w_cmd},
        .twist_fb = g_chassis_twist_fb,
        .dt = dt_s,
    };
    g_chassis_wrench = ChassisForceLoopUpdate(&force_loop_in, (uint8_t)(state == CHASSIS_STATE_RUN));
    if (state == CHASSIS_STATE_RUN)
    {
        const ChassisOutputInput_s output_in = {
            .twist_cmd = {g_gimbal2chassis_data.vx, g_gimbal2chassis_data.vy, w_cmd},
            .state = g_chassis_feedback.state,
            .wrench = g_chassis_wrench,
            /* 代价函数的力矩误差用实测轮缘力矩（app 正方向 → 舵轮侧） */
            .wheel_torque_fb =
                {
                    [LIB_CHASSIS_HALF_RUDDER_L] = g_chassis_feedback.wheel[APP_WHEEL_L].torque * CHASSIS_DRIVE_REDUCTION,
                    [LIB_CHASSIS_HALF_RUDDER_R] = g_chassis_feedback.wheel[APP_WHEEL_R].torque * CHASSIS_DRIVE_REDUCTION,
                },
        };
        ChassisOutputUpdate(&output_in, &g_chassis_output);
    }
    else
    {
        /* 离开运行态即作废换向历史：下次使能重新决策（不沿用急停前的方案） */
        ChassisOutputReset(&g_chassis_output);
    }

    /* 实测速度回传云台（线协议方向与车体系一致：vx 前 / vy 左 / w 逆时针） */
    g_chassis2gimbal_data.vx = g_chassis_twist_fb.x;
    g_chassis2gimbal_data.vy = g_chassis_twist_fb.y;
    g_chassis2gimbal_data.w = g_chassis_twist_fb.z;

    /*============================ 下发 ============================*/
    /* 超电反馈快照（纯 getter、无副作用）：放在下发前，限幅/预测读同一帧。 */
    g_super_cap_data = SuperCapYq2027GetData(&super_cap);

    // 舵向：drv 纯协议。两个 SetRef 必须都在 GroupSend 之前完成（一帧组两台）。
    DrvDJIMotorBroadcastSetRef(&rudder_l_motor, rudder_l_cmd);
    DrvDJIMotorBroadcastSetRef(&rudder_r_motor, rudder_r_cmd);
    DrvDJIMotorBroadcastGroupSend(&rudder_motor_group);

    /* 云台 ch5（功率加成开关）的提示音：升沿从头播 See You Again，降沿只停音乐。
     * 播放请求交给 daemon 任务（AppMusicRequest），原因见 app.h；这里只做边沿判定，
     * 每拍无条件调会每 2ms 重启一遍曲子。
     * "不关闭报错提示音"由 BuzzerStopMusic 保证：停的是 LOW 音乐，HIGH 报警照响。 */
    static uint8_t s_power_boost_prev = 0u;
    const uint8_t power_boost_on =
        (uint8_t)((GimbalCommIsOnline() != 0u) && (g_gimbal2chassis_data.power_boost_enable != 0u));
    if (power_boost_on != s_power_boost_prev)
    {
        AppMusicRequest(power_boost_on);
        s_power_boost_prev = power_boost_on;
    }

#if CHASSIS_POWER_LIMIT_ENABLE
    /* 功率限幅：驱动轮下发前裁 τ_cmd。非 RUN 直通（setref 已由状态机清零）。
     * 上限 = 来源（FIXED 固定值 / RULE 裁判查表，预留）
     *      + 超电开关加成（云台 ch5：是否在基础上限上再放一段额外功率）
     *      再与超电反馈的"当前可用功率"取 min（超电是最终瓶颈）。
     * 超电帧过期/从未收到时只用来源上限，不拿陈旧值锁死底盘。 */
    float limit_src_w =
#if (CHASSIS_POWER_LIMIT_SOURCE == CHASSIS_POWER_LIMIT_SOURCE_RULE)
        Power_LimitFromRule();
#else
        CHASSIS_POWER_LIMIT_FIXED_W;
#endif
    if ((GimbalCommIsOnline() != 0u) && (g_gimbal2chassis_data.power_boost_enable != 0u))
    {
        limit_src_w += CHASSIS_POWER_LIMIT_BOOST_W;
    }
    {
        const uint64_t now_us = DWT_GetTimeUs();
        const float avail_w = (float)g_super_cap_data.chassis_power_limit_w;
        if ((g_super_cap_data.timestamp_us != 0u) && (now_us >= g_super_cap_data.timestamp_us) &&
            ((now_us - g_super_cap_data.timestamp_us) < (uint64_t)CHASSIS_POWER_LIMIT_AVAIL_TIMEOUT_US) && (avail_w > 0.0f) && (avail_w < limit_src_w))
        {
            limit_src_w = avail_w;
        }
    }
    const ChassisPowerLimitInput_s power_limit_in = {
        .tau_cmd_nm =
            {
                [APP_WHEEL_L] = g_wheel_l_setref,
                [APP_WHEEL_R] = g_wheel_r_setref,
            },
        .omega_radps =
            {
                [APP_WHEEL_L] = g_chassis_feedback.wheel[APP_WHEEL_L].speed,
                [APP_WHEEL_R] = g_chassis_feedback.wheel[APP_WHEEL_R].speed,
            },
        .limit_w = limit_src_w,
        .enabled = (uint8_t)(state == CHASSIS_STATE_RUN),
    };
    ChassisPowerLimitUpdate(&power_limit_in, &g_chassis_power_limit);
    g_wheel_l_setref = g_chassis_power_limit.tau_out_nm[APP_WHEEL_L];
    g_wheel_r_setref = g_chassis_power_limit.tau_out_nm[APP_WHEEL_R];
#endif

    // 驱动轮：纯力矩协议，无使能开关。停机 = 每拍 SetRef(0) + GroupSend。
    // CHASSIS_WHEEL_x_DIR 是"app 正方向 → 电机原始方向"的力矩符号。
    DrvLKMotorBroadcastSetRef(&wheel_l_motor, g_wheel_l_setref * (float)CHASSIS_WHEEL_L_DIR);
    DrvLKMotorBroadcastSetRef(&wheel_r_motor, g_wheel_r_setref * (float)CHASSIS_WHEEL_R_DIR);
    DrvLKMotorBroadcastGroupSend(&wheel_motor_group);

    /* 云台通信：每周期回一帧（vx/vy 来自轮速正解，w 来自 IMU，见上面回传段）。
     * 即使全 0 也必须发——云台侧靠这帧维持链路在线。 */
    CommSend(&gimbal_comm, (uint8_t *)&g_chassis2gimbal_data);

    /* 超级电容：drv 不自动周期发送，这里按时间累计每 20ms 发一帧使能命令。
     * 使能位与裁判上限保持 Init 时的固定值（遥控 ch5 只影响上面的功率上限加成，
     * 不是 DCDC 开关）。 */
    static float s_super_cap_accum_ms = 0.0f;
    s_super_cap_accum_ms += dt;
    if (s_super_cap_accum_ms >= (float)CHASSIS_SUPER_CAP_SEND_PERIOD_MS)
    {
        s_super_cap_accum_ms -= (float)CHASSIS_SUPER_CAP_SEND_PERIOD_MS;
        (void)SuperCapYq2027Send(&super_cap, &s_super_cap_cmd);
    }

#if CHASSIS_POWER_PREDICT_ENABLE
    /* 功率预测：只读本拍已下发的 setref 与最新超电帧，输出只给 VOFA。
     * 放在下发之后，模块即使有 bug 也影响不到本拍控制量。
     * τ_cmd 用 g_wheel_*_setref（已含 wheel_align、app 方向，且已过限幅），
     * 不是分配级 wheel_torque。 */
    const ChassisPowerInput_s power_in = {
        .wheel_speed_radps =
            {
                [APP_WHEEL_L] = g_chassis_feedback.wheel[APP_WHEEL_L].speed,
                [APP_WHEEL_R] = g_chassis_feedback.wheel[APP_WHEEL_R].speed,
            },
        .wheel_torque_nm =
            {
                [APP_WHEEL_L] = g_chassis_feedback.wheel[APP_WHEEL_L].torque,
                [APP_WHEEL_R] = g_chassis_feedback.wheel[APP_WHEEL_R].torque,
            },
        .wheel_torque_cmd_nm =
            {
                [APP_WHEEL_L] = g_wheel_l_setref,
                [APP_WHEEL_R] = g_wheel_r_setref,
            },
        .wheel_timestamp_us =
            {
                [APP_WHEEL_L] = g_chassis_feedback.wheel[APP_WHEEL_L].timestamp_us,
                [APP_WHEEL_R] = g_chassis_feedback.wheel[APP_WHEEL_R].timestamp_us,
            },
        .meas_power_w = g_super_cap_data.chassis_power_w,
        .meas_timestamp_us = g_super_cap_data.timestamp_us,
        .meas_protocol_valid = g_super_cap_data.protocol_valid,
        .meas_dcdc_enabled = g_super_cap_data.dcdc_enabled,
        .meas_fault_level = (uint8_t)g_super_cap_data.fault_level,
        .dt_s = dt_s, // ⚠ AppChassisRun 的 dt 是 ms，功率模块要秒
        .now_us = DWT_GetTimeUs(),
        .run = (uint8_t)(state == CHASSIS_STATE_RUN),
    };
    ChassisPowerUpdate(&power_in, &g_chassis_power);
#endif

    /*============================ VOFA 遥测：100Hz ============================*/
    /* 500Hz 任务按时间累计，每满 10ms 发一帧（不依赖任务周期整除）。
     * 通道布局见 app_cfg.h；IMU 自己的 VOFA 已关（通道只够一方）。 */
    static float s_vofa_accum_ms = 0.0f;
    s_vofa_accum_ms += dt;
    if (s_vofa_accum_ms >= 10.0f)
    {
        s_vofa_accum_ms -= 10.0f;

        const float r2d = 180.0f / M_PI; // 两种布局的 CH37~48 都要用
#if CHASSIS_VOFA_DEBUG_CHASSIS
        /* 目标角内部是连续表达（可能 >180°），遥测统一折到 (−180°,180°] 与实测同系；
         * 遥控判换向时看角度差即可（wrap 差），不要直接减。 */
        VofaSetChannel(1, Lib_Math_WrapAngleNegPIToPI(g_chassis_output.sel.angle_target[LIB_CHASSIS_HALF_RUDDER_L]) * r2d); // 左舵目标 (deg)
        VofaSetChannel(2, g_chassis_feedback.state.steer_angle[LIB_CHASSIS_HALF_RUDDER_L] * r2d);                           // 左舵实际 (deg)
        VofaSetChannel(3, Lib_Math_WrapAngleNegPIToPI(g_chassis_output.sel.angle_target[LIB_CHASSIS_HALF_RUDDER_R]) * r2d); // 右舵目标 (deg)
        VofaSetChannel(4, g_chassis_feedback.state.steer_angle[LIB_CHASSIS_HALF_RUDDER_R] * r2d);                           // 右舵实际 (deg)
#else
        /* 功率限幅诊断：CH3≈CH31 可交叉校验；CH4=1 表示本拍未削力矩 */
        VofaSetChannel(1, g_chassis_power_limit.limit_eff_w); // 生效功率上限 (W)
        VofaSetChannel(2, g_chassis_power_limit.p_before_w);  // 限幅前模型功率 (W)
        VofaSetChannel(3, g_chassis_power_limit.p_after_w);   // 限幅后模型功率 (W)
        VofaSetChannel(4, g_chassis_power_limit.scale_min);   // min(τ_out/τ_cmd)
#endif
        VofaSetChannel(5, g_wheel_l_setref);                                                       // 左轮 setref (N·m，限幅后)
        VofaSetChannel(6, g_chassis_feedback.wheel[APP_WHEEL_L].torque * CHASSIS_DRIVE_REDUCTION); // 左轮实测 (N·m)
        VofaSetChannel(7, g_wheel_r_setref);                                                       // 右轮 setref (N·m，限幅后)
        VofaSetChannel(8, g_chassis_feedback.wheel[APP_WHEEL_R].torque * CHASSIS_DRIVE_REDUCTION); // 右轮实测 (N·m)
#if CHASSIS_VOFA_DEBUG_CHASSIS
        VofaSetChannel(9, (float)g_chassis_output.sel.combo); // 换向方案 0~3
        VofaSetChannel(10, g_chassis_output.sel.cost[0]);     // 组合代价 (s，方案 1)
        VofaSetChannel(11, g_chassis_output.sel.cost[1]);
        VofaSetChannel(12, g_chassis_output.sel.cost[2]);
        VofaSetChannel(13, g_chassis_output.sel.cost[3]);
        VofaSetChannel(14, (float)g_chassis_output.sel.locked); // 无力向小力矩锁定（方案 1）
#else
        /* RLS 回归量：低通项就是 RLS 实际用的 φ，raw 项供 PC 核对低通重建 */
        VofaSetChannel(9, g_chassis_power.sum_abs_omega_lpf);    // Σ|ω| LPF (rad/s)
        VofaSetChannel(10, g_chassis_power.sum_tau2_fb_lpf);     // Στ² LPF ((N·m)²)
        VofaSetChannel(11, g_chassis_power.sum_omega2_lpf);      // Σω² LPF ((rad/s)²)
        VofaSetChannel(12, g_chassis_power.p_mech_fb_lpf);       // g·LPF(Στω) (W)
        VofaSetChannel(13, g_chassis_power.mech_gain);           // 机械项增益 g
        VofaSetChannel(14, (float)g_chassis_power.update_count); // RLS 更新次数
#endif
        VofaSetChannel(15, (float)state);                                                // 状态机状态
        VofaSetChannel(16, g_chassis_output.sel.wheel_align[LIB_CHASSIS_HALF_RUDDER_L]); // 左轮余弦优化系数
        VofaSetChannel(17, g_chassis_output.sel.wheel_align[LIB_CHASSIS_HALF_RUDDER_R]); // 右轮余弦优化系数
        /* CH18~23：指令 / 反馈速度，直线/自旋分段靠它们。 */
        VofaSetChannel(18, g_gimbal2chassis_data.vx); // 指令 vx (m/s)
        VofaSetChannel(19, g_gimbal2chassis_data.vy); // 指令 vy (m/s)
        VofaSetChannel(20, w_cmd);                    // 指令 w（前馈 + yaw 跟随，rad/s）
        VofaSetChannel(21, g_chassis_twist_fb.x);     // 反馈 vx (m/s，轮速正解)
        VofaSetChannel(22, g_chassis_twist_fb.y);     // 反馈 vy (m/s，轮速正解)
        VofaSetChannel(23, g_chassis_twist_fb.z);     // 反馈 w (rad/s，IMU)
#if CHASSIS_VOFA_DEBUG_CHASSIS
        VofaSetChannel(24, g_chassis_wrench.x); // 期望力 fx (N)
        VofaSetChannel(25, g_chassis_wrench.y); // 期望力 fy (N)
        VofaSetChannel(26, g_chassis_wrench.z); // 期望力矩 mw (N·m)
#else
        VofaSetChannel(24, g_chassis_power.sum_abs_omega_raw); // Σ|ω| 瞬时 (rad/s)
        VofaSetChannel(25, g_chassis_power.sum_tau2_fb_raw);   // Στ² 瞬时 ((N·m)²)
        VofaSetChannel(26, g_chassis_power.p_mech_fb_raw);     // Στω 瞬时 (W)
#endif
        VofaSetChannel(27, g_chassis_feedback.wheel[APP_WHEEL_L].speed / CHASSIS_DRIVE_REDUCTION); // 左驱动轮轮速 (rad/s)
        VofaSetChannel(28, g_chassis_feedback.wheel[APP_WHEEL_R].speed / CHASSIS_DRIVE_REDUCTION); // 右驱动轮轮速 (rad/s)
        /* CH29~36：功率预测（只预测不限幅）。P_meas 与 P_fb_lpf 同相位口径；
         * P_cmd 是指令口径；gate_mask 位定义见 app_chassis_power.h。 */
        VofaSetChannel(29, g_chassis_power.p_meas_w);         // 超电实测功率 (W)
        VofaSetChannel(30, g_chassis_power.p_fb_lpf_w);       // 实测口径模型估计 (W)
        VofaSetChannel(31, g_chassis_power.p_cmd_w);          // 指令口径预测 (W)
        VofaSetChannel(32, g_chassis_power.p_fb_raw_w);       // 瞬时估计 (W)
        VofaSetChannel(33, g_chassis_power.k1_nm);            // k1 (N·m)
        VofaSetChannel(34, g_chassis_power.k2_w_per_nm2);     // k2 (W/(N·m)²)
        VofaSetChannel(35, g_chassis_power.innovation_w);     // RLS 新息 (W)
        VofaSetChannel(36, (float)g_chassis_power.gate_mask); // 门控掩码
        /* CH37~48：舵向电机控制链（与布局无关，gyro 齿轮噪音排查用）。
         * 角度用舵轮侧 deg（与 CH1~4 同口径）；速度/电流是电机侧 rad/s、A，
         * 速度给定为角度环输出 = 速度环输入，电流给定为最终下发值。 */
        VofaSetChannel(37, Lib_Math_WrapAngleNegPIToPI(g_chassis_output.sel.angle_target[LIB_CHASSIS_HALF_RUDDER_L]) * r2d); // 左舵目标角 (deg)
        VofaSetChannel(38, g_chassis_feedback.state.steer_angle[LIB_CHASSIS_HALF_RUDDER_L] * r2d);                           // 左舵实际角 (deg)
        VofaSetChannel(39, rudder_l_ctrl.pid[DRVLIB_MOTOR_STAGE_ANGLE].output);                                               // 左舵速度给定 (rad/s)
        VofaSetChannel(40, rudder_l_ctrl.data.speed);                                                                         // 左舵实际速度 (rad/s)
        VofaSetChannel(41, rudder_l_cmd);                                                                                     // 左舵电流给定 (A)
        VofaSetChannel(42, rudder_l_ctrl.data.current);                                                                       // 左舵实际电流 (A)
        VofaSetChannel(43, Lib_Math_WrapAngleNegPIToPI(g_chassis_output.sel.angle_target[LIB_CHASSIS_HALF_RUDDER_R]) * r2d); // 右舵目标角 (deg)
        VofaSetChannel(44, g_chassis_feedback.state.steer_angle[LIB_CHASSIS_HALF_RUDDER_R] * r2d);                           // 右舵实际角 (deg)
        VofaSetChannel(45, rudder_r_ctrl.pid[DRVLIB_MOTOR_STAGE_ANGLE].output);                                               // 右舵速度给定 (rad/s)
        VofaSetChannel(46, rudder_r_ctrl.data.speed);                                                                         // 右舵实际速度 (rad/s)
        VofaSetChannel(47, rudder_r_cmd);                                                                                     // 右舵电流给定 (A)
        VofaSetChannel(48, rudder_r_ctrl.data.current);                                                                       // 右舵实际电流 (A)
        VofaSend();
    }
}
