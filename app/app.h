#ifndef __APP_H
#define __APP_H

#include "bsp_freertos.h"

/*============================================
 *              任务创建函数
 *============================================*/
void function_in_main_c(void);

/*============================================
 *              内置音乐请求
 *============================================*/
/**
 * @brief 请求播放 / 停止内置音乐（See You Again）
 * @param play 非 0 = 从头播放；0 = 停止音乐（正在播的报警不受影响）
 * @note 只置一个请求位，真正的 BuzzerPlay/BuzzerStopMusic 在 daemon 任务里执行：
 *       drv_buzzer_simple 不加锁，所有蜂鸣器调用必须在同一任务上下文（daemon 任务）。
 */
void AppMusicRequest(uint8_t play);

/*============================================
 *            底盘-云台 CAN 通信数据结构
 *   （CAN1 / idseq / PROTO_EXT：payload 即业务结构体，先过扩展汉明码再算 CRC，
 *   线上帧 = [0xA5][seq][汉明编码区 E][CRC8][0x5A]，N = sizeof(结构体)）
 *============================================*/
#pragma pack(push, 1)
/* 云台→底盘（18B）与底盘→云台（12B）各一结构体；两端 app.h 的定义须字节对齐
 * （COMM_DEF 内 _Static_assert 校验 sizeof == 约定线长）。 */
typedef enum : uint8_t
{
    robot_mode_stop = 0,
    robot_mode_normal = 1,
    robot_mode_gyro = 2,
    robot_mode_hole = 3,
    /* 自由驱动（云台 ch8 第三段）：底盘照常 RUN，但不跟随云台 ——
     * ChassisWCommand 的 follow_mode 不含本值 ⇒ 只执行云台帧里的 w（cmd 下发 0），
     * vx/vy 由 cmd 按车身系直通给出，不做 θ 旋转。
     * 对端定义必须一致：app/half_rudder_gimbal/app/app.h */
    robot_mode_free = 4,
} robot_mode; // 状态机 参考`app/half_rudder_gimbal/README.md`
// 方向定义，vx>0:前;xy>0:左;w>0:俯视逆时针
typedef struct
{
    robot_mode enabled;
    // 设定速度
    float vx;
    float vy;
    /* 底盘角速度前馈 (rad/s，逆时针为正)：云台 yaw 电机速度的指令前馈。
     * normal/hole 是云台 yaw 指令角速度；gyro 是定值自转角速度；
     * 调试直通时是 yaw 摇杆直控。本板再叠加角度跟随 PID 的输出。 */
    float w;
    /* 云台与底盘的**目标相对角** θ_ref (rad)，逆时针为正：
     * θ = ψ_云台 − ψ_底盘。normal/hole 固定 0；gyro 按 −自转角速度斜坡变化；
     * 调试直通时填当前实测角（不引入跟随误差）。
     * 本板不信任这个值作为实测角：实测 θ 由本板直接读共享 CAN1 上的 RS05 反馈
     * 并扣同一个机械偏置得到（见 app_chassis_force.c 的 ChassisGimbalThetaActual），
     * 跟随误差取 wrap(θ_实测 − θ_ref)。 */
    float yaw;
    uint8_t power_boost_enable; // 1 = 在基础功率上限上加一段额外功率（云台侧遥控 ch5）
} gimbal2chassis_data_t;
typedef struct
{
    // 反馈速度
    float vx;
    float vy;
    float w;
} chassis2gimbal_data_t;
#pragma pack(pop)

#endif // !__APP_H
