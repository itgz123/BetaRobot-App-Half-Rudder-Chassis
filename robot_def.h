#ifndef __ROBOT_DEF_H
#define __ROBOT_DEF_H

#include "lib_math.h"
#include "robot_calib.h" // 本 app 的 yaw 机械零位标定（与云台 app 的同名文件保持一致）

/*============================ 半舵底盘 机械参数 ============================*/
/* 舵向光电门机械零点偏置（左/右舵各一个）
 * 光电门跳变沿只是机械安装上的一个固定角度，不等于车体正前方，两者相差一个常量：
 *   偏置 > 0：从跳变沿出发，沿位置正方向（读数增大的方向）再转过该角度才到正前方；
 *   偏置 < 0：反方向转。
 * 单位：舵轮输出端角度（°）。左右舵镜像安装，符号/数值往往不同，务必分别标定。
 * 标定：上电校准完成、舵轮停在光电门处后，手工把舵轮摆到正前方，读此时的位置
 *       （电机侧 rad，看 VOFA 通道 1），则
 *       偏置(°) = 位置(rad) / CHASSIS_STEER_GEAR_RATIO * 180 / π */
// 当前位置下，舵轮朝向0的位置，2个轮向给正力矩，向底盘系的x正方向（前）走
#define RUDDER_ZERO_OFFSET_L_DEG (180.0f)
#define RUDDER_ZERO_OFFSET_R_DEG (60.0f)

/*============================ 云台相对底盘角度 ============================*/
/* yaw 电机（RS05）编码器零位与"云台指向 = 底盘前进方向"之间的机械偏置 (rad)，
 * 逆时针为正。两板各自读同一颗 RS05 的反馈（共享 CAN1），必须用同一个偏置：
 *   θ = wrap(-raw_position - CHASSIS_GIMBAL_OFFSET)
 * 两个 app 是独立仓库，主仓库不追踪公共头文件，所以数值在各自 app 的
 * robot_calib.h 里各存一份（与云台的 chassis_gimbal_offset 同源，两份必须一致），
 * 不会再出现两边 15°/30° 不一致的错位。 */
#define CHASSIS_GIMBAL_OFFSET (ROBOT_CHASSIS_GIMBAL_OFFSET)

/*============================ 半舵底盘 运动学参数 ============================*/
/* 坐标系：x+ 向前，y+ 向左，w+ 逆时针（俯视）。
 * 以下参数由 app_chassis.c 读入，用来配置 lib_chassis 的半舵内核（LibChassisHalfRudderInit）；
 * 正/逆解本身在 lib_chassis 里，不在本工程。单位统一为 m / rad。 */

// 驱动轮：LK MF7015 直驱，无减速箱（减速比 1），故驱动速度 = 接触点线速度 / 轮半径
#define CHASSIS_WHEEL_RADIUS (0.05025f) // 驱动轮半径 (m)
#define CHASSIS_DRIVE_REDUCTION (1.0f)  // 驱动电机减速比（MF7015 直驱 = 1）

// 舵向传动：电机转 CHASSIS_STEER_GEAR_RATIO 圈 = 舵轮 1 圈。
// 位置反馈在 lib_motor 里是"电机侧 rad"，换到舵轮侧时乘 INV。
#define CHASSIS_STEER_GEAR_RATIO (8.0f)
#define CHASSIS_STEER_GEAR_RATIO_INV (0.125f)

// 舵轮组回转中心在车体系中的位置 (m)。解算槽位 [0]=左舵、[1]=右舵。
// 两组前后位置相同（都装在中线附近）时 x 填同一个值，y 为 ±半轮距。
#define CHASSIS_RUDDER_L_POS_X (0.0f)      // 左舵回转中心 x（前+）
#define CHASSIS_RUDDER_L_POS_Y (0.20225f)  // 左舵回转中心 y（左+）
#define CHASSIS_RUDDER_R_POS_X (0.0f)      // 右舵回转中心 x（前+）
#define CHASSIS_RUDDER_R_POS_Y (-0.20225f) // 右舵回转中心 y（左+）

/*============================ 半舵底盘 imu和底盘中心位置关系 ============================*/
// 底盘系：前x左y上w（俯视逆时针w>0）
// imu系中心在底盘系坐标(-117.0,-95.3,0)(mm)
// imu系的方向在底盘方向
// 名义安装：x=(1,1,0)/√2、y=(1,−1,0)/√2、z=(0,0,−1)（z 朝下）
// 倾角实测标定（2026-10-29，静态 VOFA 录 85.6s，工具
// drvlib/drvlib_bmi088_calib/bmi088_mount_calib.py）：
//   roll −179.468°、pitch +1.003° ⇒ 相对名义值合倾角 1.135°（帧间散布 0.197°）
//   注意：地面不水平会整段计入，且 acc 零偏未扣，这两项都在 1° 量级
// yaw = 45° 由机械安装方向给定：重力只约束 2 个自由度，绕竖直轴的偏航不可观测，
//   脚本无法标（R→Rz(α)·R 对任何 α 都满足重力约束），必须外部输入。
// 即 R_chassis<-imu = Rz(45°)·Ry(1.003°)·Rx(−179.468°)
// （app 里用这些宏构造 4x4 齐次变换，一次把旋转 + 平移都带上）
/* IMU 各轴单位方向在底盘系中的分量：第一列 = IMU x 轴，第二列 = y 轴，第三列 = z 轴 */
#define CHASSIS_IMU_X_AXIS_X (0.70699855f)  // IMU x 轴在底盘 x 上的分量
#define CHASSIS_IMU_X_AXIS_Y (0.70699855f)  // IMU x 轴在底盘 y 上的分量
#define CHASSIS_IMU_X_AXIS_Z (-0.01749600f) // IMU x 轴在底盘 z 上的分量
#define CHASSIS_IMU_Y_AXIS_X (0.70696135f)  // IMU y 轴在底盘 x 上的分量
#define CHASSIS_IMU_Y_AXIS_Y (-0.70719120f) // IMU y 轴在底盘 y 上的分量
#define CHASSIS_IMU_Y_AXIS_Z (-0.00928800f) // IMU y 轴在底盘 z 上的分量
#define CHASSIS_IMU_Z_AXIS_X (-0.01893962f) // IMU z 轴在底盘 x 上的分量
#define CHASSIS_IMU_Z_AXIS_Y (-0.00580239f) // IMU z 轴在底盘 y 上的分量
#define CHASSIS_IMU_Z_AXIS_Z (-0.99980379f) // IMU z 轴在底盘 z 上的分量

#define CHASSIS_IMU_POS_X (-0.117f)  // IMU 中心在底盘系的 x (m)
#define CHASSIS_IMU_POS_Y (-0.0953f) // IMU 中心在底盘系的 y (m)
#define CHASSIS_IMU_POS_Z (0.0f)     // IMU 中心在底盘系的 z (m)

/*============================ 半舵底盘 电机参数 ============================*/
/* 舵向位置环输出限幅 = 速度给定上限（电机侧 rad/s）。
 * M3508 空载约 50rad/s，再大只会把速度环按在饱和里。 */
#define CHASSIS_STEER_VMAX_MOTOR (50.0f)

/*============================ 半舵底盘 电机方向 ============================*/
/* 电机方向（2026-10-18 实测）
 * 测试方法：四个电机分别发正力矩，观察反馈符号。
 * 结果：四个电机正力矩方向一致；反馈只有 wheel_l 为负（左右驱动轮镜像安装）。
 * 约定（与旧 app 相同，feedback/motor 必须成对取反，只反一个会变正反馈）：
 *   舵向 +：舵轮俯视逆时针（与车体系 +w 同向）
 *   轮向 +：沿当前舵角方向推动车体（不是"俯视逆时针"）
 * 舵向电机电流给正值，轮子以底盘参考系转向为正值（俯视逆时针）；
 * 轮向方向和光电门有关。 */
#define CHASSIS_RUDDER_L_DIR (1)
#define CHASSIS_RUDDER_R_DIR (1)
#define CHASSIS_WHEEL_L_DIR (1)
#define CHASSIS_WHEEL_R_DIR (1)

#endif // !__ROBOT_DEF_H
