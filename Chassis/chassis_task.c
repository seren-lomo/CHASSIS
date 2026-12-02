#include "chassis_task.h"
#include "bsp_rc.h"
#include "IMU_task.h"
#include "motor.h"
#include "CAN_receive.h"
#include "stdbool.h"
#include "bsp_delay.h"
#include "bsp_can.h"
#include "stdio.h"
#include "fdcan.h"
#include "usart.h"
#include "user_lib.h"
#include "chassis_cal.h"
#include "string.h"
#include "cmsis_os2.h"
#include "CAN_cmd_damiao.h"
#include "wbr_lqr.h"
#include <float.h>
#include <math.h>


 int BODY_PITCH_DIRECTION =1;
 float dt_s = 0.001f;
static Imu_t chassis_imu;
static LowPassFilter_t s_dot_filter;

/* 左右腿 dTheta 低通滤波 */
static LowPassFilter_t leg_dtheta_filter[2];
static LowPassFilter_t body_phi_dot_filter;

//Chassis_s CHASSIS = {.imu = &chassis_imu};
//初始化
Chassis_s CHASSIS = {
    .imu = &chassis_imu,
    .mode = CHASSIS_POWERLESS,
    .last_mode = CHASSIS_POWERLESS
};
volatile ChassisDebug_s g_chassis_debug; 
static bool stand_rc_start_armed;
static bool stand_rc_drive_selected;
static bool stand_rc_drive_armed;


enum
{
    STAND_OK,
    STAND_IMU_INVALID,
    STAND_MOTOR_OFFLINE,
    STAND_POSE_OUT_OF_RANGE,
    STAND_LQR_INVALID,
    STAND_INVALID_REQUEST,
    STAND_RISE_TIMEOUT,
    STAND_RISE_CLEARANCE_INVALID,
    STAND_SELFON_POSE_INVALID,
    STAND_SELFON_TIMEOUT,
    STAND_SELFON_JOINT_LIMIT
};//退出故障原因

enum
{
    STAND_POSE_BODY_PHI  = 1U << 0,
    STAND_POSE_BODY_ROLL = 1U << 1,
    STAND_POSE_LEFT_ANGLE = 1U << 2,   /* Right leg uses the next bit. */
    STAND_POSE_LEFT_LENGTH = 1U << 4,
    STAND_POSE_LEFT_JACOBIAN = 1U << 6,
    STAND_POSE_LEFT_DATA = 1U << 8,
    STAND_POSE_HOLD_BODY_RATE = 1U << 10
};

enum
{
    STAND_POSE_RUNNING,
    STAND_POSE_ENTERING,
    STAND_POSE_SUPPORTED,
    STAND_POSE_GROUND,
};

enum
{
    STAND_RISE_IDLE,
    STAND_RISE_LIFT,
    STAND_RISE_RECENTER,
    STAND_RISE_HOLD,
    STAND_RISE_PREPOSITION,
	  STAND_RISE_LIE_DOWN//落腹趴下
};





typedef struct
{
    float body_phi_rad;
    float leg_theta_rad;
} StandPoseLimits_s;

/* Keep the phase limits together so the check and snapshot use the same values. */
//最大机体前后俯仰角（body_phi_rad）和左右腿倾斜角（leg_theta_rad）
//static const StandPoseLimits_s stand_pose_limits[] = {
//    [STAND_POSE_RUNNING]   = {0.2618f, 0.5236f},
//    [STAND_POSE_ENTERING]  = {0.13962634f, 0.26179939f}, /* 8 deg body, 15 deg leg */
//    [STAND_POSE_SUPPORTED] = {0.2618f, 0.6109f},
//    [STAND_POSE_GROUND]     = {0.6109f, 1.3962634f}, /* Only while preparing from the belly. */
//};
static const StandPoseLimits_s stand_pose_limits[] = {
    [STAND_POSE_RUNNING]   = {0.7854f, 0.7854f},     /* 接管运行期：45 deg 俯仰，45 deg 腿角，防抄起瞬间误报 fault=3 */
    [STAND_POSE_ENTERING]  = {0.6981f, 0.6109f},     /* 切入平衡窗：40 deg 俯仰（覆盖当前 >28.6° 撑地角），35 deg 腿角 */
    [STAND_POSE_SUPPORTED] = {0.6981f, 0.6109f},     /* 抬升支撑期：40 deg 俯仰，35 deg 腿角 */
    [STAND_POSE_GROUND]    = {0.7854f, 1.3962634f},  /* 趴地收腿期：45 deg 俯仰，80 deg 腿角 */
};


/* 切无力后的短暂速度阻尼，防止 450N 气弹簧瞬间弹起 */
static const float stand_powerless_damp_kd = 2.4f;             /* 阻尼系数 N·m/(rad/s)，偏快可加到 6.0~8.0 */
static const float stand_powerless_damp_tor_limit_nm = 16.0f;  /* 单关节阻尼力矩上限 N·m */
static const uint32_t stand_powerless_damp_ms = 1500U;         /* 阻尼持续时间 1.5 s，落地后自动变纯零力 */
static bool stand_powerless_damp_active;
static uint32_t stand_powerless_damp_start_tick;

//
static const float lqr_pos_error_limit_m    = 0.35f;      /* 位移误差限幅最大位移误差值越小越柔和、越不易因打滑猛冲，值越大“钉在原地”的回位力越强 (m) */
/* Limit the effect of wheel slip on stationary balance position feedback. */

static const float stand_support_hold_body_rate_limit_rad_s = 0.5f;//支撑保持阶段允许的机体角速度上限

/* Supported lift, measured as leg-pivot height relative to the wheel axle. */
static const float stand_rise_height_target_m = 0.020f;//起立阶段的目标抬升高度
static const float stand_rise_min_lift_m = 0.008f;//有效离底/抬起的最小高度门槛
static const float stand_rise_theta_limit_rad = 0.10472f; /* 6 degrees起立过程允许的最大腿摆角偏差 */
static const float stand_rise_theta_rate_rad_s = 1.20f;//起立过程允许的最大腿摆角速度
static const float stand_rise_extend_rate_mps = 0.075f;//正常起立时的伸腿速度
static const float stand_rise_retract_rate_mps = 0.25f;//0.08姿态偏离或异常时的缩腿回退速度
static const float stand_rise_ready_time_s = 0.020f;//高度和姿态都达标后需要连续保持的确认时间（30 ms），满足后才切入下一平衡状态
static const float stand_rise_preposition_goal_rad = 0.00f; /* 25 deg */
static const float stand_rise_preposition_ready_rad = 0.5759587f; /* 30 deg */
static const float stand_rise_preposition_angle_lead_rad = 0.25f;
static const float stand_rise_preposition_swing_kp = 25.0f;//15
/* Start adding support once the feet have swung in far enough to carry load. */
static const float stand_rise_preposition_load_angle_rad = 1.15f;
static const float stand_rise_preposition_torque_limit_nm = 34.0f;
static const uint32_t stand_rise_preposition_timeout_ticks = 15000U;//超时
static const uint32_t stand_rise_phase_timeout_ticks = 4000U;//起立阶段超时计数上限

volatile float chassis_stand_belly_release_h_m[2] = {0.142f, 0.142f};
volatile float chassis_stand_hip_height_m[2];
volatile float chassis_stand_support_est_n[2];
/* Model-based estimate. Check the threshold against unloaded-wheel measurements. */
static const float stand_rise_min_support_n = 30.0f;
static const float stand_belly_clear_margin_m = 0.005f;
static float stand_rise_clear_height_m[2];

static uint32_t stand_balance_enter_tick;
//落复趴下
static bool     stand_rc_drive_entered;
static bool     stand_lie_down_active;
static uint32_t stand_lie_down_tick;
static float    stand_lie_down_ready_s;


typedef struct
{
    uint32_t sequence;
    uint32_t tick;
    uint16_t reason_mask;
    uint8_t rise_phase;
    uint8_t mode;
    uint8_t entering_balance;
    float body_phi_rad;
    float body_roll_rad;
    float leg_theta_rad[2];     /* Left, right. */
    float leg_length_m[2];
    float wheel_current_cmd[2]; /* Left, right; previous CAN command in raw counts. */
    float body_phi_limit_rad;
    float leg_theta_limit_rad;
    float position_error_m;
    float position_error_used_m;
} StandPoseSnapshot_s;//触发姿态保护或切入平衡被拒时拍下的一帧

typedef struct
{
    float length_ref_m;
    float length_m;
    float angle_ref_rad;
    float angle_rad;
    float height_gain_m;
    float axial_force_request_n;
    float axial_force_cmd_n;
    float axial_force_feedback_n;
    float spring_force_n;
    float swing_cmd_nm;
    float swing_feedback_nm;
} StandRiseLegSnapshot_s;//起立超时现场快照

typedef struct
{
    uint32_t sequence;
    uint32_t tick;
    uint8_t phase;
    uint8_t force_limited_mask;
    StandRiseLegSnapshot_s leg[2]; /* Left, right. */
    float joint_torque_cmd_nm[4];  /* Motor index order. */
    float joint_torque_feedback_nm[4];
} StandRiseTimeoutSnapshot_s;//起立超时现场快照

volatile StandPoseSnapshot_s chassis_stand_pose_snapshot;
volatile StandRiseTimeoutSnapshot_s chassis_stand_rise_timeout_snapshot;

typedef struct
{
    uint32_t tick;
    float blend;
    float position_error_m;
    float position_error_used_m;
    float speed_mps;
    float speed_error_used_mps;
    float body_phi_rad;
    float body_rate_rad_s;
    float leg_theta_rad[2];    /* Left, right. */
    float leg_rate_rad_s[2];
    float leg_length_m[2];
    float leg_length_ref_m[2];
    float leg_swing_cmd_nm[2];
    float wheel_speed_mps[2];  /* Positive is forward. */
    float wheel_request_nm[2]; /* Model output, before the CAN current limit. */
    float wheel_terms_nm[2][5]; /* s/ds, yaw/rate, left leg, right leg, body. */
    float current_limit;
    float current_cmd[2];     /* Left, right, signed hardware counts. */
    float current_feedback[2]; /* Left, right, signed hardware counts. */
    float leg_swing_feedback_nm[2];
    uint8_t force_limited_mask;
} StandBalanceSample_s;//平衡后

typedef struct
{
    uint32_t sequence;
    uint8_t mode;
    uint8_t exit_fault;
    uint8_t backward_valid;
    uint8_t current_limit_mask; /* First limited sample, bit 0 left, bit 1 right. */
    StandBalanceSample_s entry;
    StandBalanceSample_s first_backward;
    StandBalanceSample_s first_current_limit;
    StandBalanceSample_s recent;
} StandBalanceTrace_s;//平衡后

volatile StandBalanceTrace_s chassis_stand_balance_trace;
static const float stand_wheel_torque_per_count =0.00030064f;// 0.000480637608f;

/* With the robot secured: 1 supports, 2 rises then balances, 4 balances at fixed length. */

volatile uint8_t chassis_stand_fault = STAND_OK;
volatile float chassis_stand_support_n = BODY_MASS_FN;
volatile float chassis_stand_requested_f0[2];
volatile uint8_t chassis_stand_force_limited_mask;
volatile float chassis_stand_position_error_m;
volatile float chassis_stand_position_error_used_m;
volatile uint8_t chassis_stand_wheel_speed_limited_mask; /* bit 0: left, bit 1: right */
volatile uint8_t chassis_stand_rise_phase;
volatile uint8_t chassis_stand_rise_timeout_phase;
volatile float chassis_stand_rise_height_gain_m[2];

static float stand_support_blend;
static float stand_balance_blend;
static float stand_speed_error_used_mps;
static uint32_t stand_rise_phase_tick;
static float stand_rise_start_height_m[2];
static float stand_rise_ready_s;
static float stand_rise_load_blend;
static bool stand_rise_from_ground;

enum
{
    STAND_SELFON_IDLE,
    STAND_SELFON_ALIGN,
    STAND_SELFON_ROLL,
    STAND_SELFON_RETURN
};

static const float stand_selfon_entry_phi_rad = 1.2f;
static const float stand_selfon_return_phi_rad = 0.96f;
static const float stand_selfon_side_tilt_limit_rad = 0.35f;
static const float stand_selfon_joint_travel_rad = 1.2f;
static const float stand_selfon_joint_rate_rad_s = 3.0f;
static const float stand_selfon_joint_kd = 5.0f;
static const float stand_selfon_torque_limit_nm = 15.0f;
static const uint32_t stand_selfon_timeout_ms = 4000U;

static volatile uint8_t chassis_selfon_phase;
static bool stand_selfon_handoff;
static uint32_t stand_selfon_start_ms;
static float stand_selfon_start_pos[4];
static float stand_selfon_ready_s;

void UpdateLegStatus(void);
void UpdateBodyStatus(void);
void UpdateMotorStatus(void);
void  ChassisSendCmd(void);
void BodyMotionObserve(void);
static void ConsoleNormal(void);
static void StopStand(uint8_t fault);
void ChassisReference(void);
void ChassisSetMode(void);

void chassis_task(void *argument)
{
    uint32_t next_tick;
    uint32_t last_enable_tick;
    uint8_t first_enable = 1U;
    (void)argument;
    ChassisInit();
    next_tick = osKernelGetTickCount();//记录当前 tick，作为周期调度的基准
    last_enable_tick = next_tick;
    for (;;)
    {
        uint32_t now = osKernelGetTickCount();
        uint8_t i;
        TaskTimingBegin(&g_chassis_debug.timing);//// 开始测耗时
		   
			dt_s = (g_chassis_debug.timing.loop_count > 1U)
           ? g_chassis_debug.timing.period_us * 1e-6f
           : 0.001f;//周期测量
			
        UpdateMotorStatus();
        g_chassis_debug.enabled_mask = 0U;
        for (i = 0U; i < 4U; i++)                 //计算"已使能电机掩码"
        {
            if (CHASSIS.joint_motor[i].fdb.state == 1U &&
                CAN_DM_MEASURE[i].id == CHASSIS.joint_motor[i].id &&
                !CHASSIS.joint_motor[i].offline)
                g_chassis_debug.enabled_mask |= 1U << i;
        }
				
        /* Retry disabled motors at 10 Hz, without clearing motor faults. */
        if (first_enable || (uint32_t)(now - last_enable_tick) >= 100U)//使能重试机制
        {
            first_enable = 0U;
            last_enable_tick = now;
            for (i = 0U; i < 4U; i++)
            {
                if (CHASSIS.joint_motor[i].fdb.state == 0U)
                {
                    DmEnable(&CHASSIS.joint_motor[i]);
                    g_chassis_debug.enable_attempts[i]++;
                }
            }
        }
				ChassisSetMode();
        if (g_imu_debug.ready && g_imu_debug.valid_attitude)
        {
            UpdateBodyStatus();
            UpdateLegStatus();
            if (!CHASSIS.wheel_motor[0].offline && !CHASSIS.wheel_motor[1].offline)
            {
                BodyMotionObserve();
            }
						
            ConsoleNormal();
        }
        else
        {
            CHASSIS.lqr.wbr_lqr_valid = 0;
            StopStand(CHASSIS.mode != CHASSIS_POWERLESS ? STAND_IMU_INVALID : STAND_OK);

        }
        ChassisSendCmd();
        FDCAN1_UpdateDebug();
        FDCAN2_UpdateDebug();
        TaskTimingEnd(&g_chassis_debug.timing);
        TaskWaitNext1ms(&next_tick, &g_chassis_debug.timing);//// 睡到下一个 1 ms 边界
    }
}





///////////////////////
void ChassisInit(void)
{
	 	CHASSIS.rc = get_remote_control_point();  //获取遥控器指针 
	  /*-------------------- 初始化底盘电机 --------------------*/
    MotorInit(&CHASSIS.joint_motor[0], 1, JOINT_CAN, DM_8009, J3_DIRECTION, 1, DM_MODE_MIT);//右后
    MotorInit(&CHASSIS.joint_motor[1], 2, JOINT_CAN, DM_8009, J2_DIRECTION, 1, DM_MODE_MIT);//右前
    MotorInit(&CHASSIS.joint_motor[2], 3, JOINT_CAN, DM_8009, J0_DIRECTION, 1, DM_MODE_MIT);//左前
    MotorInit(&CHASSIS.joint_motor[3], 4, JOINT_CAN, DM_8009, J1_DIRECTION, 1, DM_MODE_MIT);//左后
	  //0 右 id1
	  MotorInit(&CHASSIS.wheel_motor[0], 1, WHEEL_CAN, DJI_M3508, W0_DIRECTION, 15.76470588235294, 0);//注意电流控制要转换成扭矩控制
    MotorInit(&CHASSIS.wheel_motor[1], 2, WHEEL_CAN, DJI_M3508, W1_DIRECTION, 15.76470588235294, 0);//反馈数据是转子的转速
	 
	
	 //pid roll 弹簧
	 float roll_pid[3] = {ROLL_KP , ROLL_KI , ROLL_KD };
   PID_init(&CHASSIS.pid.roll_angle, PID_POSITION, roll_pid, MAX_OUT_ROLL,MAX_IOUT_ROLL);
    /* Enabling/retries belong to the nonblocking periodic task. */
    g_chassis_debug.initialized = 1U;
	/* 0.5 作为初步调试值，之后根据噪声和响应调整 */
    LowPassFilterInit(&s_dot_filter, 0.5f);
	  LowPassFilterInit(&leg_dtheta_filter[0], 0.75f);
    LowPassFilterInit(&leg_dtheta_filter[1], 0.75f);
    LowPassFilterInit(&body_phi_dot_filter, 0.55f);
}



//更新腿部状态
void UpdateLegStatus(void)
{
   uint8_t i = 0;
  //正视
	//左腿   以关节中心建立坐标系 左关节(phi1) 水平 上转 -pi   ->  0    右关节(phi4) 水平上转  0  ->  -pi        
  //                                      水平 下转  pi ->  0                  水平下转   0  ->  pi
  /* ID3 drives ED (Phi4); ID4 is the other input (Phi1). */
	CHASSIS.fdb.leg[0].joint.Phi1=theta_transform(CHASSIS.joint_motor[3].fdb.pos,J1_ANGLE_OFFSET,J1_DIRECTION,1);
	CHASSIS.fdb.leg[0].joint.Phi4 =theta_transform(CHASSIS.joint_motor[2].fdb.pos,J0_ANGLE_OFFSET,J0_DIRECTION, 1);

	CHASSIS.fdb.leg[1].joint.Phi1 =theta_transform(CHASSIS.joint_motor[0].fdb.pos, J3_ANGLE_OFFSET, J3_DIRECTION, 1);
  CHASSIS.fdb.leg[1].joint.Phi4 =theta_transform(CHASSIS.joint_motor[1].fdb.pos, J2_ANGLE_OFFSET, J2_DIRECTION, 1);
	
	CHASSIS.fdb.leg[0].joint.dPhi1 = CHASSIS.joint_motor[3].fdb.vel * (J1_DIRECTION);
  CHASSIS.fdb.leg[0].joint.dPhi4 = CHASSIS.joint_motor[2].fdb.vel * (J0_DIRECTION);
  CHASSIS.fdb.leg[1].joint.dPhi1 = CHASSIS.joint_motor[0].fdb.vel * (J3_DIRECTION);
  CHASSIS.fdb.leg[1].joint.dPhi4 = CHASSIS.joint_motor[1].fdb.vel * (J2_DIRECTION);
	
	  // =====更新关节电机力矩=====
  CHASSIS.fdb.leg[0].joint.T1 = CHASSIS.joint_motor[3].fdb.tor * (J1_DIRECTION);
  CHASSIS.fdb.leg[0].joint.T2 = CHASSIS.joint_motor[2].fdb.tor * (J0_DIRECTION);
  CHASSIS.fdb.leg[1].joint.T1 = CHASSIS.joint_motor[0].fdb.tor * (J3_DIRECTION);
  CHASSIS.fdb.leg[1].joint.T2 = CHASSIS.joint_motor[1].fdb.tor * (J2_DIRECTION);
	
		// =====更新驱动轮角速度===== 反馈转子速度除以减速比
	CHASSIS.fdb.leg[0].wheel.Velocity = CHASSIS.wheel_motor[1].fdb.vel * (W1_DIRECTION)/CHASSIS.wheel_motor[1].reduction_ratio;//rad/s
  CHASSIS.fdb.leg[1].wheel.Velocity = CHASSIS.wheel_motor[0].fdb.vel * (W0_DIRECTION)/CHASSIS.wheel_motor[0].reduction_ratio;//rad/s右
	
		// =====更新摆杆姿态=====
  float L0_Phi0[2];//存L0 Phi0
  float dL0_dPhi0[2];

	for (i = 0; i < 2; i++) {
        float last_dL0 = CHASSIS.fdb.leg[i].rod.dL0;
        float last_dPhi0 = CHASSIS.fdb.leg[i].rod.dPhi0;
     //   float last_dTheta = CHASSIS.fdb.leg[i].rod.dTheta;
        
		    // 更新腿长和摆角位置信息  通过关节电机角度正解到L0和phi0
		    GetL0AndPhi0(CHASSIS.fdb.leg[i].joint.Phi1, CHASSIS.fdb.leg[i].joint.Phi4, L0_Phi0);
		    //如果不考虑关节电机的phi1和phi4 那么L0 和  phi0的关系就是
        //屁股往前看               phi0都是  0-->>pi/2-->>pi
        CHASSIS.fdb.leg[i].rod.L0 = L0_Phi0[0]  ;
        CHASSIS.fdb.leg[i].rod.Phi0 = L0_Phi0[1];
		
		    CHASSIS.fdb.leg[i].rod.Theta = M_PI_2 - CHASSIS.fdb.leg[i].rod.Phi0 + CHASSIS.fdb.body.phi;//腿倾斜角
		

		
				 // 计算雅可比矩阵  根据phi1和phi4计算出末端的雅可比矩阵J
        CalcJacobian(CHASSIS.fdb.leg[i].joint.Phi1, CHASSIS.fdb.leg[i].joint.Phi4, CHASSIS.fdb.leg[i].J);
		    
		     // 一阶微分   通过雅可比矩阵求解出l0的微分和phi0的微分 同时求解出theta的微分
        GetdL0AnddPhi0(CHASSIS.fdb.leg[i].J, CHASSIS.fdb.leg[i].joint.dPhi1, CHASSIS.fdb.leg[i].joint.dPhi4,dL0_dPhi0);
        
		    //计算得到弹簧前馈补偿力 
		    CHASSIS.fdb.leg[i].rod.F_spring=LegController_CalcSpringForce(CHASSIS.fdb.leg[i].rod.L0);
		
        CHASSIS.fdb.leg[i].rod.dL0 = dL0_dPhi0[0];
        CHASSIS.fdb.leg[i].rod.dPhi0 = dL0_dPhi0[1];
				
//        CHASSIS.fdb.leg[i].rod.dTheta = -CHASSIS.fdb.leg[i].rod.dPhi0 + CHASSIS.fdb.body.phi_dot;
//				CHASSIS.fdb.leg[i].rod.dTheta = LowPassFilterCalc(&leg_dtheta_filter[i], CHASSIS.fdb.leg[i].rod.dTheta);
        float dPhi0_filt = LowPassFilterCalc(&leg_dtheta_filter[i], CHASSIS.fdb.leg[i].rod.dPhi0);
        CHASSIS.fdb.leg[i].rod.dTheta = -dPhi0_filt + CHASSIS.fdb.body.phi_dot;

       
//        // 更新加速度信息  一阶微分--->>二阶微分  
//        float accel = (CHASSIS.fdb.leg[i].rod.dL0 - last_dL0) / (CHASSIS.duration * MS_TO_S);
//        CHASSIS.fdb.leg[i].rod.ddL0 = accel;

//        accel = (CHASSIS.fdb.leg[i].rod.dPhi0 - last_dPhi0) / (CHASSIS.duration * MS_TO_S);
//        CHASSIS.fdb.leg[i].rod.ddPhi0 = accel;

//        accel = (CHASSIS.fdb.leg[i].rod.dTheta - last_dTheta) / (CHASSIS.duration * MS_TO_S);
//        CHASSIS.fdb.leg[i].rod.ddTheta = accel;


        
		    // 计算支撑力 根据反馈的两个关节电机的力矩  以及计算得出的雅可比矩阵  可以得到等效摆杆地面的支持力 以及转动力
        float F[2];//F   T
        GetLegForce(CHASSIS.fdb.leg[i].J, CHASSIS.fdb.leg[i].joint.T1, CHASSIS.fdb.leg[i].joint.T2, F);
				
				CHASSIS.fdb.leg[i].rod.F=F[0];  
				CHASSIS.fdb.leg[i].rod.Tp=F[1];

        const Leg_t *leg = &CHASSIS.fdb.leg[i];
        const float length = leg->rod.L0;
        const float theta = leg->rod.Theta;
        const float vertical = cosf(theta);
        chassis_stand_hip_height_m[i] = length * vertical;
        chassis_stand_support_est_n[i] = length > 0.0f
            ? (F[0] + leg->rod.F_spring) * vertical + F[1] * sinf(theta) / length
            : 0.0f;
    }
	        CHASSIS.fdb.state.theta_l=CHASSIS.fdb.leg[0].rod.Theta;//写入状态
				  CHASSIS.fdb.state.theta_r=CHASSIS.fdb.leg[1].rod.Theta;
					CHASSIS.fdb.state.theta_l_dot=CHASSIS.fdb.leg[0].rod.dTheta;
				  CHASSIS.fdb.state.theta_r_dot=CHASSIS.fdb.leg[1].rod.dTheta;
}


////////更新机体imu
void UpdateBodyStatus(void)
{
	
	CHASSIS.fdb.body.roll=CHASSIS.imu->angle[0];
	CHASSIS.fdb.body.roll_dot=CHASSIS.imu->gyro[0];
	
  //机体系pitch就是左右倾斜的角
	CHASSIS.fdb.body.pitch = CHASSIS.imu->angle[1];
	CHASSIS.fdb.body.pitch_dot=CHASSIS.imu->gyro[1];
	
	CHASSIS.fdb.body.yaw=CHASSIS.imu->angle[2];
	CHASSIS.fdb.body.yaw_dot=CHASSIS.imu->gyro[2];
	
		 // 更新加速度反馈数据，记录下来方便使用
    float ax = CHASSIS.imu->accel[0];
    float ay = CHASSIS.imu->accel[1];
    float az = CHASSIS.imu->accel[2];
	
		    // 计算几个常用的三角函数值，减少重复计算
    float cos_roll = cosf(CHASSIS.fdb.body.roll);
    float sin_roll = sinf(CHASSIS.fdb.body.roll);
    float cos_pitch = cosf(CHASSIS.fdb.body.pitch);
    float sin_pitch = sinf(CHASSIS.fdb.body.pitch);
    float cos_yaw = cosf(CHASSIS.fdb.body.yaw);
    float sin_yaw = sinf(CHASSIS.fdb.body.yaw);
		
				// 计算重力加速度在各个轴上的分量
    CHASSIS.fdb.body.gx = -GRAVITY * sin_pitch;
    CHASSIS.fdb.body.gy = GRAVITY * sin_roll * cos_pitch;
    CHASSIS.fdb.body.gz = GRAVITY * cos_roll * cos_pitch;
		
		    // 消除重力加速度的影响，获取机体坐标系下的加速度
    CHASSIS.fdb.body.x_accel = ax - CHASSIS.fdb.body.gx;
    CHASSIS.fdb.body.y_accel = ay - CHASSIS.fdb.body.gy;
    CHASSIS.fdb.body.z_accel = az - CHASSIS.fdb.body.gz;

    CHASSIS.fdb.body.phi     = BODY_PITCH_DIRECTION * (CHASSIS.fdb.body.roll);
    CHASSIS.fdb.body.phi_dot = BODY_PITCH_DIRECTION * CHASSIS.fdb.body.roll_dot;
    CHASSIS.fdb.body.phi_dot = LowPassFilterCalc(&body_phi_dot_filter,BODY_PITCH_DIRECTION * CHASSIS.fdb.body.roll_dot);
 
        CHASSIS.fdb.state.theta_body     = CHASSIS.fdb.body.phi;
        CHASSIS.fdb.state.theta_body_dot = CHASSIS.fdb.body.phi_dot;
        CHASSIS.fdb.state.yaw            = CHASSIS.fdb.body.yaw;
        CHASSIS.fdb.state.yaw_dot        = CHASSIS.fdb.body.yaw_dot;
 

}


/////////////////////
/**
 * @brief  机体运动状态观测器
 * @param  none
 */
float s_dot_raw;
void BodyMotionObserve(void)
{
/* 沿用旧版的轮轴角速度补偿写法 */
//       float v_left = WHEEL_RADIUS *
//               (CHASSIS.fdb.leg[0].wheel.Velocity
//                    - CHASSIS.fdb.leg[0].rod.dTheta
//                    + CHASSIS.fdb.body.phi_dot);

//			float v_right = WHEEL_RADIUS *
//							(CHASSIS.fdb.leg[1].wheel.Velocity
//										- CHASSIS.fdb.leg[1].rod.dTheta
//										+ CHASSIS.fdb.body.phi_dot);
	       float v_left = WHEEL_RADIUS *
               CHASSIS.fdb.leg[0].wheel.Velocity;
                  

			float v_right = WHEEL_RADIUS *
							CHASSIS.fdb.leg[1].wheel.Velocity;
			
        s_dot_raw = 0.5f * (v_left + v_right);
			//滤波
            CHASSIS.fdb.state.s_dot = LowPassFilterCalc(&s_dot_filter, s_dot_raw);
            CHASSIS.fdb.state.s += CHASSIS.fdb.state.s_dot * dt_s;

}

//LQR 注单位：m、m/s、rad、rad/s？？？待验证
static void CalcLQR()
{
   const State_t *state = &CHASSIS.fdb.state;
   float x_error[10];
	 CHASSIS.lqr.wbr_x[0] = state->s;
   CHASSIS.lqr.wbr_x[1] = state->s_dot;

     CHASSIS.lqr.wbr_x[2] = state->yaw;
     CHASSIS.lqr.wbr_x[3] = state->yaw_dot;

    CHASSIS.lqr.wbr_x[4] = state->theta_l;
     CHASSIS.lqr.wbr_x[5] = state->theta_l_dot;

     CHASSIS.lqr.wbr_x[6] = state->theta_r;
     CHASSIS.lqr.wbr_x[7] = state->theta_r_dot;

     CHASSIS.lqr.wbr_x[8] = state->theta_body;
     CHASSIS.lqr.wbr_x[9] = state->theta_body_dot;

    for (uint8_t i = 0U; i < 10U; ++i)
    {
        x_error[i] = CHASSIS.lqr.wbr_x[i] - CHASSIS.lqr.wbr_xref[i];
    }
		
		//yaw偏航过零回绕
		while (x_error[2] > (float)M_PI)  { x_error[2] -= 2.0f * (float)M_PI; }
     while (x_error[2] < -(float)M_PI) { x_error[2] += 2.0f * (float)M_PI; }
   //原始位移误差
    chassis_stand_position_error_m = x_error[0];
    if (isfinite(x_error[0]))
    {  //是否为固定高度模式
				//防止过大
           x_error[0] = fp32_constrain(x_error[0], -lqr_pos_error_limit_m, lqr_pos_error_limit_m);
    }
    chassis_stand_position_error_used_m = x_error[0];
    stand_speed_error_used_mps = x_error[1];

    float Ll = fp32_constrain(CHASSIS.fdb.leg[0].rod.L0, 0.135f, 0.357f);
  float Lr = fp32_constrain(CHASSIS.fdb.leg[1].rod.L0, 0.135f, 0.357f);
	

  CHASSIS.lqr.wbr_lqr_valid = WbrLqrStep(Ll, Lr, x_error,
                                           CHASSIS.lqr.wbr_K, CHASSIS.lqr.wbr_u,
                                           1.0f, 1.0f, 0.0f);
}

/**
 * @brief 腿部力矩控制
   F沿腿长支持力 地面给
   F_pd腿长虚拟弹簧阻尼
   F0前馈
 */
//注：后期加跳跃，离地
float F_roll, l0_err, F_pd;
//力矩优先级保护，优先满足TP
/* Find the axial-force interval that fits both joints with the chosen swing torque. */
static float LimitStandLegForce(float force, float swing, float J[2][2], float joint_torque_limit)
{
    float min_force = -FLT_MAX;
    float max_force = FLT_MAX;
    for (uint8_t joint = 0U; joint < 2U; joint++)
    {
        float axial = J[0][joint];
        float swing_torque = J[1][joint] * swing;
        if (fabsf(axial) > 1.0e-6f)
        {
            float lower = (-joint_torque_limit - swing_torque) / axial;
            float upper = ( joint_torque_limit - swing_torque) / axial;
            min_force = fmaxf(min_force, fminf(lower, upper));
            max_force = fminf(max_force, fmaxf(lower, upper));
        }
    }
    return fp32_constrain(force, min_force, max_force);
}

static void LegTorqueController(float support_force, float joint_torque_limit)
{
	//落复
	const bool lying_down_drop = CHASSIS.mode == CHASSIS_STAND_UP &&
                                 chassis_stand_rise_phase == STAND_RISE_LIE_DOWN;
    const bool rising = CHASSIS.mode == CHASSIS_STAND_UP &&
                        chassis_stand_rise_phase != STAND_RISE_HOLD &&
                        !lying_down_drop;
	///////
   //  const bool rising = CHASSIS.mode == CHASSIS_STAND_UP && chassis_stand_rise_phase != STAND_RISE_HOLD;//support_force固定力BODY_MASS_FN 

    const bool ground_rise = rising && stand_rise_from_ground;
    const float swing_kp = chassis_stand_rise_phase == STAND_RISE_PREPOSITION? stand_rise_preposition_swing_kp : 10.0f;
   const bool positioning_legs = chassis_stand_rise_phase == STAND_RISE_PREPOSITION;
	F_roll = stand_rise_load_blend > 0.0f ? fp32_constrain(PID_calc(&CHASSIS.pid.roll_angle, CHASSIS.fdb.body.pitch, 0.0f), -80.0f, 80.0f) : 0.0f;
    chassis_stand_force_limited_mask = 0U;

    for (uint8_t i = 0U; i < 2U; i++)
    {
        Leg_t *leg = &CHASSIS.fdb.leg[i];
        float roll_force = (i == 0U) ? -F_roll : F_roll;
        float force;//沿腿支持力
        float support_swing;//非平衡态的腿摆回正力矩
        float swing;//虚拟摆动力矩
        float swing_gain;//中摆动力矩对关节力矩的最大放大系数

        CHASSIS.ref.rod_L0[i] = fp32_constrain(CHASSIS.ref.rod_L0[i], MIN_LEG_LENGTH, MAX_LEG_LENGTH);
        l0_err = CHASSIS.ref.rod_L0[i] - leg->rod.L0;//腿长位置误差
        F_pd = fp32_constrain(LEG_KP * l0_err - LEG_KD * leg->rod.dL0, -150.0f, 150.0f);
        const float vertical_load = stand_rise_load_blend * (support_force + roll_force);
        /* Resolve chassis weight along and perpendicular to the virtual leg on the floor rise. */
   //			const float axial_support = ground_rise ? vertical_load * cosf(leg->rod.Theta) : vertical_load;
       const float axial_support = ground_rise? (positioning_legs ? 0.5f : 1.0f) * vertical_load * cosf(leg->rod.Theta): vertical_load;


		//	force = stand_support_blend * (axial_support + F_pd - leg->rod.F_spring);
   /////////////////////新增
			if (lying_down_drop)
        {
            /* 复刻第二个代码 CHASSIS_STAND_UP：撤掉支撑力，-30N 负前馈+缩腿PD 抵消 450N 气弹簧 */
            force = -30.0f + F_pd - leg->rod.F_spring;
        }
        else
        {
            float net_axial = axial_support + F_pd;
            if (stand_lie_down_active && CHASSIS.mode == CHASSIS_FREE)
            {
                /* 速降时保留 15N/腿压地力，防止急缩把轮子拽离地打滑 */
                net_axial = fmaxf(net_axial, 15.0f);
            }
            force = stand_support_blend * (net_axial - leg->rod.F_spring);
        }

        if (lying_down_drop)
        {
            const float theta_error = leg->rod.Theta - CHASSIS.ref.rod_Angle[i];
            support_swing = fp32_constrain(12.0f * theta_error - 2.0f * leg->rod.dPhi0, -6.0f, 6.0f);
        }
		////////////////	
			
    else   if (rising)
        {
            const float theta_error = leg->rod.Theta - CHASSIS.ref.rod_Angle[i];
            const float swing_kd = ground_rise ? 2.5f : 1.0f;
            float swing_raw = swing_kp * theta_error - swing_kd * leg->rod.dPhi0;
            if (ground_rise)
            {
                swing_raw += vertical_load * leg->rod.L0 * sinf(leg->rod.Theta);
            }
            /* 对总摆矩统一限幅，杜绝 LimitStandLegForce 削减轴向回拉力导致跳车 */
            const float swing_limit = ground_rise ? 16.0f : 3.0f;
            support_swing = fp32_constrain(swing_raw, -swing_limit, swing_limit);
        }
        else
        {
            support_swing = fp32_constrain(3.0f * leg->rod.Theta - leg->rod.dPhi0, -1.2f, 1.2f);//支撑模式
        }
            swing = (1.0f - stand_balance_blend) * stand_support_blend * support_swing- stand_balance_blend * CHASSIS.lqr.wbr_u[2U + i];//缓启动

           swing_gain = fmaxf(fabsf(leg->J[1][0]), fabsf(leg->J[1][1]));
        if (swing_gain > 1.0e-6f)
        {
            float max_swing = joint_torque_limit / swing_gain;
            swing = fp32_constrain(swing, -max_swing, max_swing);
        }
        chassis_stand_requested_f0[i] = force;
        CHASSIS.cmd.leg[i].rod.F = LimitStandLegForce(force, swing, leg->J, joint_torque_limit);
        if (fabsf(CHASSIS.cmd.leg[i].rod.F - force) > 0.01f)
        {
            chassis_stand_force_limited_mask |= 1U << i;
        }
        CHASSIS.cmd.leg[i].rod.Tp = swing;
        CalcVmc(CHASSIS.cmd.leg[i].rod.F, swing, leg->J, CHASSIS.cmd.leg[i].joint.T);
    }
}


static void StopStand(uint8_t fault)
{
    if (CHASSIS.mode == CHASSIS_FREE)
    {
        chassis_stand_balance_trace.exit_fault = fault;
    }

    /* 正常趴下落地后直接纯零力；仅站立/起立急停时启用短时防弹阻尼 */
    if (CHASSIS.mode == CHASSIS_FREE ||
        (CHASSIS.mode == CHASSIS_STAND_UP && chassis_stand_rise_phase != STAND_RISE_LIE_DOWN))
    {
        stand_powerless_damp_active = true;
        stand_powerless_damp_start_tick = osKernelGetTickCount();
    }

    if (fault != STAND_OK)
    {
        chassis_stand_fault = fault;
    }

    CHASSIS.mode = CHASSIS_POWERLESS;
    chassis_stand_rise_phase = STAND_RISE_IDLE;
    stand_support_blend = 0.0f;
    stand_rise_load_blend = 0.0f;
    stand_rise_from_ground = false;
    stand_balance_blend = 0.0f;
    stand_rc_start_armed = false;
    stand_rc_drive_selected = false;
    stand_rc_drive_armed = false;
    stand_rc_drive_entered = false;
    stand_lie_down_active = false;
    stand_lie_down_ready_s = 0.0f;
    chassis_selfon_phase = STAND_SELFON_IDLE;
    stand_selfon_handoff = false;
    stand_selfon_ready_s = 0.0f;
    chassis_stand_force_limited_mask = 0U;
    CHASSIS.lqr.wbr_lqr_valid = 0;
    memset(&CHASSIS.cmd, 0, sizeof(CHASSIS.cmd));
    memset(CHASSIS.lqr.wbr_u, 0, sizeof(CHASSIS.lqr.wbr_u));

    for (uint8_t i = 0U; i < 2U; ++i)
    {
        chassis_stand_requested_f0[i] = 0.0f;
        CHASSIS.wheel_motor[i].set.tor = 0.0f;
    }
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        CHASSIS.joint_motor[i].set.tor = 0.0f;
    }
}
    /* 后面原有清零代码保持不变 */
//static void StopStand(uint8_t fault)
//{
//	
//	
//    if (CHASSIS.mode == CHASSIS_FREE)
//    {
//        chassis_stand_balance_trace.exit_fault = fault;
//    }
//		
//		if (CHASSIS.mode == CHASSIS_FREE || CHASSIS.mode == CHASSIS_STAND_UP)
//    {
//        stand_powerless_damp_active = true;
//        stand_powerless_damp_start_tick = osKernelGetTickCount();
//    }
//		
//    if (fault != STAND_OK)
//    {
//        chassis_stand_fault = fault;
//    }

//    CHASSIS.mode = CHASSIS_POWERLESS;
//    chassis_stand_rise_phase = STAND_RISE_IDLE;
//    stand_support_blend = 0.0f;
//    stand_rise_load_blend = 0.0f;
//    stand_rise_from_ground = false;
//    stand_balance_blend = 0.0f;
//    stand_rc_start_armed = false;
//    stand_rc_drive_selected = false;
//    stand_rc_drive_armed = false;
//    chassis_selfon_phase = STAND_SELFON_IDLE;
//    stand_selfon_handoff = false;
//    stand_selfon_ready_s = 0.0f;
//    chassis_stand_force_limited_mask = 0U;
//    CHASSIS.lqr.wbr_lqr_valid = 0;
//    memset(&CHASSIS.cmd, 0, sizeof(CHASSIS.cmd));
//    memset(CHASSIS.lqr.wbr_u, 0, sizeof(CHASSIS.lqr.wbr_u));

//    for (uint8_t i = 0U; i < 2U; ++i)
//    {
//        chassis_stand_requested_f0[i] = 0.0f;
//        CHASSIS.wheel_motor[i].set.tor = 0.0f;
//    }
//    for (uint8_t i = 0U; i < 4U; ++i)
//    {
//        CHASSIS.joint_motor[i].set.tor = 0.0f;
//    }
//}

//	检查车身俯仰、侧倾、左右腿摆角、腿长、雅可比是否接近奇异，以及反馈是否有效
static uint16_t StandPoseFaultMask(const StandPoseLimits_s *limits)
{
    uint16_t mask = 0U;

    if (!(fabsf(CHASSIS.fdb.body.phi) <= limits->body_phi_rad))
    {
        mask |= STAND_POSE_BODY_PHI;
    }
    if (!(fabsf(CHASSIS.fdb.body.pitch) <= 0.1745f))
    {
        mask |= STAND_POSE_BODY_ROLL;
    }

    for (uint8_t i = 0U; i < 2U; i++)
    {
        const Leg_t *leg = &CHASSIS.fdb.leg[i];
        float determinant = leg->J[0][0] * leg->J[1][1] - leg->J[0][1] * leg->J[1][0];
        if (!(fabsf(leg->rod.Theta) <= limits->leg_theta_rad))
        {
            mask |= (uint16_t)(STAND_POSE_LEFT_ANGLE << i);
        }
        if (!(leg->rod.L0 >= MIN_LEG_LENGTH && leg->rod.L0 <= MAX_LEG_LENGTH))
        {
            mask |= (uint16_t)(STAND_POSE_LEFT_LENGTH << i);
        }
        if (!isfinite(determinant) || fabsf(determinant) <= 1.0e-5f)
        {
            mask |= (uint16_t)(STAND_POSE_LEFT_JACOBIAN << i);
        }
        if (!(isfinite(leg->rod.dL0) && isfinite(leg->rod.dPhi0) &&
              isfinite(leg->rod.F_spring) && isfinite(CHASSIS.ref.rod_L0[i])))
        {
            mask |= (uint16_t)(STAND_POSE_LEFT_DATA << i);
        }
    }
    return mask;
}
//判断车身前后和左右角速度是否都在 0.5 rad/s 以内
static bool StandSupportHoldRateValid(void)
{
    return fabsf(CHASSIS.fdb.body.phi_dot) <= stand_support_hold_body_rate_limit_rad_s &&fabsf(CHASSIS.fdb.body.pitch_dot) <= stand_support_hold_body_rate_limit_rad_s;
}

//	在姿态保护触发时保存当拍的
static void CaptureStandPoseFault(uint16_t mask,bool entering_balance,const StandPoseLimits_s *limits)
{
    volatile StandPoseSnapshot_s *snapshot = &chassis_stand_pose_snapshot;
    snapshot->tick = osKernelGetTickCount();
    snapshot->reason_mask = mask;
	  snapshot->rise_phase = chassis_stand_rise_phase;
    snapshot->mode = CHASSIS.mode;
    snapshot->entering_balance = entering_balance;
    snapshot->body_phi_rad = CHASSIS.fdb.body.phi;
    snapshot->body_roll_rad = CHASSIS.fdb.body.pitch;
    for (uint8_t i = 0U; i < 2U; i++)
    {
        snapshot->leg_theta_rad[i] = CHASSIS.fdb.leg[i].rod.Theta;
        snapshot->leg_length_m[i] = CHASSIS.fdb.leg[i].rod.L0;
    }
    snapshot->wheel_current_cmd[0] = CHASSIS.wheel_motor[1].set.curr;
    snapshot->wheel_current_cmd[1] = CHASSIS.wheel_motor[0].set.curr;
    snapshot->body_phi_limit_rad = limits->body_phi_rad;
    snapshot->leg_theta_limit_rad = limits->leg_theta_rad;
    snapshot->position_error_m = chassis_stand_position_error_m;
    snapshot->position_error_used_m = chassis_stand_position_error_used_m;
    snapshot->sequence++;
}
//	把两侧当前实测腿长抄到目标腿长
static void HoldStandLegLengths(void)
{
    for (uint8_t i = 0U; i < 2U; ++i)
    {
        CHASSIS.ref.rod_L0[i] = CHASSIS.fdb.leg[i].rod.L0;
    }
}
//	起立超时、尚未切到保持时，保存两腿的目标与实测、轴向力、摆矩和四个关节力矩。
static void CaptureStandRiseTimeout(uint32_t now)
{
    volatile StandRiseTimeoutSnapshot_s *snapshot = &chassis_stand_rise_timeout_snapshot;
    snapshot->tick = now;
    snapshot->phase = chassis_stand_rise_phase;
    snapshot->force_limited_mask = chassis_stand_force_limited_mask;

    /* The command fields still hold the last rising tick, before support takes over. */
    for (uint8_t i = 0U; i < 2U; ++i)
    {
        const Leg_t *leg = &CHASSIS.fdb.leg[i];
        volatile StandRiseLegSnapshot_s *sample = &snapshot->leg[i];
        sample->length_ref_m = CHASSIS.ref.rod_L0[i];
        sample->length_m = leg->rod.L0;
        sample->angle_ref_rad = CHASSIS.ref.rod_Angle[i];
        sample->angle_rad = leg->rod.Theta;
        sample->height_gain_m = chassis_stand_rise_height_gain_m[i];
        sample->axial_force_request_n = chassis_stand_requested_f0[i];
        sample->axial_force_cmd_n = CHASSIS.cmd.leg[i].rod.F;
        sample->axial_force_feedback_n = leg->rod.F;
        sample->spring_force_n = leg->rod.F_spring;
        sample->swing_cmd_nm = CHASSIS.cmd.leg[i].rod.Tp;
        sample->swing_feedback_nm = leg->rod.Tp;
    }
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        snapshot->joint_torque_cmd_nm[i] = CHASSIS.joint_motor[i].set.tor;
        snapshot->joint_torque_feedback_nm[i] = CHASSIS.joint_motor[i].fdb.tor;
    }
    snapshot->sequence++;
}
static bool StandStartNeedsPreposition(void)
{
    bool outside_supported_angle = false;
    for (uint8_t i = 0U; i < 2U; ++i)
    {
        if (!(chassis_stand_hip_height_m[i] <= chassis_stand_belly_release_h_m[i]))
        {
            return false;
        }
        outside_supported_angle = outside_supported_angle ||
            fabsf(CHASSIS.fdb.leg[i].rod.Theta) > stand_pose_limits[STAND_POSE_SUPPORTED].leg_theta_rad;
    }
    return outside_supported_angle;
}

static bool BeginStandRise(uint32_t now, bool preposition)
{
    for (uint8_t i = 0U; i < 2U; ++i)
    {
        const Leg_t *leg = &CHASSIS.fdb.leg[i];
        const float start_height = chassis_stand_hip_height_m[i];
        const float belly_release = chassis_stand_belly_release_h_m[i];
        if (!isfinite(start_height) || !isfinite(belly_release) || belly_release <= 0.0f)
        {
            return false;
        }

        const float clear_height = fmaxf(start_height + stand_rise_min_lift_m,
                                         belly_release + stand_belly_clear_margin_m);
        if (clear_height + stand_belly_clear_margin_m > MAX_LEG_LENGTH)
        {
            return false;
        }

        stand_rise_start_height_m[i] = start_height;
        stand_rise_clear_height_m[i] = clear_height;
        CHASSIS.ref.rod_Angle[i] = leg->rod.Theta;
        chassis_stand_rise_height_gain_m[i] = 0.0f;
    }
    HoldStandLegLengths();
    chassis_stand_rise_phase = preposition ? STAND_RISE_PREPOSITION : STAND_RISE_LIFT;
    stand_rise_load_blend = preposition ? 0.0f : 1.0f;
    stand_rise_from_ground = preposition;
    chassis_stand_rise_timeout_phase = STAND_RISE_IDLE;
    stand_rise_phase_tick = now;
    stand_rise_ready_s = 0.0f;
    chassis_stand_fault = STAND_OK;
    return true;
}

//static void UpdateStandPreposition(uint32_t now, float step_s)
//{
//    const float retract_step = stand_rise_retract_rate_mps * step_s;
//    const float extend_step = stand_rise_extend_rate_mps * step_s;
//    const float min_length = 0.160;
//	   bool ready = stand_support_blend >= 1.0f &&
//                 stand_rise_load_blend >= 1.0f &&
//                 StandPoseFaultMask(&stand_pose_limits[STAND_POSE_ENTERING]) == 0U;
//  //  bool ready = StandSupportHoldRateValid();

//    for (uint8_t i = 0U; i < 2U; ++i)
//    {
//        const Leg_t *leg = &CHASSIS.fdb.leg[i];
//        const float theta = leg->rod.Theta;
//        const float angle_ref = CHASSIS.ref.rod_Angle[i];
//    //    const float projection = cosf(theta);
//     //   const float height_length = stand_rise_start_height_m[i] / projection;
//     //   const float length_target = fp32_constrain(height_length, min_length, MAX_LEG_LENGTH);   
//			/* Follow the measured swing so the leg does not retract before the foot moves. */
//      //  CHASSIS.ref.rod_L0[i] += fp32_constrain(length_target - CHASSIS.ref.rod_L0[i],-retract_step, extend_step);
//const float projection = fmaxf(cosf(theta), 0.20f);
//        const float ref_projection = fmaxf(cosf(angle_ref), 0.25f);
//        const float height_length = stand_rise_start_height_m[i] / ref_projection;
//        const float length_target = fp32_constrain(height_length, min_length, MAX_LEG_LENGTH);
//        CHASSIS.ref.rod_L0[i] += fp32_constrain(length_target - CHASSIS.ref.rod_L0[i],
//                                                -retract_step, extend_step);
//			
//        float angle_rate = stand_rise_theta_rate_rad_s;
//        if (height_length > min_length)
//        {
//            /* d(height / cos(theta))/d(theta) sets the retraction needed for a swing. */
//            const float length_slope = fabsf(length_target * sinf(theta) / projection);
//            if (length_slope * angle_rate > stand_rise_retract_rate_mps)
//            {
//                angle_rate = stand_rise_retract_rate_mps / length_slope;
//            }
//        }

//        const float goal = fp32_constrain(angle_ref, -stand_rise_preposition_goal_rad,
//                                           stand_rise_preposition_goal_rad);
//        const float angle_step = angle_rate * step_s;
//        const float requested_step = fp32_constrain(goal - angle_ref, -angle_step, angle_step);
//        const float lead = angle_ref - theta;
//        const float min_step = fminf(0.0f, -stand_rise_preposition_angle_lead_rad - lead);
//        const float max_step = fmaxf(0.0f, stand_rise_preposition_angle_lead_rad - lead);
//        CHASSIS.ref.rod_Angle[i] += fp32_constrain(requested_step, min_step, max_step);

//        ready = ready && fabsf(CHASSIS.ref.rod_Angle[i]) <= stand_rise_preposition_ready_rad &&
//                         fabsf(theta) <= stand_rise_preposition_ready_rad;
//        chassis_stand_rise_height_gain_m[i] = chassis_stand_hip_height_m[i] - stand_rise_start_height_m[i];
//    }

//    stand_rise_ready_s = ready ? stand_rise_ready_s + step_s : 0.0f;
//    if (stand_rise_ready_s >= stand_rise_ready_time_s)
//    {
//        chassis_stand_rise_phase = STAND_RISE_LIFT;
//        stand_rise_phase_tick = now;
//        stand_rise_ready_s = 0.0f;
//    }
//}
static bool UpdateStandPreposition(uint32_t now, float step_s)
{
    (void)now;
    const float retract_step = stand_rise_retract_rate_mps * step_s;
    const float extend_step = stand_rise_extend_rate_mps * step_s;
    const float min_length = 0.160f;
    /* 只要支撑斜坡完成、已开始加载且姿态进入 LQR 可接管窗，立刻准备交接 */
    bool ready = stand_support_blend >= 1.0f &&
                 stand_rise_load_blend >= 0.30f &&
                 StandPoseFaultMask(&stand_pose_limits[STAND_POSE_ENTERING]) == 0U;

    for (uint8_t i = 0U; i < 2U; ++i)
    {
        const Leg_t *leg = &CHASSIS.fdb.leg[i];
        const float theta = leg->rod.Theta;
        const float angle_ref = CHASSIS.ref.rod_Angle[i];
        const float projection = fmaxf(cosf(theta), 0.20f);
        const float ref_projection = fmaxf(cosf(angle_ref), 0.25f);
        const float height_length = stand_rise_start_height_m[i] / ref_projection;
        const float length_target = fp32_constrain(height_length, min_length, MAX_LEG_LENGTH);
        CHASSIS.ref.rod_L0[i] += fp32_constrain(length_target - CHASSIS.ref.rod_L0[i],
                                                -retract_step, extend_step);

        float angle_rate = stand_rise_theta_rate_rad_s;
        if (height_length > min_length)
        {
            const float length_slope = fabsf(length_target * sinf(theta) / projection);
            if (length_slope * angle_rate > stand_rise_retract_rate_mps)
            {
                angle_rate = stand_rise_retract_rate_mps / length_slope;
            }
        }

        /* 限制目标摆角不超过 body.phi（即 Phi0 不超过 90°），避免越过垂直位把车头按进地面 */
        const float body_phi_guard = fp32_constrain(CHASSIS.fdb.body.phi, -0.50f, 0.50f);
        const float goal = (theta >= 0.0f) ? fmaxf(0.0f, body_phi_guard)
                                           : fminf(0.0f, body_phi_guard);

        const float angle_step = angle_rate * step_s;
        const float requested_step = fp32_constrain(goal - angle_ref, -angle_step, angle_step);
        const float lead = angle_ref - theta;
        const float min_step = fminf(0.0f, -stand_rise_preposition_angle_lead_rad - lead);
        const float max_step = fmaxf(0.0f, stand_rise_preposition_angle_lead_rad - lead);
        CHASSIS.ref.rod_Angle[i] += fp32_constrain(requested_step, min_step, max_step);

        ready = ready && chassis_stand_hip_height_m[i] >= chassis_stand_belly_release_h_m[i];
        chassis_stand_rise_height_gain_m[i] = chassis_stand_hip_height_m[i] - stand_rise_start_height_m[i];
    }

    stand_rise_ready_s = ready ? stand_rise_ready_s + step_s : 0.0f;
    return stand_rise_ready_s >= stand_rise_ready_time_s;
}

static bool UpdateStandRise(uint32_t now)
{
    const float step_s = fp32_constrain(dt_s, 0.0f, 0.005f);
    if (chassis_stand_rise_phase == STAND_RISE_PREPOSITION)
    {
//        UpdateStandPreposition(now, step_s);
//        return false;
			return UpdateStandPreposition(now, step_s);
    }

    const float theta_step = stand_rise_theta_rate_rad_s * step_s;
    const bool recentering = chassis_stand_rise_phase == STAND_RISE_RECENTER;
    float projection[2];
    bool lifted = stand_support_blend >= 1.0f && stand_rise_load_blend >= 1.0f;
    bool legs_upright = true;
    bool both_wheels_loaded = true;

    for (uint8_t i = 0U; i < 2U; ++i)
    {
        const Leg_t *leg = &CHASSIS.fdb.leg[i];
        projection[i] = cosf(leg->rod.Theta);
        const float actual_height = leg->rod.L0 * projection[i];
        chassis_stand_rise_height_gain_m[i] = actual_height - stand_rise_start_height_m[i];
        lifted = lifted && actual_height >= stand_rise_clear_height_m[i];
        const float support = chassis_stand_support_est_n[i];
        both_wheels_loaded = both_wheels_loaded && isfinite(support) &&
                             support >= stand_rise_min_support_n;
        legs_upright = legs_upright && fabsf(leg->rod.Theta) <= stand_rise_theta_limit_rad;
    }

    for (uint8_t i = 0U; i < 2U; ++i)
    {
        const float height_target = fmaxf(
            stand_rise_start_height_m[i] + stand_rise_height_target_m,
            stand_rise_clear_height_m[i] + stand_belly_clear_margin_m);
        float length_target = height_target / projection[i];
        if (recentering && lifted)
        {
            CHASSIS.ref.rod_Angle[i] -= fp32_constrain(CHASSIS.ref.rod_Angle[i],
                                                      -theta_step, theta_step);
            /* Shorten with the planned angle, preserving clearance at the measured angle. */
            const float min_length = stand_rise_clear_height_m[i] / projection[i];
            length_target = fmaxf(height_target / cosf(CHASSIS.ref.rod_Angle[i]), min_length);
        }
        length_target = fp32_constrain(length_target, MIN_LEG_LENGTH, MAX_LEG_LENGTH);
        float retract_step = recentering && lifted ? -stand_rise_retract_rate_mps * step_s : 0.0f;
        CHASSIS.ref.rod_L0[i] += fp32_constrain(length_target - CHASSIS.ref.rod_L0[i],
                                               retract_step, stand_rise_extend_rate_mps * step_s);
    }

    bool ready = lifted;
    if (recentering)
    {
        ready = ready && legs_upright && both_wheels_loaded && StandSupportHoldRateValid() &&
                StandPoseFaultMask(&stand_pose_limits[STAND_POSE_ENTERING]) == 0U;
    }
    stand_rise_ready_s = ready ? stand_rise_ready_s + step_s : 0.0f;
    if (stand_rise_ready_s < stand_rise_ready_time_s)
    {
        return false;
    }
    if (recentering)
    {
        return true;
    }

    chassis_stand_rise_phase = STAND_RISE_RECENTER;
    stand_rise_phase_tick = now;
    stand_rise_ready_s = 0.0f;
    return false;
}
	//起立超时，或平衡时只有腿角超限且满足保持条件，就锁住当前腿长，进入 STAND_RISE_HOLD
static void HoldStandAfterFault(uint8_t fault)
{
    if (CHASSIS.mode == CHASSIS_FREE)
    {
        chassis_stand_balance_trace.exit_fault = fault;
    }
    HoldStandLegLengths();
    chassis_stand_fault = fault;
    chassis_stand_rise_phase = STAND_RISE_HOLD;
    CHASSIS.mode = CHASSIS_STAND_UP;
    stand_rc_drive_armed = false;
}
static void UpdateStandSelfOn(void)
{
    const uint32_t now = HAL_GetTick();
    const float phi = fabsf(CHASSIS.fdb.body.phi);
    if (g_chassis_debug.enabled_mask != 0x0FU)
    {
        StopStand(STAND_MOTOR_OFFLINE);
        return;
    }

    /* The field controller's sequence is for a fore/aft tip. */
    if (!isfinite(phi) || !(fabsf(CHASSIS.fdb.body.pitch) <= stand_selfon_side_tilt_limit_rad))
    {
        StopStand(STAND_SELFON_POSE_INVALID);
        return;
    }

    if (chassis_selfon_phase == STAND_SELFON_IDLE)
    {
        if (phi < stand_selfon_entry_phi_rad)
        {
            StopStand(STAND_SELFON_POSE_INVALID);
            return;
        }
        for (uint8_t i = 0U; i < 4U; ++i)
        {
            stand_selfon_start_pos[i] = CHASSIS.joint_motor[i].fdb.pos;
        }
        stand_selfon_start_ms = now;
        chassis_stand_fault = STAND_OK;
        chassis_selfon_phase = STAND_SELFON_ALIGN;
    }

    if ((uint32_t)(now - stand_selfon_start_ms) >= stand_selfon_timeout_ms)
    {
        StopStand(STAND_SELFON_TIMEOUT);
        return;
    }

    for (uint8_t i = 0U; i < 4U; ++i)
    {
        const Motor_s *motor = &CHASSIS.joint_motor[i];
        if (!(fabsf(motor->fdb.pos - stand_selfon_start_pos[i]) <= stand_selfon_joint_travel_rad) ||
            !(fabsf(motor->fdb.vel) <= 2.0f * stand_selfon_joint_rate_rad_s))
        {
            StopStand(STAND_SELFON_JOINT_LIMIT);
            return;
        }
        CHASSIS.joint_motor[i].set.tor = 0.0f;
    }

    for (uint8_t i = 0U; i < 2U; ++i)
    {
        const Leg_t *leg = &CHASSIS.fdb.leg[i];
        if (!isfinite(leg->rod.Phi0) || !(leg->rod.L0 >= MIN_LEG_LENGTH &&
                                         leg->rod.L0 <= MAX_LEG_LENGTH))
        {
            StopStand(STAND_SELFON_POSE_INVALID);
            return;
        }
    }

    if (StandPoseFaultMask(&stand_pose_limits[STAND_POSE_SUPPORTED]) == 0U)
    {
        const bool ready = !CHASSIS.wheel_motor[0].offline && !CHASSIS.wheel_motor[1].offline &&
                           StandSupportHoldRateValid();
        stand_selfon_ready_s = ready ? stand_selfon_ready_s + fp32_constrain(dt_s, 0.0f, 0.005f)
                                    : 0.0f;
        if (stand_selfon_ready_s >= stand_rise_ready_time_s)
        {
            chassis_selfon_phase = STAND_SELFON_IDLE;
            stand_selfon_handoff = true;
            CHASSIS.mode = CHASSIS_STAND_UP;
        }
        return;
    }
    stand_selfon_ready_s = 0.0f;

    if (phi <= stand_selfon_return_phi_rad)
    {
        chassis_selfon_phase = STAND_SELFON_RETURN;
    }
    else if (chassis_selfon_phase == STAND_SELFON_RETURN && phi >= stand_selfon_entry_phi_rad)
    {
        StopStand(STAND_SELFON_POSE_INVALID);
        return;
    }

    const float leg_angle_diff = CHASSIS.fdb.leg[0].rod.Phi0 - CHASSIS.fdb.leg[1].rod.Phi0;
    if (chassis_selfon_phase == STAND_SELFON_ALIGN && fabsf(theta_format(leg_angle_diff)) < 0.1f)
    {
        chassis_selfon_phase = STAND_SELFON_ROLL;
    }

    /* Port the field order to FD: left ID3/4 first, then right ID1/2. */
    const float left_rate = chassis_selfon_phase == STAND_SELFON_RETURN
                          ? -stand_selfon_joint_rate_rad_s : stand_selfon_joint_rate_rad_s;
    const float right_rate = chassis_selfon_phase == STAND_SELFON_ALIGN ? 0.0f : -left_rate;
    for (uint8_t i = 0U; i < 4U; ++i)
    {
        Motor_s *motor = &CHASSIS.joint_motor[i];
        const float rate = i < 2U ? right_rate : left_rate;
        const float torque = stand_selfon_joint_kd * (rate - motor->fdb.vel);
        motor->set.tor = fp32_constrain(torque, -stand_selfon_torque_limit_nm,
                                      stand_selfon_torque_limit_nm);
    }
}
////////////////////趴下函数（15kg车）
/* 阶段 0（平衡态）：从任意腿长速降到 ~0.15m，并微退轮子把腿带到身后，防止撤支撑时屁股后坐 */
static bool UpdateStandLieDownPrep(uint32_t now)
{
    const float dt = fp32_constrain(dt_s, 0.0f, 0.005f);
    const float step_l0 = 0.60f * dt;
    float *ref = CHASSIS.lqr.wbr_xref;

    ref[1] = 0.0f;
    ref[3] = 0.0f;
    for (uint8_t i = 0U; i < 2U; ++i)
    {
        CHASSIS.ref.rod_L0[i] += fp32_constrain(0.142f - CHASSIS.ref.rod_L0[i], -step_l0, step_l0);
    }
const float lie_down_low_length_m = 0.20f;  // 用实车验证过的低腿上限
const bool crouched =
    CHASSIS.fdb.leg[0].rod.L0 <= lie_down_low_length_m &&
    CHASSIS.fdb.leg[1].rod.L0 <= lie_down_low_length_m;

if (crouched)
{
    ref[0] = CHASSIS.fdb.state.s;
    ref[4] = 0.28f;
    ref[6] = 0.28f;
    ref[8] = 0.08f;
}
//    /* 腿降到 0.19m 以内后，放开位移锁死并轻微后带双腿 */
//    if (CHASSIS.fdb.leg[0].rod.L0 <= 0.165f && CHASSIS.fdb.leg[1].rod.L0 <= 0.165f)//0.19
//    {
//        ref[0] = CHASSIS.fdb.state.s;
//        ref[4] = 0.28f; /* +16 deg，腿在身后 */
//        ref[6] = 0.28f;
//        ref[8] = 0.08f; /* +4.5 deg 轻微前倾，引导机腹平落 */
//    }

    const bool legs_back = CHASSIS.fdb.leg[0].rod.Theta >= 0.14f &&
                           CHASSIS.fdb.leg[1].rod.Theta >= 0.14f;
const bool legs_settled =
    fabsf(CHASSIS.fdb.leg[0].rod.dL0) < 0.03f &&
    fabsf(CHASSIS.fdb.leg[1].rod.dL0) < 0.03f;
    //if ((crouched && legs_back) || (uint32_t)(now - stand_lie_down_tick) >= 800U)
    if (crouched && legs_back && legs_settled && StandSupportHoldRateValid())
		{
        /* 切入复刻第二个代码的“轮子断电 + 强缩腿落腹”阶段 */
        CHASSIS.mode = CHASSIS_STAND_UP;
        chassis_stand_rise_phase = STAND_RISE_LIE_DOWN;
        stand_rise_phase_tick = now;
        stand_lie_down_ready_s = 0.0f;
        stand_balance_blend = 0.0f;
        stand_rise_load_blend = 0.0f;
        stand_rise_from_ground = false;
        CHASSIS.ref.rod_L0[0] = 0.145f;
        CHASSIS.ref.rod_L0[1] = 0.145f;
        CHASSIS.ref.rod_Angle[0] = CHASSIS.fdb.leg[0].rod.Theta;
        CHASSIS.ref.rod_Angle[1] = CHASSIS.fdb.leg[1].rod.Theta;
        return true;
    }
    return false;
}

/* 阶段 1（撤支撑落腹）：轮毂归零，强缩腿抵消 450N 气弹簧并把腿后摆过 60°，随后自动断电趴平 */
static bool UpdateStandLieDownDrop(uint32_t now)
{
    const float dt = fp32_constrain(dt_s, 0.0f, 0.005f);
    const float angle_step = 2.0f * dt;
    bool belly_down = true;
    bool legs_swept = true;

    for (uint8_t i = 0U; i < 2U; ++i)
    {
        const Leg_t *leg = &CHASSIS.fdb.leg[i];
        const float theta = leg->rod.Theta;
        const float goal_angle = 1.15f; /* 目标后摆 66 deg */
        float next_angle = CHASSIS.ref.rod_Angle[i] +
                           fp32_constrain(goal_angle - CHASSIS.ref.rod_Angle[i], -angle_step, angle_step);
        /* 限制目标角超前实测角不超过 0.35 rad，保证平滑向后滑出 */
        CHASSIS.ref.rod_Angle[i] = fp32_constrain(next_angle, theta - 0.35f, theta + 0.35f);

        /* 摆过 50° 后允许腿长随趴地几何微放，避免与地面顶死 */
        float l0_target = 0.145f;
        if (theta >= 0.87f)
        {
            l0_target = fp32_constrain(0.095f / fmaxf(cosf(theta), 0.25f), 0.145f, MAX_LEG_LENGTH);
        }
        CHASSIS.ref.rod_L0[i] = l0_target;

        belly_down = belly_down && chassis_stand_hip_height_m[i] <= 0.115f;
        legs_swept = legs_swept && theta >= 1.05f; /* 双腿均超过 60°，气弹簧竖直分力 < 75N */
    }

    stand_lie_down_ready_s = (belly_down && legs_swept) ? stand_lie_down_ready_s + dt : 0.0f;
    return stand_lie_down_ready_s >= 0.05f || (uint32_t)(now - stand_rise_phase_tick) >= 1200U;
}
/////////////////////

//	控制流程的总调度
static void ConsoleNormal(void)
{
       
    const bool rising = CHASSIS.mode == CHASSIS_STAND_UP;
    const bool holding = rising && chassis_stand_rise_phase == STAND_RISE_HOLD;
    const float support_force = chassis_stand_support_n;
   
	    switch (CHASSIS.mode)
    {
        case CHASSIS_POWERLESS:
            return;
        case CHASSIS_selfon:
            UpdateStandSelfOn();
            return;

        case CHASSIS_STAND_UP:
        case CHASSIS_FREE:
            break;

        default:
            StopStand(STAND_INVALID_REQUEST);
            return;
    }
 if (!isfinite(support_force) || support_force < 0.0f)
    {
        StopStand(STAND_INVALID_REQUEST);
        return;
    }
    if (g_chassis_debug.enabled_mask != 0x0FU ||(!holding && (CHASSIS.wheel_motor[0].offline ||CHASSIS.wheel_motor[1].offline)))
    {
        StopStand(STAND_MOTOR_OFFLINE);
        return;
    }
		const bool lying_down_drop = rising && chassis_stand_rise_phase == STAND_RISE_LIE_DOWN;
    const bool preposition = rising && (chassis_stand_rise_phase == STAND_RISE_PREPOSITION ||
        (chassis_stand_rise_phase == STAND_RISE_IDLE && StandStartNeedsPreposition()));
    const StandPoseLimits_s *limits = (preposition || lying_down_drop)
        ? &stand_pose_limits[STAND_POSE_GROUND]
        : &stand_pose_limits[rising ? STAND_POSE_SUPPORTED : STAND_POSE_RUNNING];
//    const bool preposition = rising && (chassis_stand_rise_phase == STAND_RISE_PREPOSITION ||
//        (chassis_stand_rise_phase == STAND_RISE_IDLE && StandStartNeedsPreposition()));
//    const StandPoseLimits_s *limits = preposition ? &stand_pose_limits[STAND_POSE_GROUND] :
//        &stand_pose_limits[rising ? STAND_POSE_SUPPORTED : STAND_POSE_RUNNING];
  uint16_t pose_fault = StandPoseFaultMask(limits);
    if (holding && !StandSupportHoldRateValid())
    {
        pose_fault |= STAND_POSE_HOLD_BODY_RATE;
    }
    if (pose_fault != 0U)
    {
        const uint16_t leg_angle_mask = STAND_POSE_LEFT_ANGLE |
                                       (STAND_POSE_LEFT_ANGLE << 1U);
        CaptureStandPoseFault(pose_fault, rising && !holding, limits);
        if (rising || (pose_fault & ~leg_angle_mask) != 0U ||
            StandPoseFaultMask(&stand_pose_limits[STAND_POSE_SUPPORTED]) != 0U ||
            !StandSupportHoldRateValid())
        {
            StopStand(STAND_POSE_OUT_OF_RANGE);
            return;
        }
        HoldStandAfterFault(STAND_POSE_OUT_OF_RANGE);
    }

    stand_support_blend = fminf(1.0f, stand_support_blend + 0.001f);
   if (CHASSIS.mode == CHASSIS_STAND_UP &&chassis_stand_rise_phase != STAND_RISE_HOLD)
    {
        const uint32_t now = osKernelGetTickCount();
			/////////
			if (lying_down_drop)
        {
            if (UpdateStandLieDownDrop(now))
            {
                StopStand(STAND_OK);
                return;
            }
        }
				else{ 
			/////////
        if (chassis_stand_rise_phase == STAND_RISE_IDLE)
        {
            PID_clear(&CHASSIS.pid.roll_angle);
            if (!BeginStandRise(now, preposition))
            {
                StopStand(STAND_RISE_CLEARANCE_INVALID);
                return;
            }
        }

  if (UpdateStandRise(now))
        {
            chassis_stand_rise_phase = STAND_RISE_IDLE;
            memset(CHASSIS.lqr.wbr_xref, 0, sizeof(CHASSIS.lqr.wbr_xref));
            CHASSIS.lqr.wbr_xref[0] = CHASSIS.fdb.state.s;
            CHASSIS.lqr.wbr_xref[2] = CHASSIS.fdb.state.yaw;
					/* 从当前前倾角的 70% 平滑过渡到 0°，避免 30° 阶跃把轮子猛甩出去 */
            CHASSIS.lqr.wbr_xref[8] = fp32_constrain(0.70f * CHASSIS.fdb.body.phi, -0.45f, 0.45f);
            
					  stand_rc_drive_armed = false;
					  stand_selfon_handoff = false;
					  stand_balance_enter_tick = now;
            CHASSIS.mode = CHASSIS_FREE;
        }
        else if ((uint32_t)(now - stand_rise_phase_tick) >=
                 (preposition ? stand_rise_preposition_timeout_ticks : stand_rise_phase_timeout_ticks))
        {
            CaptureStandRiseTimeout(now);
            chassis_stand_rise_timeout_phase = chassis_stand_rise_phase;
            if (preposition)
            {
                StopStand(STAND_RISE_TIMEOUT);
                return;
            }
            HoldStandAfterFault(STAND_RISE_TIMEOUT);
        }
    }
	}
//  if (CHASSIS.mode == CHASSIS_FREE)
//    {  //俯仰参考归零斜坡
//			  const float phi_ref_step = 1.0f * fp32_constrain(dt_s, 0.0f, 0.005f);
//        CHASSIS.lqr.wbr_xref[8] -= fp32_constrain(CHASSIS.lqr.wbr_xref[8], -phi_ref_step, phi_ref_step);
//              ChassisReference();
//         CalcLQR();
//        if (!CHASSIS.lqr.wbr_lqr_valid)
//        {
//            StopStand(STAND_LQR_INVALID);
//            return;
//        }
//        stand_balance_blend = fminf(1.0f, stand_balance_blend + 0.01f);
//    }
//    else
//    {
//        stand_balance_blend = 0.0f;
//        CHASSIS.lqr.wbr_lqr_valid = 0;
//        memset(CHASSIS.lqr.wbr_u, 0, sizeof(CHASSIS.lqr.wbr_u));
//    }

//    const bool positioning_legs = chassis_stand_rise_phase == STAND_RISE_PREPOSITION;
//if (!positioning_legs ||stand_rise_load_blend > 0.0f ||
//        (fabsf(CHASSIS.fdb.leg[0].rod.Theta) <= stand_rise_preposition_load_angle_rad &&
//         fabsf(CHASSIS.fdb.leg[1].rod.Theta) <= stand_rise_preposition_load_angle_rad &&
//         CHASSIS.fdb.leg[0].rod.L0 <= 0.195f &&
//         CHASSIS.fdb.leg[1].rod.L0 <= 0.195f))
//    {
//        stand_rise_load_blend = fminf(1.0f, stand_rise_load_blend + 0.002f);
//    }
////////////
if (CHASSIS.mode == CHASSIS_FREE)
    {
        if (stand_lie_down_active && UpdateStandLieDownPrep(osKernelGetTickCount()))
        {
            stand_balance_blend = 0.0f;
            CHASSIS.lqr.wbr_lqr_valid = 0;
            memset(CHASSIS.lqr.wbr_u, 0, sizeof(CHASSIS.lqr.wbr_u));
        }
        else
        {
            if (!stand_lie_down_active)
            {
                const float phi_ref_step = 1.0f * fp32_constrain(dt_s, 0.0f, 0.005f);
                CHASSIS.lqr.wbr_xref[8] -= fp32_constrain(CHASSIS.lqr.wbr_xref[8], -phi_ref_step, phi_ref_step);
                ChassisReference();
            }
            CalcLQR();
            if (!CHASSIS.lqr.wbr_lqr_valid)
            {
                StopStand(STAND_LQR_INVALID);
                return;
            }
            stand_balance_blend = fminf(1.0f, stand_balance_blend + 0.01f);
        }
    }
    else
    {
        stand_balance_blend = 0.0f;
        CHASSIS.lqr.wbr_lqr_valid = 0;
        memset(CHASSIS.lqr.wbr_u, 0, sizeof(CHASSIS.lqr.wbr_u));
    }

    const bool positioning_legs = chassis_stand_rise_phase == STAND_RISE_PREPOSITION;
    const bool in_lie_down_drop = CHASSIS.mode == CHASSIS_STAND_UP &&
                                  chassis_stand_rise_phase == STAND_RISE_LIE_DOWN;
    if (in_lie_down_drop)
    {
        stand_rise_load_blend = 0.0f;
    }
    else if (!positioning_legs || stand_rise_load_blend > 0.0f ||
             (fabsf(CHASSIS.fdb.leg[0].rod.Theta) <= stand_rise_preposition_load_angle_rad &&
              fabsf(CHASSIS.fdb.leg[1].rod.Theta) <= stand_rise_preposition_load_angle_rad &&
              CHASSIS.fdb.leg[0].rod.L0 <= 0.195f &&
              CHASSIS.fdb.leg[1].rod.L0 <= 0.195f))
    {
        stand_rise_load_blend = fminf(1.0f, stand_rise_load_blend + 0.002f);
    }
		////////
    const float joint_torque_limit = fminf(MAX_JOINT_TOR,
        positioning_legs ? stand_rise_preposition_torque_limit_nm : 34.0f);
    LegTorqueController(support_force, joint_torque_limit);

    CHASSIS.joint_motor[3].set.tor = fp32_constrain(CHASSIS.cmd.leg[0].joint.T[0] * J1_DIRECTION,-joint_torque_limit, joint_torque_limit);
    CHASSIS.joint_motor[2].set.tor = fp32_constrain(CHASSIS.cmd.leg[0].joint.T[1] * J0_DIRECTION,-joint_torque_limit, joint_torque_limit);
    CHASSIS.joint_motor[0].set.tor = fp32_constrain(CHASSIS.cmd.leg[1].joint.T[0] * J3_DIRECTION,-joint_torque_limit, joint_torque_limit);
    CHASSIS.joint_motor[1].set.tor = fp32_constrain(CHASSIS.cmd.leg[1].joint.T[1] * J2_DIRECTION,-joint_torque_limit, joint_torque_limit);
    CHASSIS.wheel_motor[1].set.tor = stand_balance_blend * CHASSIS.lqr.wbr_u[0] * W1_DIRECTION;
    CHASSIS.wheel_motor[0].set.tor = stand_balance_blend * CHASSIS.lqr.wbr_u[1] * W0_DIRECTION;
}

void SendJointMotorCmd(void)
{
	   if (CHASSIS.mode != CHASSIS_STAND_UP && CHASSIS.mode != CHASSIS_FREE && CHASSIS.mode != CHASSIS_selfon)
    {
//        for (uint8_t i = 0U; i < 4U; ++i)
//        {
//            CHASSIS.joint_motor[i].set.tor = 0.0f;
//        }
			const uint32_t now = osKernelGetTickCount();
      const bool damp = stand_powerless_damp_active &&(uint32_t)(now - stand_powerless_damp_start_tick) < stand_powerless_damp_ms;
        if (!damp)
        {
            stand_powerless_damp_active = false;
        }

        for (uint8_t i = 0U; i < 4U; ++i)
        {
            Motor_s *motor = &CHASSIS.joint_motor[i];
            if (damp && !motor->offline && motor->fdb.state == 1U && isfinite(motor->fdb.vel) && fabsf(motor->fdb.vel) > 0.05f)
            {
                float tor = -stand_powerless_damp_kd * motor->fdb.vel;
                motor->set.tor = fp32_constrain(tor, -stand_powerless_damp_tor_limit_nm,
                                                stand_powerless_damp_tor_limit_nm);
            }
            else
            {
                motor->set.tor = 0.0f;
            }
        }
    }
    else
    {
        stand_powerless_damp_active = false;
    }
 
    DmMitCtrlTorque(&CHASSIS.joint_motor[0]);
    DmMitCtrlTorque(&CHASSIS.joint_motor[1]);
    DmMitCtrlTorque(&CHASSIS.joint_motor[2]);
    DmMitCtrlTorque(&CHASSIS.joint_motor[3]);
}

static int16_t StandWheelCurrent(const Motor_s *motor, float current_count_limit,
                                uint8_t wheel_bit)
{
    const float derate_speed_mps = 1.2f;//0.35
    const float cutoff_speed_mps = 2.0f;//0.65
    float current = fp32_constrain(motor->set.tor / stand_wheel_torque_per_count, -current_count_limit, current_count_limit);
    float rim_speed = WHEEL_RADIUS * motor->fdb.vel / motor->reduction_ratio;

    if (!isfinite(current) || !isfinite(rim_speed))
    {
        return 0;
    }

    /* Current and speed share the motor sign. Keep braking effort at high speed. */
    if (current * rim_speed > 0.0f && fabsf(rim_speed) > derate_speed_mps)
    {
        float scale = fp32_constrain((cutoff_speed_mps - fabsf(rim_speed)) /
                                     (cutoff_speed_mps - derate_speed_mps), 0.0f, 1.0f);
        current *= scale;
        chassis_stand_wheel_speed_limited_mask |= wheel_bit;
    }

    return (int16_t)current;
}
//	把当前一拍的腿角、轮速、力矩请求、电流反馈和 LQR 分项整理成一个调试样本。
static void SampleStandBalance(StandBalanceSample_s *sample, uint32_t now, float current_limit)
{
    sample->tick = now;
    sample->blend = stand_balance_blend;
    sample->position_error_m = chassis_stand_position_error_m;
    sample->position_error_used_m = chassis_stand_position_error_used_m;
    sample->speed_mps = CHASSIS.lqr.wbr_x[1];
    sample->speed_error_used_mps = stand_speed_error_used_mps;
    sample->body_phi_rad = CHASSIS.lqr.wbr_x[8];
    sample->body_rate_rad_s = CHASSIS.lqr.wbr_x[9];
    sample->current_limit = current_limit;
    sample->force_limited_mask = chassis_stand_force_limited_mask;
    for (uint8_t i = 0U; i < 2U; ++i)
    {
        const Leg_t *leg = &CHASSIS.fdb.leg[i];
        sample->leg_theta_rad[i] = leg->rod.Theta;
        sample->leg_rate_rad_s[i] = leg->rod.dTheta;
        sample->leg_length_m[i] = leg->rod.L0;
        sample->leg_length_ref_m[i] = CHASSIS.ref.rod_L0[i];
        sample->leg_swing_cmd_nm[i] = CHASSIS.cmd.leg[i].rod.Tp;
        sample->wheel_speed_mps[i] = WHEEL_RADIUS * leg->wheel.Velocity;
        sample->wheel_request_nm[i] = CHASSIS.lqr.wbr_u[i];
        sample->current_cmd[i] = CHASSIS.wheel_motor[1U - i].set.curr;
        sample->current_feedback[i] = CHASSIS.wheel_motor[1U - i].fdb.curr;
        sample->leg_swing_feedback_nm[i] = leg->rod.Tp;
        for (uint8_t pair = 0U; pair < 5U; ++pair)
        {
            uint8_t col = 2U * pair;
            float error = pair == 0U ? sample->position_error_used_m :
                          CHASSIS.lqr.wbr_x[col] - CHASSIS.lqr.wbr_xref[col];
            float rate_error = pair == 0U ? sample->speed_error_used_mps :
                               CHASSIS.lqr.wbr_x[col + 1U] - CHASSIS.lqr.wbr_xref[col + 1U];
            sample->wheel_terms_nm[i][pair] = -CHASSIS.lqr.wbr_K[i][col] * error
                                             -CHASSIS.lqr.wbr_K[i][col + 1U] * rate_error;
        }
    }
}
//	进入 CHASSIS_FREE 后更新 recent，并锁存刚接管的 entry、第一次双轮后驱和第一次触及轮端电流上限的样本。
static void UpdateStandBalanceTrace(float current_limit)
{
    static ChassisMode_e previous_mode = CHASSIS_POWERLESS;
    volatile StandBalanceTrace_s *trace = &chassis_stand_balance_trace;
    const ChassisMode_e mode = CHASSIS.mode;
    bool entering = mode != previous_mode;
    previous_mode = mode;
    if (mode != CHASSIS_FREE)
    {
        return;
    }

    bool backward = CHASSIS.wheel_motor[1].set.curr * W1_DIRECTION <= -300.0f &&
                    CHASSIS.wheel_motor[0].set.curr * W0_DIRECTION <= -300.0f;
    float torque_limit = current_limit * stand_wheel_torque_per_count;
    uint8_t limited = 0U;
    if (fabsf(CHASSIS.wheel_motor[1].set.tor) > torque_limit)
    {
        limited |= 1U;
    }
    if (fabsf(CHASSIS.wheel_motor[0].set.tor) > torque_limit)
    {
        limited |= 2U;
    }

    uint32_t now = osKernelGetTickCount();
    bool first_backward = backward && (entering || trace->backward_valid == 0U);
    bool first_limit = limited != 0U && (entering || trace->current_limit_mask == 0U);
    StandBalanceSample_s sample;
    SampleStandBalance(&sample, now, current_limit);
    trace->recent = sample;
    if (entering)
    {
        trace->entry = sample;
        trace->mode = mode;
        trace->exit_fault = STAND_OK;
        trace->backward_valid = 0U;
        trace->current_limit_mask = 0U;
        trace->sequence++;
    }
    if (first_backward)
    {
        trace->first_backward = sample;
        trace->backward_valid = 1U;
    }
    if (first_limit)
    {
        trace->first_current_limit = sample;
        trace->current_limit_mask = limited;
    }
}

volatile uint8_t chassis_wheel_test_en = 0U;             /* 设为 1 开启轮毂单独测试（仅 STAND_OFF 生效） */
volatile float chassis_wheel_test_tor[2] = {0.27f, 0.72f};
void SendWheelMotorCmd(void)
{
    const float current_count_limit = stand_balance_blend * 16000.0f;
    int16_t right_current = 0;
    int16_t left_current = 0;

    chassis_stand_wheel_speed_limited_mask = 0U;
    if (CHASSIS.mode == CHASSIS_FREE && g_imu_debug.ready &&
        g_imu_debug.valid_attitude && CHASSIS.lqr.wbr_lqr_valid)
    {
        right_current = StandWheelCurrent(&CHASSIS.wheel_motor[0], current_count_limit, 1U << 1);
        left_current = StandWheelCurrent(&CHASSIS.wheel_motor[1], current_count_limit, 1U << 0);
    }

    CHASSIS.wheel_motor[0].set.curr = right_current;
    CHASSIS.wheel_motor[1].set.curr = left_current;
    CanCmdDjiMotor(&hfdcan2, 0x200, right_current, left_current, 0, 0);
    UpdateStandBalanceTrace(current_count_limit);
}


//////////////遥控器
/* 遥控器 ch4 变腿长参数 */
static const int16_t stand_rc_ch4_deadband = 40;       /* 拨轮死区（满量程 ±660） */
static const float   stand_rc_leg_dir      = -1.0f;    /* 方向：-1  */
static const float   stand_rc_leg_rate_mps = 0.18f;    /* 满行程变腿长速度 0.18 m/s */
static const float   stand_rc_leg_min_m    = 0.135f;   /* 遥控下限（留出距 MIN_LEG_LENGTH 的安全余量） */
static const float   stand_rc_leg_max_m    = 0.340f;   /* 遥控上限（避开 0.32m 附近气弹簧限位区） */

static float StandRcAxis(int16_t raw)
{
    const int16_t deadband = CHASSIS_RC_DEADLINE;
    if (raw >= -deadband && raw <= deadband)
    {
        return 0.0f;
    }

    const float effective = (raw > 0) ? raw - deadband : raw + deadband;
    return effective / (660.0f - deadband);
}


//模式选择
void ChassisSetMode(void)
{
    const volatile RC_ctrl_t *rc = CHASSIS.rc;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t frames = rc_rx_frames;
    const uint32_t last_ms = rc_rx_last_ms;
    const uint8_t sw1 = rc->sw1;//右
    const uint8_t sw2 = rc->sw2;
    __set_PRIMASK(primask);
//sw2左
    if (frames == 0U || (uint32_t)(HAL_GetTick() - last_ms) >= 100U)
    {
        StopStand(STAND_OK);
        return;
    }

//    if (switch_is_down(sw1) && switch_is_down(sw2))//双下
//    {
//        StopStand(STAND_OK);
//        stand_rc_start_armed = true;
//        return;
//    }


    stand_rc_drive_selected = false;
    if (switch_is_mid(sw1) && switch_is_down(sw2))//左下右中，自救
    {
        if (CHASSIS.mode == CHASSIS_POWERLESS && stand_rc_start_armed)
        {
            stand_rc_start_armed = false;
            CHASSIS.mode = CHASSIS_selfon;
        }
        else if (CHASSIS.mode != CHASSIS_selfon && !stand_selfon_handoff)
        {
            StopStand(STAND_OK);
        }
        return;
    }
		
		//双下
		const bool both_down = switch_is_down(sw1) && switch_is_down(sw2);

if (both_down && CHASSIS.mode == CHASSIS_POWERLESS)
{
    stand_rc_start_armed = true;
    return;
}
		
		
//“左上拨回左中”触发趴下
		/* 行驶态(左上右下)拨回左中右下，或右拨杆拨中档(左中右中/左上右中)：触发收腿趴下 */
    const bool rc_lie_down =both_down ||(switch_is_mid(sw1) && (switch_is_mid(sw2) || switch_is_up(sw2))) ||(stand_rc_drive_entered && switch_is_down(sw1) && switch_is_mid(sw2));

    if (rc_lie_down)
    {
        if (CHASSIS.mode == CHASSIS_FREE)
        {
            if (!stand_lie_down_active)
            {
                stand_lie_down_active = true;
                stand_lie_down_tick = osKernelGetTickCount();
            }
            stand_rc_drive_selected = false;
            stand_rc_drive_armed = false;
            return;
        }
        if (CHASSIS.mode == CHASSIS_STAND_UP && chassis_stand_rise_phase == STAND_RISE_LIE_DOWN)
        {
            return;
        }
        StopStand(STAND_OK);
        return;
    }

    /* 速降中途若拨回左上右下，取消趴下恢复平衡 */
    if (stand_lie_down_active && CHASSIS.mode == CHASSIS_FREE)
    {
        stand_lie_down_active = false;
        CHASSIS.lqr.wbr_xref[4] = 0.0f;
        CHASSIS.lqr.wbr_xref[6] = 0.0f;
        CHASSIS.lqr.wbr_xref[8] = 0.0f;
    }
		///////////////
		
		
		
		
    if (!switch_is_down(sw1) || !(switch_is_mid(sw2) || switch_is_up(sw2)) || CHASSIS.mode == CHASSIS_selfon || stand_selfon_handoff)
    {
        StopStand(STAND_OK);
        return;
    }

    stand_rc_drive_selected = switch_is_up(sw2);//右上
		///////////////
    if (CHASSIS.mode == CHASSIS_FREE && stand_rc_drive_selected)
    {
        stand_rc_drive_entered = true;
    }
		//////////////
    if (CHASSIS.mode == CHASSIS_POWERLESS)
    {
        if (switch_is_mid(sw2) && stand_rc_start_armed)
        {
            CHASSIS.mode = CHASSIS_STAND_UP;
        }
        stand_rc_start_armed = false;
    }
}

void ChassisReference(void)
{
    const float forward_dir = 1.0f;
    const float yaw_dir = -1.0f;
    const volatile RC_ctrl_t *rc = CHASSIS.rc;

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t frames = rc_rx_frames;
    const uint32_t last_ms = rc_rx_last_ms;
    const int16_t ch0 = rc->ch0;
    const int16_t ch1 = rc->ch1;
    const int16_t ch4 = rc->ch4;
    __set_PRIMASK(primask);

    const bool fresh = frames != 0U &&(uint32_t)(HAL_GetTick() - last_ms) < 100U;
    const float dt = fp32_constrain(dt_s, 0.0f, 0.005f);

    /* CH1 前后走，CH0 转向。 */
    if (CHASSIS.mode == CHASSIS_FREE && stand_balance_blend >= 1.0f)
    {
        const bool drive_valid = stand_rc_drive_selected && fresh &&
                                 ch1 >= -660 && ch1 <= 660 && ch0 >= -660 && ch0 <= 660;
        const float forward = drive_valid ? StandRcAxis(ch1) : 0.0f;
        const float turn = drive_valid ? StandRcAxis(ch0) : 0.0f;

        if (!drive_valid)
        {
            stand_rc_drive_armed = false;
        }
        else if (forward == 0.0f && turn == 0.0f)
        {
            stand_rc_drive_armed = true;
        }

        const float v_target = stand_rc_drive_armed ?forward_dir * forward * 0.90f : 0.0f;
        const float yaw_rate_target = stand_rc_drive_armed ?yaw_dir * turn * 2.00f : 0.0f;
        const float dv = 0.80f * dt;
        const float dw = 6.00f * dt;
        const State_t *state = &CHASSIS.fdb.state;
        float *ref = CHASSIS.lqr.wbr_xref;

        ref[1] += fp32_constrain(v_target - ref[1], -dv, dv);
        ref[3] += fp32_constrain(yaw_rate_target - ref[3], -dw, dw);

        if (ref[1] != 0.0f && isfinite(state->s))
        {
            const float lead = ref[0] - state->s + ref[1] * dt;
            ref[0] = state->s + fp32_constrain(lead, -0.28f, 0.28f);
        }
        if (ref[3] != 0.0f && isfinite(state->yaw))
        {
            const float lead = theta_format(ref[2] - state->yaw) + ref[3] * dt;
            ref[2] = theta_format(state->yaw + fp32_constrain(lead, -0.45f, 0.45f));
        }
    }

    /* CH4 调腿长。 */
    if (CHASSIS.mode != CHASSIS_FREE || stand_balance_blend < 1.0f || stand_selfon_handoff ||
        !fresh || ch4 < -660 || ch4 > 660)
    {
        return;
    }

    const float leg_axis = StandRcAxis(ch4);
    if (leg_axis == 0.0f)
    {
        return;
    }

    float delta = stand_rc_leg_dir * leg_axis * stand_rc_leg_rate_mps * dt;
    const float left = CHASSIS.ref.rod_L0[0];
    const float right = CHASSIS.ref.rod_L0[1];

    if (delta > 0.0f)
    {
        delta = fminf(delta, fmaxf(0.0f, stand_rc_leg_max_m - fmaxf(left, right)));
    }
    else
    {
        delta = fmaxf(delta, fminf(0.0f, stand_rc_leg_min_m - fminf(left, right)));
    }

    CHASSIS.ref.rod_L0[0] += delta;
    CHASSIS.ref.rod_L0[1] += delta;
}
////////////

void ChassisSendCmd(void) 
 {
	      SendJointMotorCmd();
        SendWheelMotorCmd();
 }

 /**
 * @brief  更新底盘电机数据
 * @param  none
 */


void UpdateMotorStatus(void)
{
    for (uint8_t i = 0; i < 4; i++) 
	  {
     GetMotorMeasure(&CHASSIS.joint_motor[i]);//获取关节电机数据
    }
    for (uint8_t i = 0; i < 2; i++) 
		{
		GetMotorMeasure(&CHASSIS.wheel_motor[i]);	//获取3508数据在  转速是rad/s
    }
}
