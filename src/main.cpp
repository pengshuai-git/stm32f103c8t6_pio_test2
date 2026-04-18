#include <Arduino.h>
#include <math.h>

#ifdef __cplusplus
extern "C" {
#endif

// --- 1. 物理参数 (可在 MCUView 实时修改) ---
volatile float M_R = 1.2f, M_L = 0.002f;   // 电阻, 电感
volatile float M_J = 0.001f, M_B = 0.0001f; // 惯量, 摩擦
volatile float M_Kt = 0.05f;               // 转矩常数

// --- 2. 控制模式与目标输入 ---
// 0: 电流环 (直接给 Iq), 1: 速度环 (RPM), 2: 位置环 (Deg)
volatile int ctrl_mode = 2; 
volatile float target_val = 0.0f; // 对应模式的目标值

// --- 3. 自动调参带宽 (控制灵敏度) ---
volatile float bw_curr = 500.0f; // 电流环带宽 (建议 500-2000)
volatile float bw_spd = 50.0f;   // 速度环带宽 (建议 20-100)
volatile float bw_pos = 15.0f;   // 位置环带宽 (建议 5-20)

// --- 4. 实时状态监控 (MCUView 观察重点) ---
volatile float cur_id = 0, cur_iq = 0;   // 实际 DQ 电流
volatile float cur_spd = 0, cur_pos = 0; // 实际转速, 位置
volatile float out_vd = 0, out_vq = 0;   // 逆 Park 变换输入电压
volatile float theta_elec = 0;           // 电角度

// --- 5. 内部计算的 PI 参数 ---
volatile float kp_q = 0, ki_q = 0;       // 电流环参数
volatile float kp_s = 0, ki_s = 0;       // 速度环参数
volatile float kp_p = 0;                 // 位置环参数 (通常只用P)
volatile float ki_p = 0.2f;               // 位置环积分，帮助消除静态误差，但要小心过大导致震荡
volatile float kd_p = 0.1f;               // / 新增：位置环微分 D 项（刹车力度），初始给小点

volatile float PI_LIMIT_CURR_vdvq = 48.0f;    // 电流环输出限幅 (电压 Vd, Vq)
volatile float PI_LIMIT_SPD_iq = 5.0f;     // 速度环输出限幅 (Iq 电流)
volatile float PI_LIMIT_POS_rpm = 5000.0f;    // 位置环输出限幅 (RPM)
volatile float MAX_POS_SPEED = 8000.0f;     // 新增：轨迹规划器最大速度 (度/秒)

#ifdef __cplusplus
}
#endif

// --- 核心升级：带有抗积分饱和机制的 PI 控制器 ---
// --- 升级版：带有积分分离的 PI 控制器 ---
struct PI_Controller {
    float err_sum;
    float last_out;
    float i_threshold; // 新增：积分分离阈值
    
    // 初始化时可以设置阈值，比如位置环传 5.0，意味着误差小于 5 度才开始积分
    void run(float err, float kp, float ki, float limit, float threshold = 9999.0f) {
        
        // 【核心修复】：积分分离逻辑
        // 只有当误差小于设定的阈值时，才允许积分累加
        if (abs(err) < threshold) {
            // 原本的抗饱和逻辑
            float expected_out = err * kp + err_sum * ki;
            if ((expected_out >= -limit && expected_out <= limit) || 
                (expected_out > limit && err < 0) || 
                (expected_out < -limit && err > 0)) {
                err_sum += err * 0.001f; 
            }
        } else {
            // 如果误差很大，清空历史包袱，防止积重难返
            err_sum = 0.0f; 
        }

        float expected_out = err * kp + err_sum * ki;
        last_out = constrain(expected_out, -limit, limit);
    }
} pi_id, pi_iq, pi_spd, pi_pos;

void update_foc_params() {
    // 极点对消自动计算
    kp_q = M_L * bw_curr;
    ki_q = M_R * bw_curr;
    kp_s = (M_J * bw_spd) / M_Kt;
    ki_s = (M_B * bw_spd) / M_Kt;
    kp_p = bw_pos/6.0f; // 位置环通常只用P，抵消 RPM 到 度/秒 的 6倍放大效应

  }

void setup() { update_foc_params(); }

void loop() {
    update_foc_params();
    
    // --- 三环嵌套计算 ---
    float iq_ref = 0, spd_ref = 0;
    // --- 必须加 static：让这两个变量在每次 loop 循环间保留记忆 ---
    static float active_target = cur_pos; 
    static float last_pos_err = 0.0f;
    if (ctrl_mode == 2) { // 位置环
        
        // 1. 轨迹规划 (让你跑得再快也不会瞬间爆炸)
        float step_max = MAX_POS_SPEED * 0.001f; 
        if (target_val > active_target + step_max) {
            active_target += step_max; 
        } else if (target_val < active_target - step_max) {
            active_target -= step_max; 
        } else {
            active_target = target_val; 
        }
        // 2. 当前误差计算（核心：必须用 active_target 减去当前位置！）
        float current_err = active_target - cur_pos;

        // 3. 计算 D 项 (微分/刹车)
        float d_term = (current_err - last_pos_err) / 0.001f;
        last_pos_err = current_err; // 存入档案，明天再用
        // 4. PI 控制器照常运行（注意：这里传入的是 current_err）
        pi_pos.run(current_err, kp_p, ki_p, PI_LIMIT_POS_rpm, 5.0f); // 误差大于5度不积分
        // 5. 将 PI 的输出 与 D (刹车) 结合！
        spd_ref = pi_pos.last_out + d_term * kd_p; 
        
        spd_ref = constrain(spd_ref, -PI_LIMIT_POS_rpm, PI_LIMIT_POS_rpm);
    } else { 
        spd_ref = target_val;
        active_target = cur_pos; 
        last_pos_err = 0.0f; // 退出模式时清零
    
    
    }

    if (ctrl_mode >= 1) { // 速度环
        pi_spd.run(spd_ref - cur_spd, kp_s, ki_s, PI_LIMIT_SPD_iq); // 输出为电流 Iq
        iq_ref = pi_spd.last_out;
    } else { iq_ref = target_val; }

    // 电流环 (核心)
    pi_id.run(0 - cur_id, kp_q, ki_q, PI_LIMIT_CURR_vdvq); // D 轴电流目标为 0
    pi_iq.run(iq_ref - cur_iq, kp_q, ki_q, PI_LIMIT_CURR_vdvq); // Q 轴电流目标为 iq_ref
    out_vd = pi_id.last_out;
    out_vq = pi_iq.last_out;

    // --- 虚拟电机物理仿真 (V -> I -> T -> Spd -> Pos) ---
    // 1. 电流仿真 (L di/dt = V - iR - e)
    float back_emf = cur_spd * 0.1047f * M_Kt; 
    cur_id += (out_vd - cur_id * M_R) / M_L * 0.001f;
    cur_iq += (out_vq - cur_iq * M_R - back_emf) / M_L * 0.001f;

    // 2. 机械仿真 (J dw/dt = T - Bw - Load)
    float torque = cur_iq * M_Kt;
    float acc = (torque - cur_spd * M_B) / M_J;
    cur_spd += acc * 0.001f;
    cur_pos += cur_spd * 6.0f * 0.001f; // 简易 RPM 到度转换

    // 3. 电角度更新
    theta_elec += (cur_spd / 60.0f) * 2.0f * PI * 0.001f * 4.0f; // 假设4对极
    if (theta_elec > 2*PI) theta_elec -= 2*PI;

    delay(1); // 1ms 控制周期
}