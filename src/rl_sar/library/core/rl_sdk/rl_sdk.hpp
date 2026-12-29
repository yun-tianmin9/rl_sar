/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file rl_sdk.hpp
 * @brief RL 框架的基类：定义了整个项目共享的数据结构与核心接口。
 *
 * ---------------------------------------------------------------------------
 * 这个文件在项目里的地位：
 * ---------------------------------------------------------------------------
 * 它是"仿真(rl_sim)"和"真机(rl_real)"共同继承的基类，是整个框架的心脏。
 * 里面主要包含三类内容：
 *
 *   1. 数据结构（供数据在各个环节间流转）：
 *        - RobotState<T>    ：机器人的"状态"（我们读到的：IMU + 各关节）
 *        - RobotCommand<T>  ：机器人的"指令"（我们要写的：目标位置/速度/力矩/刚度/阻尼）
 *        - Observations<T>  ：策略网络的"观测"（喂给神经网络的输入）
 *        - Control          ：用户的"控制输入"（键盘/手柄 + 速度指令）
 *        - YamlParams       ：从 yaml 配置文件读取的参数
 *
 *   2. RL 基类：封装了 RL 控制的所有公共逻辑（读状态、状态机、观测组装、
 *      神经网络推理、输出换算、安全保护等）。仿真和真机都继承它。
 *
 *   3. RLFSMState：状态机(FSM)状态的中间基类，给"机器人状态"添加 RL 相关成员。
 *
 * 学习时建议先读数据结构（了解"什么数据长什么样"），再读 RL 类的成员/方法
 * （了解"数据如何流转"）。
 * ---------------------------------------------------------------------------
 */

#ifndef RL_SDK_HPP
#define RL_SDK_HPP

#include <iostream>
#include <string>
#include <exception>
#include <unistd.h>
#include <algorithm>
#include <tbb/concurrent_queue.h>  // 英特尔 TBB 的线程安全并发队列（线程间传数据用）
#include <vector>
#include <memory>
#include <fstream>
#include <mutex>

#include <yaml-cpp/yaml.h>  // yaml 解析库（读配置文件）
#include "fsm.hpp"              // FSM 有限状态机核心
#include "observation_buffer.hpp" // 观测历史缓冲区
#include "vector_math.hpp"      // 向量/四元数等数学工具
#include "inference_runtime.hpp"// 神经网络推理运行时
#include "logger.hpp"           // 日志输出
#include "motion_loader.hpp"    // 动作重定向加载器（mimic/dance 任务用）

/**
 * @brief 机器人控制指令结构体（我们要"写"给机器人的数据）。
 *
 * 每个电机（关节）一条指令，包含 6 个字段，对应宇树/仿真的电机控制接口：
 *   - mode : 电机工作模式（如 0x01 = 伺服模式）
 *   - q    : 目标位置
 *   - dq   : 目标速度
 *   - tau  : 前馈力矩
 *   - kp   : 位置刚度（PD 控制器的 P 项）
 *   - kd   : 速度阻尼（PD 控制器的 D 项）
 *
 * @tparam T 数值类型，通常为 float。
 */
template <typename T>
struct RobotCommand
{
    // 电机指令子结构：所有字段按关节维度排成数组
    struct MotorCommand
    {
        std::vector<int> mode;   // 每个关节的电机模式
        std::vector<T> q;        // 每个关节的目标位置
        std::vector<T> dq;       // 每个关节的目标速度
        std::vector<T> tau;      // 每个关节的前馈力矩
        std::vector<T> kp;       // 每个关节的位置刚度
        std::vector<T> kd;       // 每个关节的速度阻尼

        // 按关节数量分配各数组大小（初始值全 0）
        void resize(size_t num_joints)
        {
            mode.resize(num_joints, 0);
            q.resize(num_joints, 0.0f);
            dq.resize(num_joints, 0.0f);
            tau.resize(num_joints, 0.0f);
            kp.resize(num_joints, 0.0f);
            kd.resize(num_joints, 0.0f);
        }
    } motor_command;
};

/**
 * @brief 机器人状态结构体（我们从机器人"读"到的数据）。
 *
 * 包含两类信息：
 *   - imu         ：机身的姿态与运动（四元数、角速度、加速度）
 *   - motor_state ：各关节的状态（位置、速度、加速度、估算力矩、电流）
 *
 * @tparam T 数值类型，通常为 float。
 */
template <typename T>
struct RobotState
{
    // IMU（惯性测量单元）子结构
    struct IMU
    {
        std::vector<T> quaternion = {1.0f, 0.0f, 0.0f, 0.0f}; // 姿态四元数，顺序 w, x, y, z
        std::vector<T> gyroscope = {0.0f, 0.0f, 0.0f};        // 角速度（陀螺仪，3 轴）
        std::vector<T> accelerometer = {0.0f, 0.0f, 0.0f};    // 线加速度（加速度计，3 轴）
    } imu;

    // 电机（关节）状态子结构
    struct MotorState
    {
        std::vector<T> q;       // 各关节位置
        std::vector<T> dq;      // 各关节速度
        std::vector<T> ddq;     // 各关节加速度
        std::vector<T> tau_est; // 各关节估算力矩
        std::vector<T> cur;     // 各关节电流

        // 按关节数量分配各数组大小（初始值全 0）
        void resize(size_t num_joints)
        {
            q.resize(num_joints, 0.0f);
            dq.resize(num_joints, 0.0f);
            ddq.resize(num_joints, 0.0f);
            tau_est.resize(num_joints, 0.0f);
            cur.resize(num_joints, 0.0f);
        }
    } motor_state;
};

/**
 * @brief 输入命名空间：定义键盘和手柄（游戏手柄）的按键枚举。
 *
 * 仿真里用键盘，真机里用手柄。两套枚举对应同样的逻辑功能，
 * 例如 Keyboard::Num0 和 Gamepad::A 都表示"起身"。
 */
namespace Input
{
    // 键盘按键（仿真调试常用）。推荐绑定：
    //   Num0-起身  Num9-趴下  N-切换导航模式
    //   R-仿真重置  Enter-仿真切换
    //   M-电机使能  K-电机失能  P-电机被动
    //   Num1-基础运动  Num2~Num8-技能(7种)
    //   WS-前后  AD-左右  QE-转向  Space-清零
    enum class Keyboard
    {
        None = 0,
        A, B, C, D, E, F, G, H, I, J, K, L, M,
        N, O, P, Q, R, S, T, U, V, W, X, Y, Z,
        Num0, Num1, Num2, Num3, Num4, Num5, Num6, Num7, Num8, Num9,
        Space, Enter, Escape,
        Up, Down, Left, Right
    };

    // 手柄按键（真机常用）。推荐绑定：
    //   A-起身  B-趴下  X-切换导航模式  Y-无
    //   RB_Y-仿真重置  RB_X-仿真切换
    //   LB_A-电机使能  LB_B-电机失能  LB_X-电机被动
    //   RB_DPadUp-基础运动  RB_DPad其他/LB_DPad其他-技能(7种)
    //   左摇杆Y-前后  左摇杆X-左右  右摇杆X-转向
    // 带前缀的组合键（如 LB_A）表示"按住 LB 再按 A"。
    enum class Gamepad
    {
        None = 0,
        A, B, X, Y, LB, RB, LStick, RStick, DPadUp, DPadDown, DPadLeft, DPadRight,
        LB_A, LB_B, LB_X, LB_Y, LB_LStick, LB_RStick, LB_DPadUp, LB_DPadDown, LB_DPadLeft, LB_DPadRight,
        RB_A, RB_B, RB_X, RB_Y, RB_LStick, RB_RStick, RB_DPadUp, RB_DPadDown, RB_DPadLeft, RB_DPadRight,
        LB_RB
    };
}

/**
 * @brief 控制输入结构体：记录用户当前/上一次的按键和速度指令。
 *
 * - current_* / last_* ：当前帧与上一帧的按键，用于检测"按键状态变化"（边缘触发）。
 * - x/y/yaw            ：三个速度指令（前后、左右、转向角速度）。
 * - navigation_mode    ：导航模式开关（开启后用 ROS 的 /cmd_vel 代替手柄速度）。
 */
struct Control
{
    Input::Keyboard current_keyboard = Input::Keyboard::None, last_keyboard = Input::Keyboard::None;
    Input::Gamepad current_gamepad = Input::Gamepad::None, last_gamepad = Input::Gamepad::None;

    float x = 0.0f;    // 前后速度指令
    float y = 0.0f;    // 左右速度指令
    float yaw = 0.0f;  // 转向角速度指令
    bool navigation_mode = false;  // 是否处于导航模式

    // 设置键盘按键：若与当前不同，则先把当前值存入 last（记录上一帧）
    void SetKeyboard(Input::Keyboard keyboad)
    {
        if (current_keyboard != keyboad)
        {
            last_keyboard = current_keyboard;
            current_keyboard = keyboad;
        }
    }

    // 设置手柄按键：逻辑同上
    void SetGamepad(Input::Gamepad gamepad)
    {
        if (current_gamepad != gamepad)
        {
            last_gamepad = current_gamepad;
            current_gamepad = gamepad;
        }
    }

    // 清空本次输入：键盘回退到上一帧值，手柄清空（每个控制周期结束时调用）
    void ClearInput()
    {
        current_keyboard = last_keyboard;
        current_gamepad = Input::Gamepad::None;
    }
};

/**
 * @brief yaml 配置参数封装：提供类型安全的配置读取接口。
 */
struct YamlParams
{
    YAML::Node config_node;  // 存放从 yaml 读出的配置节点

    // 按键名读取配置值，若不存在则返回默认值
    // 警告：对 vector/容器类型，务必先存到变量再使用迭代器/引用：
    //   ✓ auto vec = params.Get<std::vector<int>>("key"); vec.begin()
    //   ✗ params.Get<std::vector<int>>("key").begin()  // 悬垂引用！
    template<typename T>
    T Get(const std::string& key, const T& default_value = T()) const
    {
        if (config_node[key])
        {
            return config_node[key].as<T>();
        }
        return default_value;
    }

    // 判断某键是否存在
    bool Has(const std::string& key) const
    {
        return config_node[key].IsDefined();
    }
};

/**
 * @brief 观测结构体：存放策略网络需要的各类输入数据。
 *
 * 这些字段是"原始"观测，喂给网络前会经过缩放/裁剪（见 ComputeObservation）。
 *   - lin_vel     : 机身线速度（世界系）
 *   - ang_vel     : 机身角速度
 *   - gravity_vec : 重力方向向量（用于估计机身姿态）
 *   - commands    : 速度指令（x/y/yaw）
 *   - base_quat   : 机身姿态四元数
 *   - dof_pos     : 各关节位置
 *   - dof_vel     : 各关节速度
 *   - actions     : 上一帧的动作（某些策略需要"历史动作"作为输入）
 */
template <typename T>
struct Observations
{
    std::vector<T> lin_vel;      // 机身线速度
    std::vector<T> ang_vel;      // 机身角速度
    std::vector<T> gravity_vec;  // 重力方向
    std::vector<T> commands;     // 速度指令
    std::vector<T> base_quat;    // 机身姿态四元数
    std::vector<T> dof_pos;      // 各关节位置
    std::vector<T> dof_vel;      // 各关节速度
    std::vector<T> actions;      // 动作（上一帧输出）
};

/**
 * @brief RL 基类：整个 RL 控制框架的核心。
 *
 * 仿真（rl_sim）和真机（rl_real）都继承它，共享以下公共逻辑：
 *   - 数据：状态/指令/观测/输入/配置参数
 *   - 流程：观测组装、神经网络推理、输出换算、状态机调度、安全保护
 *
 * 继承者只需实现三个纯虚函数：
 *   - Forward()    ：跑一次神经网络前向推理
 *   - GetState()   ：从（仿真或真实）机器人读状态
 *   - SetCommand() ：把指令写到（仿真或真实）机器人
 */
class RL
{
public:
    RL() {};
    ~RL() {};

    // ---- 核心数据 ----
    YamlParams params;              // yaml 配置参数
    Observations<float> obs;        // 观测数据
    std::vector<int> obs_dims;      // 观测各部分的维度（用于历史缓冲区）

    RobotState<float> robot_state;      // 当前机器人状态
    RobotCommand<float> robot_command;  // 当前机器人指令

    // 三个线程安全的并发队列：RL 推理线程"生产"目标，控制线程"消费"
    tbb::concurrent_queue<std::vector<float>> output_dof_pos_queue; // 关节目标位置队列
    tbb::concurrent_queue<std::vector<float>> output_dof_vel_queue; // 关节目标速度队列
    tbb::concurrent_queue<std::vector<float>> output_dof_tau_queue; // 关节目标力矩队列

    // ---- 状态机相关 ----
    FSM fsm;                        // 有限状态机（被动/起身/趴下/运动）
    RobotState<float> start_state;  // 动作开始时的状态（用于插值起点）
    RobotState<float> now_state;    // 当前状态（用于插值）
    bool rl_init_done = false;      // RL 策略是否已初始化完成

    // ---- 初始化 ----
    void InitObservations();   // 初始化观测数据（设默认值）
    void InitOutputs();        // 初始化输出变量
    void InitControl();        // 初始化输入控制（速度清零）
    void InitRL(std::string robot_config_path);  // 完整初始化：读配置、加载模型
    void InitJointNum(size_t num_joints);        // 按关节数分配各缓冲区

    // ---- RL 相关函数 ----
    virtual std::vector<float> Forward() = 0;   // 纯虚：神经网络前向推理
    std::vector<float> ComputeObservation();    // 组装+缩放+裁剪观测向量
    virtual void GetState(RobotState<float> *state) = 0;   // 纯虚：读状态
    virtual void SetCommand(const RobotCommand<float> *command) = 0; // 纯虚：写指令
    void StateController(const RobotState<float> *state, RobotCommand<float> *command); // 状态机调度 + 键盘速度增减
    void ComputeOutput(const std::vector<float> &actions, std::vector<float> &output_dof_pos, std::vector<float> &output_dof_vel, std::vector<float> &output_dof_tau); // 动作 -> 关节目标

    // ---- yaml 参数 ----
    void ReadYaml(const std::string& file_path, const std::string& file_name); // 读 yaml 配置

    // ---- CSV 日志 ----
    std::string csv_filename;   // CSV 日志文件路径
    void CSVInit(std::string robot_name);  // 初始化 CSV（写表头）
    void CSVLogger(const std::vector<float> &torque, const std::vector<float> &tau_est, const std::vector<float> &joint_pos, const std::vector<float> &joint_pos_target, const std::vector<float> &joint_vel); // 追加一行日志

    // ---- 控制输入 ----
    Control control;          // 用户控制输入
    void KeyboardInterface(); // 键盘输入线程（非阻塞读键盘）

    // ---- 历史观测缓冲区 ----
    ObservationBuffer history_obs_buf; // 历史观测缓冲（存多帧观测）
    std::vector<float> history_obs;    // 拼好的历史观测向量

    // ---- 其它 ----
    int motiontime = 0;                       // 控制周期计数（相当于"时间步"）
    std::string robot_name, config_name;      // 机器人名、配置名
    bool simulation_running = true;           // 仿真是否在运行
    std::string ang_vel_axis = "body";        // 角速度观测参考系："world"(世界系) 或 "body"(机身系)
    unsigned long long episode_length_buf = 0; // episode 长度计数
    float motion_length = 0.0;                // 动作总时长（mimic/dance 用）
    int InverseJointMapping(int idx) const;   // 反查关节映射（物理索引 -> 策略索引）

    // 动作重定向（mimic/dance 任务用）
    std::unique_ptr<MotionLoader> motion_loader;

    // ---- 安全保护 ----
    void TorqueProtect(const std::vector<float> &origin_output_dof_tau); // 力矩超限保护
    void AttitudeProtect(const std::vector<float> &quaternion, float pitch_threshold, float roll_threshold); // 姿态倾斜保护

    // ---- RL 模型与输出 ----
    std::unique_ptr<InferenceRuntime::Model> model; // 神经网络模型（Torch/ONNX）
    std::vector<float> output_dof_tau;  // 输出：关节目标力矩
    std::vector<float> output_dof_pos;  // 输出：关节目标位置
    std::vector<float> output_dof_vel;  // 输出：关节目标速度

    // ---- 线程安全 ----
    std::mutex model_mutex;  // 保护模型的互斥锁（防止推理与重载冲突）
};

/**
 * @brief RL 状态机的状态中间基类：继承 FSMState，并添加 RL 相关成员。
 *
 * 为什么需要这一层？
 *   FSMState 是纯抽象的"状态"接口（Enter/Run/Exit/CheckChange），与 RL 无关；
 *   而所有 RL 机器人的状态都需要访问 RL 对象、读写状态/指令、做插值、执行 RL 控制。
 *   这些公共需求都放在这里，具体状态（如 RLFSMStateGetUp）继承它即可。
 */
class RLFSMState : public FSMState
{
public:
    RLFSMState(RL& rl, const std::string& name)
        : FSMState(name), rl(rl), fsm_state(nullptr), fsm_command(nullptr) {}

    RL& rl;                               // 指向 RL 对象的引用（拿到控制输入、参数等）
    const RobotState<float> *fsm_state;   // 指向当前状态数据的指针
    RobotCommand<float> *fsm_command;     // 指向要输出的指令的指针

    /**
     * @brief 关节位置插值：从 start_pos 平滑过渡到 target_pos，历时 duration_seconds。
     * @param percent       [输入/输出] 插值进度(0~1)，每次调用会累加
     * @param start_pos     起始位置
     * @param target_pos    目标位置
     * @param duration_seconds 过渡时长（秒）
     * @param description   进度条显示的文字（为空则不显示）
     * @param use_fixed_gains 是否使用固定增益(固定kp/kd)而非 RL 增益
     * @return true 表示还没插值完（仍需继续），false 表示已完成
     */
    bool Interpolate(
        float& percent,
        const std::vector<float>& start_pos,
        const std::vector<float>& target_pos,
        float duration_seconds,
        const std::string& description = "",
        bool use_fixed_gains = true
    );

    /**
     * @brief RL 控制：从输出队列取出 RL 推理结果，写入指令（q/dq/kp/kd）。
     * 用 PD 位置控制的方式执行策略输出的目标位置/速度。
     */
    void RLControl();
};

#endif // RL_SDK_HPP
