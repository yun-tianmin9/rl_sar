/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file rl_sdk.cpp
 * @brief RL 基类的实现：整个 RL 控制框架的核心算法。
 *
 * 本文件实现了仿真和真机共享的公共逻辑，按功能可分成几组：
 *   1. 主流程：StateController()（状态机调度 + 输入处理）
 *   2. 观测：ComputeObservation() / InitObservations()
 *   3. 推理与输出：ComputeOutput()（动作 -> 关节目标/PD力矩）
 *   4. 初始化：InitRL() / InitOutputs() / InitControl() / InitJointNum()
 *   5. 安全保护：TorqueProtect() / AttitudeProtect()
 *   6. 输入：KeyboardInterface()（非阻塞读键盘）
 *   7. 配置与日志：ReadYaml() / CSVInit() / CSVLogger()
 *   8. 状态机状态：Interpolate() / RLControl()
 *
 * 学习建议：先看 StateController() 和 RLControl()（控制主链路），
 *          再看 ComputeObservation() + ComputeOutput()（观测与动作换算），
 *          其余按需查阅。
 */

#include "rl_sdk.hpp"

/**
 * @brief 状态控制器：每个控制周期被调用一次，负责状态机调度和输入处理。
 *
 * 流程：
 *   1. 把 state/command 指针注入到每个 FSM 状态里（让状态能读写数据）；
 *   2. 运行状态机 fsm.Run()（触发当前状态的 Run()，可能切换状态）；
 *   3. motiontime 计数 +1；
 *   4. 处理键盘的连续按键（WASD 调速度、QE 调转向、Space 清零、N 切导航模式）。
 */
void RL::StateController(const RobotState<float>* state, RobotCommand<float>* command)
{
    // 辅助 lambda：若某个状态是 RLFSMState 类型，就把 state/command 指针塞进去
    auto updateState = [&](std::shared_ptr<FSMState> statePtr)
    {
        if (auto rl_fsm_state = std::dynamic_pointer_cast<RLFSMState>(statePtr))
        {
            rl_fsm_state->fsm_state = state;
            rl_fsm_state->fsm_command = command;
        }
    };
    // 遍历所有已注册的 FSM 状态，注入数据指针
    for (auto& pair : fsm.states_)
    {
        updateState(pair.second);
    }

    // 运行状态机：执行当前状态的 Run()，并按 CheckChange() 结果决定是否切换状态
    fsm.Run();

    // 控制周期计数 +1（相当于时间步）
    this->motiontime++;

    // ---- 键盘连续按键处理：调节速度指令（每次按键让速度增减 0.1）----
    if (this->control.current_keyboard == Input::Keyboard::W)
    {
        this->control.x += 0.1f;   // W：前进速度 +
    }
    if (this->control.current_keyboard == Input::Keyboard::S)
    {
        this->control.x -= 0.1f;   // S：前进速度 -
    }
    if (this->control.current_keyboard == Input::Keyboard::A)
    {
        this->control.y += 0.1f;   // A：左右速度 +
    }
    if (this->control.current_keyboard == Input::Keyboard::D)
    {
        this->control.y -= 0.1f;   // D：左右速度 -
    }
    if (this->control.current_keyboard == Input::Keyboard::Q)
    {
        this->control.yaw += 0.1f; // Q：转向 +
    }
    if (this->control.current_keyboard == Input::Keyboard::E)
    {
        this->control.yaw -= 0.1f; // E：转向 -
    }
    if (this->control.current_keyboard == Input::Keyboard::Space)
    {
        // 空格：清零所有速度指令（急停）
        this->control.x = 0.0f;
        this->control.y = 0.0f;
        this->control.yaw = 0.0f;
    }
    if (this->control.current_keyboard == Input::Keyboard::N || this->control.current_gamepad == Input::Gamepad::X)
    {
        // N 键（键盘）/ X 键（手柄）：切换导航模式开关
        this->control.navigation_mode = !this->control.navigation_mode;
        std::cout << std::endl << LOGGER::INFO << "Navigation mode: " << (this->control.navigation_mode ? "ON" : "OFF") << std::endl;
    }
}

/**
 * @brief 组装观测向量：按 yaml 配置的 observations 列表，把各类观测拼接成一维向量。
 *
 * 流程：遍历配置里的 observations 列表（如 ["ang_vel","commands","dof_pos","dof_vel"]），
 *      对每一种观测做相应处理（缩放/坐标变换/减默认值等），依次 push 到 obs_list，
 *      最后把所有分量首尾相接成一个一维向量，再整体裁剪到 [-clip_obs, clip_obs]。
 *
 * @return 裁剪后的一维观测向量（直接作为神经网络的输入）
 */
std::vector<float> RL::ComputeObservation()
{
    std::vector<std::vector<float>> obs_list;  // 存放各观测分量

    // 遍历配置里声明的观测项
    for (const std::string &observation : this->params.Get<std::vector<std::string>>("observations"))
    {
        // ============= 基础观测 =============
        if (observation == "lin_vel")
        {
            // 机身线速度 × 缩放系数
            obs_list.push_back(this->obs.lin_vel * this->params.Get<float>("lin_vel_scale"));
        }
        else if (observation == "ang_vel")
        {
            // 角速度：注意参考系问题（ROS1 Gazebo 是世界系，ROS2/MuJoCo/真机是机身系）
            if (this->ang_vel_axis == "body")
            {
                // 机身系：直接缩放
                obs_list.push_back(this->obs.ang_vel * this->params.Get<float>("ang_vel_scale"));
            }
            else if (this->ang_vel_axis == "world")
            {
                // 世界系：先用四元数把角速度旋转回机身系，再缩放
                obs_list.push_back(QuatRotateInverse(this->obs.base_quat, this->obs.ang_vel) * this->params.Get<float>("ang_vel_scale"));
            }
        }
        else if (observation == "gravity_vec")
        {
            // 重力方向：把世界系重力向量旋转到机身系，得到"重力在机身下的方向"（隐含姿态信息）
            obs_list.push_back(QuatRotateInverse(this->obs.base_quat, this->obs.gravity_vec));
        }
        else if (observation == "commands")
        {
            // 速度指令 × 缩放系数
            obs_list.push_back(this->obs.commands * this->params.Get<std::vector<float>>("commands_scale"));
        }
        else if (observation == "dof_pos")
        {
            // 关节位置：先减去默认位置得到"相对位置"，轮子关节置零，再缩放
            std::vector<float> dof_pos_rel = this->obs.dof_pos - this->params.Get<std::vector<float>>("default_dof_pos");
            for (int i : this->params.Get<std::vector<int>>("wheel_indices"))
            {
                dof_pos_rel[i] = 0.0f;  // 轮子关节不做位置控制，相对位置置零
            }
            obs_list.push_back(dof_pos_rel * this->params.Get<float>("dof_pos_scale"));
        }
        else if (observation == "dof_vel")
        {
            // 关节速度 × 缩放系数
            obs_list.push_back(this->obs.dof_vel * this->params.Get<float>("dof_vel_scale"));
        }
        else if (observation == "actions")
        {
            // 上一帧的动作（用于某些策略的"历史动作"输入）
            obs_list.push_back(this->obs.actions);
        }
        // ============= 其它观测（高级任务用）=============
        else if (observation == "whole_body_tracking/motion_command")
        {
            // 全身跟踪：把动作重定向的目标关节位置/速度作为观测
            std::vector<float> motion_cmd;
            if (this->motion_loader)
            {
                auto joint_pos_sdk = this->motion_loader->GetJointPos();
                auto joint_vel_sdk = this->motion_loader->GetJointVel();
                auto joint_mapping = this->params.Get<std::vector<int>>("joint_mapping");
                std::vector<float> joint_pos_training(joint_mapping.size());
                std::vector<float> joint_vel_training(joint_mapping.size());
                for (size_t i = 0; i < joint_mapping.size(); ++i)
                {
                    // 按 joint_mapping 重排到策略顺序
                    joint_pos_training[i] = joint_pos_sdk[joint_mapping[i]];
                    joint_vel_training[i] = joint_vel_sdk[joint_mapping[i]];
                }
                motion_cmd.insert(motion_cmd.end(), joint_pos_training.begin(), joint_pos_training.end());
                motion_cmd.insert(motion_cmd.end(), joint_vel_training.begin(), joint_vel_training.end());
            }
            else
            {
                motion_cmd.resize(this->params.Get<int>("num_of_dofs") * 2, 0.0f);  // 无动作则填零
            }
            obs_list.push_back(motion_cmd);
        }
        else if (observation == "whole_body_tracking/motion_anchor_ori_b")
        {
            // 全身跟踪：参考躯干的朝向（前两列旋转矩阵）
            std::vector<float> anchor_ori(6, 0.0f);
            if (this->motion_loader)
            {
                auto waist_sdk_indices = this->params.Get<std::vector<int>>("waist_joint_indices");
                std::vector<float> waist_angles = {
                    this->obs.dof_pos[InverseJointMapping(waist_sdk_indices[0])],
                    this->obs.dof_pos[InverseJointMapping(waist_sdk_indices[1])],
                    this->obs.dof_pos[InverseJointMapping(waist_sdk_indices[2])]
                };
                std::vector<float> robot_torso_quat_w = MotionLoader::ComputeTorsoQuat(this->obs.base_quat, waist_angles);
                std::vector<float> ref_torso_quat_w = this->motion_loader->GetAnchorQuat();
                std::vector<float> init_quat = this->motion_loader->GetInitQuat();
                std::vector<float> motion_anchor_quat_w = QuaternionMultiply(init_quat, ref_torso_quat_w);
                std::vector<float> robot_quat_inv = QuaternionConjugate(robot_torso_quat_w);
                std::vector<float> relative_quat = QuaternionMultiply(robot_quat_inv, motion_anchor_quat_w);
                std::vector<float> rot_matrix = QuaternionToRotationMatrix(relative_quat);
                anchor_ori = MatrixFirstTwoColumns(rot_matrix);
            }
            obs_list.push_back(anchor_ori);
        }
        else if (observation == "RoboMimic_Deploy/phase")
        {
            // RoboMimic：相位观测（当前时间占动作总时长的比例）
            float motion_time = this->episode_length_buf * this->params.Get<float>("dt") * this->params.Get<int>("decimation");
            float count = motion_time;
            float phase = count / this->motion_length;
            std::vector<float> phase_vec = {phase};
            obs_list.push_back(phase_vec);
        }
    }

    // 记录各观测分量的维度（供历史缓冲区使用）
    this->obs_dims.clear();
    for (const auto& obs : obs_list)
    {
       this->obs_dims.push_back(obs.size());
    }

    // 把所有观测分量首尾拼接成一个一维向量
    std::vector<float> obs;
    for (const auto& obs_vec : obs_list)
    {
        obs.insert(obs.end(), obs_vec.begin(), obs_vec.end());
    }
    // 整体裁剪到 [-clip_obs, clip_obs]，防止数值过大
    std::vector<float> clamped_obs = clamp(obs, -this->params.Get<float>("clip_obs"), this->params.Get<float>("clip_obs"));
    return clamped_obs;
}

/**
 * @brief 初始化观测数据：给各观测字段设置默认值。
 */
void RL::InitObservations()
{
    this->obs.lin_vel = {0.0f, 0.0f, 0.0f};
    this->obs.ang_vel = {0.0f, 0.0f, 0.0f};
    this->obs.gravity_vec = {0.0f, 0.0f, -1.0f};  // 默认重力朝 -z（世界系）
    this->obs.commands = this->params.Get<std::vector<float>>("default_commands");
    this->obs.base_quat = {0.0f, 0.0f, 0.0f, 1.0f};  // 单位四元数（无旋转）
    this->obs.dof_pos = this->params.Get<std::vector<float>>("default_dof_pos");
    this->obs.dof_vel.clear();
    this->obs.dof_vel.resize(this->params.Get<int>("num_of_dofs"), 0.0f);
    this->obs.actions.clear();
    this->obs.actions.resize(this->params.Get<int>("num_of_dofs"), 0.0f);
    this->ComputeObservation();  // 预计算一次，填好 obs_dims
}

/**
 * @brief 初始化输出变量：把输出关节目标设为默认位置、力矩/速度清零。
 */
void RL::InitOutputs()
{
    int num_of_dofs = this->params.Get<int>("num_of_dofs");
    this->output_dof_tau.clear();
    this->output_dof_tau.resize(num_of_dofs, 0.0f);
    this->output_dof_pos = this->params.Get<std::vector<float>>("default_dof_pos");  // 位置从默认位姿开始
    this->output_dof_vel.clear();
    this->output_dof_vel.resize(num_of_dofs, 0.0f);
}

/**
 * @brief 初始化控制输入：速度指令清零。
 */
void RL::InitControl()
{
    this->control.x = 0.0f;
    this->control.y = 0.0f;
    this->control.yaw = 0.0f;
}

/**
 * @brief 按关节数量分配状态/指令缓冲区大小。
 */
void RL::InitJointNum(size_t num_joints)
{
    this->robot_state.motor_state.resize(num_joints);
    this->start_state.motor_state.resize(num_joints);
    this->now_state.motor_state.resize(num_joints);
    this->robot_command.motor_command.resize(num_joints);
}

/**
 * @brief 完整的 RL 初始化：读配置、初始化数据、加载神经网络模型。
 *
 * 在进入"RL 运动"状态时被调用一次。加载模型前先加锁，防止与推理线程冲突。
 * @param robot_config_path 配置路径，如 "go2/himloco"
 */
void RL::InitRL(std::string robot_config_path)
{
    // 加锁：加载模型期间禁止推理线程访问模型
    std::lock_guard<std::mutex> lock(this->model_mutex);

    this->ReadYaml(robot_config_path, "config.yaml");  // 读策略配置

    // 先按配置里的关节数分配缓冲区
    this->InitJointNum(this->params.Get<int>("num_of_dofs"));

    // 初始化观测、输出、控制
    this->InitObservations();
    this->InitOutputs();
    this->InitControl();

    // 初始化观测历史缓冲区（若配置了 observations_history）
    const auto& observations_history = this->params.Get<std::vector<int>>("observations_history");  // 先存变量，避免悬垂引用
    if (!observations_history.empty())
    {
        int history_length = *std::max_element(observations_history.begin(), observations_history.end()) + 1;
        this->history_obs_buf = ObservationBuffer(1, this->obs_dims, history_length, this->params.Get<std::string>("observations_history_priority"));
    }

    // 加载模型：路径 = POLICY_DIR + 机器人/策略目录 + 模型文件名
    std::string model_path = std::string(POLICY_DIR) + "/" + robot_config_path + "/" + this->params.Get<std::string>("model_name");
    this->model = InferenceRuntime::ModelFactory::load_model(model_path);
    if (!this->model)
    {
        throw std::runtime_error("Failed to load model from: " + model_path);
    }
}

/**
 * @brief 把神经网络输出的动作换算成各关节的控制目标（位置/速度/力矩）。
 *
 * 核心公式（PD 力矩控制）：
 *   力矩 = rl_kp × (目标位置 - 当前位置) - rl_kd × 当前速度
 *
 * 步骤：
 *   1. 动作 × action_scale 得到缩放后的动作；
 *   2. 轮子关节：动作当作"速度"，腿关节：动作当作"位置偏移"；
 *   3. 目标位置 = 缩放动作 + 默认位置；
 *   4. 目标力矩 = kp·(目标位置-当前位置) - kd·当前速度，并裁剪到力矩限制内。
 */
void RL::ComputeOutput(const std::vector<float> &actions, std::vector<float> &output_dof_pos, std::vector<float> &output_dof_vel, std::vector<float> &output_dof_tau)
{
    // 动作缩放
    std::vector<float> actions_scaled = actions * this->params.Get<std::vector<float>>("action_scale");
    std::vector<float> pos_actions_scaled = actions_scaled;
    std::vector<float> vel_actions_scaled(actions.size(), 0.0f);
    // 轮子关节：动作解释为速度；腿关节：动作解释为位置偏移
    for (int i : this->params.Get<std::vector<int>>("wheel_indices"))
    {
        pos_actions_scaled[i] = 0.0f;          // 轮子不设位置目标
        vel_actions_scaled[i] = actions_scaled[i];  // 轮子动作为速度
    }
    std::vector<float> all_actions_scaled = pos_actions_scaled + vel_actions_scaled;

    // 目标位置 = 位置动作 + 默认位置
    output_dof_pos = pos_actions_scaled + this->params.Get<std::vector<float>>("default_dof_pos");
    // 目标速度 = 速度动作
    output_dof_vel = vel_actions_scaled;
    // PD 力矩：kp·(目标位置-当前位置) - kd·当前速度
    output_dof_tau = this->params.Get<std::vector<float>>("rl_kp") * (all_actions_scaled + this->params.Get<std::vector<float>>("default_dof_pos") - this->obs.dof_pos) - this->params.Get<std::vector<float>>("rl_kd") * this->obs.dof_vel;
    // 力矩裁剪到 [-torque_limits, torque_limits]
    output_dof_tau = clamp(output_dof_tau, -this->params.Get<std::vector<float>>("torque_limits"), this->params.Get<std::vector<float>>("torque_limits"));
}

/**
 * @brief 反查关节映射：给定物理关节索引，返回策略顺序下的索引。
 * @param idx 物理关节索引
 * @return 策略索引，找不到返回 -1
 */
int RL::InverseJointMapping(int idx) const
{
    auto joint_mapping = this->params.Get<std::vector<int>>("joint_mapping");
    for (size_t i = 0; i < joint_mapping.size(); ++i) {
        if (joint_mapping[i] == idx) return (int)i;
    }
    return -1;
}

/**
 * @brief 力矩保护：检查输出力矩是否超出限制，超限则打印警告。
 * 注意：目前只做提醒，未实际截断力矩（真正的截断在 ComputeOutput 的 clamp 里）。
 */
void RL::TorqueProtect(const std::vector<float>& origin_output_dof_tau)
{
    std::vector<int> out_of_range_indices;
    std::vector<float> out_of_range_values;
    // 找出所有超限的力矩
    for (size_t i = 0; i < origin_output_dof_tau.size(); ++i)
    {
        float torque_value = origin_output_dof_tau[i];
        float limit_lower = -this->params.Get<std::vector<float>>("torque_limits")[i];
        float limit_upper = this->params.Get<std::vector<float>>("torque_limits")[i];

        if (torque_value < limit_lower || torque_value > limit_upper)
        {
            out_of_range_indices.push_back(i);
            out_of_range_values.push_back(torque_value);
        }
    }
    if (!out_of_range_indices.empty())
    {
        // 打印超限信息
        for (size_t i = 0; i < out_of_range_indices.size(); ++i)
        {
            int index = out_of_range_indices[i];
            float value = out_of_range_values[i];
            float limit_lower = -this->params.Get<std::vector<float>>("torque_limits")[index];
            float limit_upper = this->params.Get<std::vector<float>>("torque_limits")[index];

            std::cout << LOGGER::WARNING << "Torque(" << index + 1 << ")=" << value << " out of range(" << limit_lower << ", " << limit_upper << ")" << std::endl;
        }
        // 仅提醒，未做保护
        // this->control.SetKeyboard(Input::Keyboard::P);
        std::cout << LOGGER::INFO << "Switching to STATE_POS_GETDOWN"<< std::endl;
    }
}

/**
 * @brief 姿态保护：若机身俯仰/横滚角超过阈值，则切回被动态（趴下）保护机器人。
 * @param quaternion 机身姿态四元数
 * @param pitch_threshold 俯仰角阈值（度）
 * @param roll_threshold 横滚角阈值（度）
 */
void RL::AttitudeProtect(const std::vector<float> &quaternion, float pitch_threshold, float roll_threshold)
{
    // 四元数转欧拉角
    std::vector<float> euler = QuaternionToEuler(quaternion);
    float roll = euler[0] * 57.2958f;   // 弧度转度
    float pitch = euler[1] * 57.2958f;

    // 横滚超限：切回被动态
    if (std::fabs(roll) > roll_threshold)
    {
        this->control.SetKeyboard(Input::Keyboard::P);
        std::cout << LOGGER::WARNING << "Roll exceeds " << roll_threshold << " degrees. Current: " << roll << " degrees." << std::endl;
    }
    // 俯仰超限：切回被动态
    if (std::fabs(pitch) > pitch_threshold)
    {
        this->control.SetKeyboard(Input::Keyboard::P);
        std::cout << LOGGER::WARNING << "Pitch exceeds " << pitch_threshold << " degrees. Current: " << pitch << " degrees." << std::endl;
    }
}

#include <termios.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>

/**
 * @brief 非阻塞读取单个键盘字符（Linux 终端）。
 * @return 读到的字符 ASCII 码；无输入返回 -1。
 */
static int kbhit()
{
    static bool initialized = false;
    static termios original_term;

    // 首次调用时：把终端设为"非规范模式"（不用按回车、不回显、非阻塞）
    if (!initialized)
    {
        tcgetattr(STDIN_FILENO, &original_term);

        termios new_term = original_term;
        new_term.c_lflag &= ~(ICANON | ECHO);  // 关闭行缓冲和回显
        new_term.c_cc[VMIN] = 0;   // 非阻塞读
        new_term.c_cc[VTIME] = 0;  // 无超时

        tcsetattr(STDIN_FILENO, TCSANOW, &new_term);

        // 注册退出时恢复终端的清理函数
        static bool cleanup_registered = false;
        if (!cleanup_registered)
        {
            std::atexit([]() {
                tcsetattr(STDIN_FILENO, TCSANOW, &original_term);
            });
            cleanup_registered = true;
        }

        initialized = true;
    }

    // 非阻塞读取一个字符
    char c;
    int result = read(STDIN_FILENO, &c, 1);

    return (result == 1) ? (unsigned char)c : -1;
}

/**
 * @brief 键盘输入线程（loop_keyboard 周期调用）：非阻塞读键盘，映射成 Keyboard 枚举。
 *
 * 支持的按键包括：数字 0-9、字母 a-z、空格、回车、方向键（转义序列）。
 */
void RL::KeyboardInterface()
{
    int c = kbhit();  // 非阻塞读一个字符
    if (c > 0)
    {
        switch (c)
        {
        case '0': this->control.SetKeyboard(Input::Keyboard::Num0); break;
        case '1': this->control.SetKeyboard(Input::Keyboard::Num1); break;
        case '2': this->control.SetKeyboard(Input::Keyboard::Num2); break;
        case '3': this->control.SetKeyboard(Input::Keyboard::Num3); break;
        case '4': this->control.SetKeyboard(Input::Keyboard::Num4); break;
        case '5': this->control.SetKeyboard(Input::Keyboard::Num5); break;
        case '6': this->control.SetKeyboard(Input::Keyboard::Num6); break;
        case '7': this->control.SetKeyboard(Input::Keyboard::Num7); break;
        case '8': this->control.SetKeyboard(Input::Keyboard::Num8); break;
        case '9': this->control.SetKeyboard(Input::Keyboard::Num9); break;
        case 'a': case 'A': this->control.SetKeyboard(Input::Keyboard::A); break;
        case 'b': case 'B': this->control.SetKeyboard(Input::Keyboard::B); break;
        case 'c': case 'C': this->control.SetKeyboard(Input::Keyboard::C); break;
        case 'd': case 'D': this->control.SetKeyboard(Input::Keyboard::D); break;
        case 'e': case 'E': this->control.SetKeyboard(Input::Keyboard::E); break;
        case 'f': case 'F': this->control.SetKeyboard(Input::Keyboard::F); break;
        case 'g': case 'G': this->control.SetKeyboard(Input::Keyboard::G); break;
        case 'h': case 'H': this->control.SetKeyboard(Input::Keyboard::H); break;
        case 'i': case 'I': this->control.SetKeyboard(Input::Keyboard::I); break;
        case 'j': case 'J': this->control.SetKeyboard(Input::Keyboard::J); break;
        case 'k': case 'K': this->control.SetKeyboard(Input::Keyboard::K); break;
        case 'l': case 'L': this->control.SetKeyboard(Input::Keyboard::L); break;
        case 'm': case 'M': this->control.SetKeyboard(Input::Keyboard::M); break;
        case 'n': case 'N': this->control.SetKeyboard(Input::Keyboard::N); break;
        case 'o': case 'O': this->control.SetKeyboard(Input::Keyboard::O); break;
        case 'p': case 'P': this->control.SetKeyboard(Input::Keyboard::P); break;
        case 'q': case 'Q': this->control.SetKeyboard(Input::Keyboard::Q); break;
        case 'r': case 'R': this->control.SetKeyboard(Input::Keyboard::R); break;
        case 's': case 'S': this->control.SetKeyboard(Input::Keyboard::S); break;
        case 't': case 'T': this->control.SetKeyboard(Input::Keyboard::T); break;
        case 'u': case 'U': this->control.SetKeyboard(Input::Keyboard::U); break;
        case 'v': case 'V': this->control.SetKeyboard(Input::Keyboard::V); break;
        case 'w': case 'W': this->control.SetKeyboard(Input::Keyboard::W); break;
        case 'x': case 'X': this->control.SetKeyboard(Input::Keyboard::X); break;
        case 'y': case 'Y': this->control.SetKeyboard(Input::Keyboard::Y); break;
        case 'z': case 'Z': this->control.SetKeyboard(Input::Keyboard::Z); break;
        case ' ': this->control.SetKeyboard(Input::Keyboard::Space); break;
        case '\n': case '\r': this->control.SetKeyboard(Input::Keyboard::Enter); break;
        case 27:  // ESC 转义序列（方向键在 Linux 上是 "ESC [ X" 三个字节）
        {
            char seq[2];
            // 尝试非阻塞读取后续字节
            if (read(STDIN_FILENO, &seq[0], 1) == 1)
            {
                if (seq[0] == '[')
                {
                    if (read(STDIN_FILENO, &seq[1], 1) == 1)
                    {
                        switch (seq[1])  // 解析方向键
                        {
                        case 'A': this->control.SetKeyboard(Input::Keyboard::Up); break;
                        case 'B': this->control.SetKeyboard(Input::Keyboard::Down); break;
                        case 'C': this->control.SetKeyboard(Input::Keyboard::Right); break;
                        case 'D': this->control.SetKeyboard(Input::Keyboard::Left); break;
                        default: break;
                        }
                    }
                }
                else
                {
                    // 单独的 ESC 键
                    this->control.SetKeyboard(Input::Keyboard::Escape);
                }
            }
            else
            {
                // 单独的 ESC 键
                this->control.SetKeyboard(Input::Keyboard::Escape);
            }
        } break;
        default:  break;
        }
    }
}

/**
 * @brief 从 yaml 节点读取一个向量（模板工具函数）。
 */
template <typename T>
std::vector<T> ReadVectorFromYaml(const YAML::Node &node)
{
    std::vector<T> values;
    for (const auto &val : node)
    {
        values.push_back(val.as<T>());
    }
    return values;
}

/**
 * @brief 读取 yaml 配置文件，把内容存进 params。
 * @param file_path 配置目录名（如 "go2"）
 * @param file_name 文件名（如 "base.yaml" 或 "config.yaml"）
 */
void RL::ReadYaml(const std::string& file_path, const std::string& file_name)
{
    // 完整路径 = POLICY_DIR/文件目录/文件名
    std::string config_path = std::string(POLICY_DIR) + "/" + file_path + "/" + file_name;
    YAML::Node config;
    try
    {
        // 读文件，并取 [file_path] 这个顶层键（如 "go2"）下的子节点
        config = YAML::LoadFile(config_path)[file_path];
    }
    catch (YAML::BadFile &e)
    {
        std::cout << LOGGER::ERROR << "The file '" << config_path << "' does not exist" << std::endl;
        return;
    }

    // 把子节点的所有键值对逐条存入 params.config_node
    for (auto it = config.begin(); it != config.end(); ++it)
    {
        std::string key = it->first.as<std::string>();
        this->params.config_node[key] = it->second;
    }
}

/**
 * @brief 初始化 CSV 日志：创建文件并写入表头。
 */
void RL::CSVInit(std::string robot_path)
{
    csv_filename = std::string(POLICY_DIR) + "/" + robot_path + "/motor";

    // 如需在文件名里加时间戳，取消下面注释
    // auto now = std::chrono::system_clock::now();
    // std::time_t now_c = std::chrono::system_clock::to_time_t(now);
    // std::stringstream ss;
    // ss << std::put_time(std::localtime(&now_c), "%Y%m%d%H%M%S");
    // std::string timestamp = ss.str();
    // csv_filename += "_" + timestamp;

    csv_filename += ".csv";
    std::ofstream file(csv_filename.c_str());

    // 表头：每个关节的 5 列（计算力矩、估算力矩、位置、目标位置、速度）
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "tau_cal_" << i << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "tau_est_" << i << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "joint_pos_" << i << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "joint_pos_target_" << i << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << "joint_vel_" << i << ","; }

    file << std::endl;

    file.close();
}

/**
 * @brief 追加一行 CSV 日志（追加模式）。
 */
void RL::CSVLogger(const std::vector<float>& torque, const std::vector<float>& tau_est, const std::vector<float>& joint_pos, const std::vector<float>& joint_pos_target, const std::vector<float>& joint_vel)
{
    std::ofstream file(csv_filename.c_str(), std::ios_base::app);  // app = 追加

    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << torque[i] << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << tau_est[i] << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << joint_pos[i] << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << joint_pos_target[i] << ","; }
    for(int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i) { file << joint_vel[i] << ","; }

    file << std::endl;

    file.close();
}

/**
 * @brief 关节位置插值：从 start_pos 平滑过渡到 target_pos，用于起身/趴下等动作。
 *
 * 原理：把过渡分成多帧（帧数 = 时长/dt），每帧按百分比 percent 在起点和终点间线性插值，
 *       同时用固定 PD 增益输出位置指令。
 *
 * @param percent [输入/输出] 插值进度(0~1)，每次调用累加
 * @param start_pos 起始位置
 * @param target_pos 目标位置
 * @param duration_seconds 过渡时长（秒）
 * @param description 进度条文字
 * @param use_fixed_gains 是否用固定增益（否则用 RL 增益）
 * @return true=还没插值完（需继续），false=已完成
 */
bool RLFSMState::Interpolate(
    float& percent,
    const std::vector<float>& start_pos,
    const std::vector<float>& target_pos,
    float duration_seconds,
    const std::string& description,
    bool use_fixed_gains)
{
    // 已经到 100%，直接结束
    if (percent >= 1.0f)
    {
        return false;
    }

    // 起始时检查：若起点和终点几乎重合，直接跳到最后
    if (percent == 0.0f)
    {
        float max_diff = 0.0f;
        for (size_t i = 0; i < start_pos.size() && i < target_pos.size(); ++i)
        {
            max_diff = std::max(max_diff, std::abs(start_pos[i] - target_pos[i]));
        }

        if (max_diff < 0.1f)
        {
            percent = 1.0f;
        }
    }

    // 总帧数 = 时长 / dt；每帧进度增量 = 1/帧数
    int required_frames = std::max(1, static_cast<int>(std::ceil(duration_seconds / rl.params.Get<float>("dt"))));
    float step = 1.0f / required_frames;

    percent += step;
    percent = std::min(percent, 1.0f);

    // 选择增益（固定增益 vs RL 增益）
    auto kp = use_fixed_gains ? rl.params.Get<std::vector<float>>("fixed_kp") : rl.params.Get<std::vector<float>>("rl_kp");
    auto kd = use_fixed_gains ? rl.params.Get<std::vector<float>>("fixed_kd") : rl.params.Get<std::vector<float>>("rl_kd");

    // 每个关节做线性插值，并输出 PD 位置指令
    for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i)
    {
        fsm_command->motor_command.q[i] = (1 - percent) * start_pos[i] + percent * target_pos[i];  // 线性插值
        fsm_command->motor_command.dq[i] = 0;
        fsm_command->motor_command.kp[i] = kp[i];
        fsm_command->motor_command.kd[i] = kd[i];
        fsm_command->motor_command.tau[i] = 0;
    }

    // 打印进度条
    if (!description.empty())
    {
        LOGGER::PrintProgress(percent, description);
    }

    // 是否已完成
    if (percent >= 1.0f)
    {
        return false;
    }

    return true;
}

/**
 * @brief RL 控制：从输出队列取出 RL 推理结果，写入指令（PD 位置控制方式执行）。
 *
 * 只取位置队列和速度队列（不取力矩队列），用 RL 的 kp/kd 做 PD 位置控制。
 * 若队列为空（推理还没产出新结果），则保持上一帧指令不变。
 */
void RLFSMState::RLControl()
{
    std::vector<float> _output_dof_pos, _output_dof_vel;
    // try_pop：非阻塞取队列，若位置和速度都有新数据则使用
    if (rl.output_dof_pos_queue.try_pop(_output_dof_pos) && rl.output_dof_vel_queue.try_pop(_output_dof_vel))
    {
        for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i)
        {
            if (!_output_dof_pos.empty())
            {
                fsm_command->motor_command.q[i] = _output_dof_pos[i];   // RL 目标位置
            }
            if (!_output_dof_vel.empty())
            {
                fsm_command->motor_command.dq[i] = _output_dof_vel[i];  // RL 目标速度
            }
            fsm_command->motor_command.kp[i] = rl.params.Get<std::vector<float>>("rl_kp")[i];  // RL 位置刚度
            fsm_command->motor_command.kd[i] = rl.params.Get<std::vector<float>>("rl_kd")[i];  // RL 速度阻尼
            fsm_command->motor_command.tau[i] = 0;  // 前馈力矩置零（纯 PD 位置控制）
        }
    }
}
