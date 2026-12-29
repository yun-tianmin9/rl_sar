/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file rl_real_go2.cpp
 * @brief RL_Real 类（宇树 Go2 / Go2-W 真机部署）的实现。
 *
 * 本文件是 RL 策略在真实宇树机器狗上运行的完整实现，包含：
 *   1. 构造函数：初始化通信、状态机、后台线程；
 *   2. 三条核心数据流（对应三个线程）：
 *        - RobotControl()：高频控制流（读状态 -> 状态机控制 -> 下发指令）
 *        - RunModel()    ：低频推理流（组装观测 -> 神经网络推理 -> 输出动作）
 *        - KeyboardInterface()：输入流（在基类 RL 中实现）
 *   3. main() 入口：根据编译宏选择 ROS1 / ROS2 / 纯 CMAKE 三种运行方式。
 */

#include "rl_real_go2.hpp"

/**
 * @brief 构造函数：完成机器人部署的全部初始化工作。
 *
 * 整体流程：
 *   1. 解析命令行参数，判断是否为轮式版（argv[2] == "wheel"）；
 *   2. （可选）初始化 ROS 速度订阅；
 *   3. 读取 yaml 配置、创建 FSM 状态机；
 *   4. 初始化底层指令、创建 DDS 发布者/订阅者、释放宇树自带运动服务；
 *   5. 启动三个后台线程（键盘、控制、推理）。
 */
RL_Real::RL_Real(int argc, char **argv)
{
    // argv[2] == "wheel" 表示运行在 Go2-W（轮式版）上，否则默认 Go2（足式）。
    bool wheel_mode = (argc > 2 && std::string(argv[2]) == "wheel");

    // ---- 可选：初始化 ROS 速度订阅，用于接收 /cmd_vel 速度指令实现导航 ----
#if defined(USE_ROS1) && defined(USE_ROS)
    ros::NodeHandle nh;
    // 订阅 /cmd_vel 话题，收到速度消息时调用 CmdvelCallback 回调
    this->cmd_vel_subscriber = nh.subscribe<geometry_msgs::Twist>("/cmd_vel", 10, &RL_Real::CmdvelCallback, this);
#elif defined(USE_ROS2) && defined(USE_ROS)
    // ROS2：创建节点并用 lambda 绑定回调（注意这里用值捕获 this，等价于裸指针）
    ros2_node = std::make_shared<rclcpp::Node>("rl_real_node");
    this->cmd_vel_subscriber = ros2_node->create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel", rclcpp::SystemDefaultsQoS(),
        [this] (const geometry_msgs::msg::Twist::SharedPtr msg) {this->CmdvelCallback(msg);}
    );
#endif

    // ---- 读取 yaml 配置 ----
    this->ang_vel_axis = "body";  // 角速度观测的参考系设为"机身坐标系"
    this->robot_name = wheel_mode ? "go2w" : "go2";  // 根据机型决定机器人名（用于查找配置与 FSM）
    this->ReadYaml(this->robot_name, "base.yaml");   // 读取对应的基础配置（关节数、dt、decimation 等）

    // ---- 根据机器人名自动加载对应的 FSM 状态机 ----
    // FSM 定义了机器人的几种状态（被动/起身/趴下/运动），保证安全启动与停止。
    if (FSMManager::GetInstance().IsTypeSupported(this->robot_name))
    {
        auto fsm_ptr = FSMManager::GetInstance().CreateFSM(this->robot_name, this);
        if (fsm_ptr)
        {
            this->fsm = *fsm_ptr;  // 把创建好的状态机拷贝到基类成员里
        }
    }
    else
    {
        std::cout << LOGGER::ERROR << "[FSM] No FSM registered for robot: " << this->robot_name << std::endl;
    }

    // ---- 初始化机器人底层接口 ----
    this->InitLowCmd();                                       // 初始化 LowCmd（全部电机填停止值）
    this->InitJointNum(this->params.Get<int>("num_of_dofs")); // 按关节数分配各缓冲区大小
    this->InitOutputs();                                      // 初始化输出变量
    this->InitControl();                                      // 初始化输入控制（键盘/手柄）

    // 创建 LowCmd 发布者：通过 DDS 话题 rt/lowcmd 把控制指令发给机器人
    this->lowcmd_publisher.reset(new ChannelPublisher<unitree_go::msg::dds_::LowCmd_>(TOPIC_LOWCMD));
    this->lowcmd_publisher->InitChannel();

    // 创建 LowState 订阅者：订阅 rt/lowstate，收到状态时调用 LowStateMessageHandler
    this->lowstate_subscriber.reset(new ChannelSubscriber<unitree_go::msg::dds_::LowState_>(TOPIC_LOWSTATE));
    this->lowstate_subscriber->InitChannel(std::bind(&RL_Real::LowStateMessageHandler, this, std::placeholders::_1), 1);

    // 创建手柄订阅者：订阅 rt/wirelesscontroller，收到手柄状态时调用 JoystickHandler
    this->joystick_subscriber.reset(new ChannelSubscriber<unitree_go::msg::dds_::WirelessController_>(TOPIC_JOYSTICK));
    this->joystick_subscriber->InitChannel(std::bind(&RL_Real::JoystickHandler, this, std::placeholders::_1), 1);

    // 初始化运动模式切换客户端（用于释放宇树自带的运动服务，避免与我们的控制冲突）
    this->msc.SetTimeout(10.0f);
    this->msc.Init();

    // ---- 关闭宇树自带的运动控制服务 ----
    // 循环查询运动服务状态，若仍激活则调用 ReleaseMode() 释放，直到服务完全停用。
    while(this->QueryMotionStatus())
    {
        std::cout << "Try to deactivate the motion control-related service." << std::endl;
        int32_t ret = this->msc.ReleaseMode();  // 释放运动模式
        if (ret == 0)
        {
            std::cout << "ReleaseMode succeeded." << std::endl;
        }
        else
        {
            std::cout << "ReleaseMode failed. Error code: " << ret << std::endl;
        }
        sleep(1);  // 等 1 秒再查一次
    }

    // ---- 启动三个后台线程 ----
    // loop_keyboard：50ms 周期，处理键盘/手柄输入（KeyboardInterface 在基类 RL 中实现）
    this->loop_keyboard = std::make_shared<LoopFunc>("loop_keyboard", 0.05, std::bind(&RL_Real::KeyboardInterface, this));
    // loop_control：dt 周期（如 2ms），高频 PD 控制
    this->loop_control = std::make_shared<LoopFunc>("loop_control", this->params.Get<float>("dt"), std::bind(&RL_Real::RobotControl, this));
    // loop_rl：dt * decimation 周期，低频神经网络推理（推理较慢，故降低频率）
    this->loop_rl = std::make_shared<LoopFunc>("loop_rl", this->params.Get<float>("dt") * this->params.Get<int>("decimation"), std::bind(&RL_Real::RunModel, this));
    this->loop_keyboard->start();
    this->loop_control->start();
    this->loop_rl->start();

    // ---- 可选：启用 matplotlib 绘图，初始化绘图缓冲区并启动绘图线程 ----
#ifdef PLOT
    this->plot_t = std::vector<int>(this->plot_size, 0);  // 时间轴初始化为 0
    this->plot_real_joint_pos.resize(this->params.Get<int>("num_of_dofs"));
    this->plot_target_joint_pos.resize(this->params.Get<int>("num_of_dofs"));
    for (auto &vector : this->plot_real_joint_pos) { vector = std::vector<float>(this->plot_size, 0); }
    for (auto &vector : this->plot_target_joint_pos) { vector = std::vector<float>(this->plot_size, 0); }
    this->loop_plot = std::make_shared<LoopFunc>("loop_plot", 0.002, std::bind(&RL_Real::Plot, this));
    this->loop_plot->start();
#endif
    // ---- 可选：启用 CSV 日志记录 ----
#ifdef CSV_LOGGER
    this->CSVInit(this->robot_name);
#endif
}

/**
 * @brief 析构函数：依次停止各后台线程，释放资源。
 */
RL_Real::~RL_Real()
{
    this->loop_keyboard->shutdown();
    this->loop_control->shutdown();
    this->loop_rl->shutdown();
#ifdef PLOT
    this->loop_plot->shutdown();
#endif
    std::cout << LOGGER::INFO << "RL_Real exit" << std::endl;
}

/**
 * @brief 从机器人底层读取当前状态，填进 RobotState 结构体。
 *
 * 做了两件事：
 *   1. 手柄按键 -> 控制指令的映射（把宇树手柄按键翻译成基类的 Gamepad 枚举）；
 *   2. 手柄摇杆 -> 运动速度指令（左摇杆 y 为前后、x 为左右，右摇杆 x 为转向）；
 *   3. 底层状态 -> RobotState（IMU 四元数、角速度、各关节位置/速度/估算力矩）。
 */
void RL_Real::GetState(RobotState<float> *state)
{
    // ---- 第 1 步：把宇树手柄按键映射成基类统一的 Gamepad 枚举 ----
    // 单个按键映射
    if (this->unitree_joy.components.A) this->control.SetGamepad(Input::Gamepad::A);
    if (this->unitree_joy.components.B) this->control.SetGamepad(Input::Gamepad::B);
    if (this->unitree_joy.components.X) this->control.SetGamepad(Input::Gamepad::X);
    if (this->unitree_joy.components.Y) this->control.SetGamepad(Input::Gamepad::Y);
    if (this->unitree_joy.components.L1) this->control.SetGamepad(Input::Gamepad::LB);
    if (this->unitree_joy.components.R1) this->control.SetGamepad(Input::Gamepad::RB);
    if (this->unitree_joy.components.F1) this->control.SetGamepad(Input::Gamepad::LStick);
    if (this->unitree_joy.components.F2) this->control.SetGamepad(Input::Gamepad::RStick);
    if (this->unitree_joy.components.up) this->control.SetGamepad(Input::Gamepad::DPadUp);
    if (this->unitree_joy.components.down) this->control.SetGamepad(Input::Gamepad::DPadDown);
    if (this->unitree_joy.components.left) this->control.SetGamepad(Input::Gamepad::DPadLeft);
    if (this->unitree_joy.components.right) this->control.SetGamepad(Input::Gamepad::DPadRight);
    // L1 + 某键的组合映射（L1 作为修饰键）
    if (this->unitree_joy.components.L1 && this->unitree_joy.components.A) this->control.SetGamepad(Input::Gamepad::LB_A);
    if (this->unitree_joy.components.L1 && this->unitree_joy.components.B) this->control.SetGamepad(Input::Gamepad::LB_B);
    if (this->unitree_joy.components.L1 && this->unitree_joy.components.X) this->control.SetGamepad(Input::Gamepad::LB_X);
    if (this->unitree_joy.components.L1 && this->unitree_joy.components.Y) this->control.SetGamepad(Input::Gamepad::LB_Y);
    if (this->unitree_joy.components.L1 && this->unitree_joy.components.F1) this->control.SetGamepad(Input::Gamepad::LB_LStick);
    if (this->unitree_joy.components.L1 && this->unitree_joy.components.F2) this->control.SetGamepad(Input::Gamepad::LB_RStick);
    if (this->unitree_joy.components.L1 && this->unitree_joy.components.up) this->control.SetGamepad(Input::Gamepad::LB_DPadUp);
    if (this->unitree_joy.components.L1 && this->unitree_joy.components.down) this->control.SetGamepad(Input::Gamepad::LB_DPadDown);
    if (this->unitree_joy.components.L1 && this->unitree_joy.components.left) this->control.SetGamepad(Input::Gamepad::LB_DPadLeft);
    if (this->unitree_joy.components.L1 && this->unitree_joy.components.right) this->control.SetGamepad(Input::Gamepad::LB_DPadRight);
    // R1 + 某键的组合映射（R1 作为修饰键）
    if (this->unitree_joy.components.R1 && this->unitree_joy.components.A) this->control.SetGamepad(Input::Gamepad::RB_A);
    if (this->unitree_joy.components.R1 && this->unitree_joy.components.B) this->control.SetGamepad(Input::Gamepad::RB_B);
    if (this->unitree_joy.components.R1 && this->unitree_joy.components.X) this->control.SetGamepad(Input::Gamepad::RB_X);
    if (this->unitree_joy.components.R1 && this->unitree_joy.components.Y) this->control.SetGamepad(Input::Gamepad::RB_Y);
    if (this->unitree_joy.components.R1 && this->unitree_joy.components.F1) this->control.SetGamepad(Input::Gamepad::RB_LStick);
    if (this->unitree_joy.components.R1 && this->unitree_joy.components.F2) this->control.SetGamepad(Input::Gamepad::RB_RStick);
    if (this->unitree_joy.components.R1 && this->unitree_joy.components.up) this->control.SetGamepad(Input::Gamepad::RB_DPadUp);
    if (this->unitree_joy.components.R1 && this->unitree_joy.components.down) this->control.SetGamepad(Input::Gamepad::RB_DPadDown);
    if (this->unitree_joy.components.R1 && this->unitree_joy.components.left) this->control.SetGamepad(Input::Gamepad::RB_DPadLeft);
    if (this->unitree_joy.components.R1 && this->unitree_joy.components.right) this->control.SetGamepad(Input::Gamepad::RB_DPadRight);
    // L1 + R1 组合
    if (this->unitree_joy.components.L1 && this->unitree_joy.components.R1) this->control.SetGamepad(Input::Gamepad::LB_RB);

    // ---- 第 2 步：把摇杆映射成速度指令 ----
    // 左摇杆：ly 前后、lx 左右；右摇杆：rx 转向。符号取负以匹配宇树的坐标系约定。
    this->control.x = this->joystick.ly();
    this->control.y = -this->joystick.lx();
    this->control.yaw = -this->joystick.rx();

    // ---- 第 3 步：把底层状态填进 RobotState ----
    // IMU 四元数（顺序 w, x, y, z）
    state->imu.quaternion[0] = this->unitree_low_state.imu_state().quaternion()[0]; // w
    state->imu.quaternion[1] = this->unitree_low_state.imu_state().quaternion()[1]; // x
    state->imu.quaternion[2] = this->unitree_low_state.imu_state().quaternion()[2]; // y
    state->imu.quaternion[3] = this->unitree_low_state.imu_state().quaternion()[3]; // z

    // IMU 角速度（陀螺仪）
    for (int i = 0; i < 3; ++i)
    {
        state->imu.gyroscope[i] = this->unitree_low_state.imu_state().gyroscope()[i];
    }
    // 各关节状态：注意用 joint_mapping 做顺序重排，使物理关节顺序对齐到策略期望的顺序
    for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
    {
        state->motor_state.q[i] = this->unitree_low_state.motor_state()[this->params.Get<std::vector<int>>("joint_mapping")[i]].q();
        state->motor_state.dq[i] = this->unitree_low_state.motor_state()[this->params.Get<std::vector<int>>("joint_mapping")[i]].dq();
        state->motor_state.tau_est[i] = this->unitree_low_state.motor_state()[this->params.Get<std::vector<int>>("joint_mapping")[i]].tau_est();
    }
}

/**
 * @brief 把计算好的控制指令写入机器人底层 LowCmd 并发布。
 *
 * 步骤：
 *   1. 先给全部 20 个电机填上"停止"哨兵值（安全默认）；
 *   2. 再对实际使用的关节写入有效的位置/速度/力矩/刚度/阻尼；
 *   3. 计算 CRC32 校验值（协议要求），发布到 rt/lowcmd。
 */
void RL_Real::SetCommand(const RobotCommand<float> *command)
{
    unitree_go::msg::dds_::LowCmd_ dds_low_command;

    // 帧头与标志位（宇树底层协议固定值）
    dds_low_command.head()[0] = 0xFE;
    dds_low_command.head()[1] = 0xEF;
    dds_low_command.level_flag() = 0xFF;
    dds_low_command.gpio() = 0;

    // 先给 20 个电机全部填"停止/保持"哨兵值，确保未被使用的电机处于安全状态
    for (int i = 0; i < 20; ++i)
    {
        dds_low_command.motor_cmd()[i].mode() = 0x01;  // 模式 1 = 伺服（PMSM）模式
        dds_low_command.motor_cmd()[i].q() = PosStopF; // 位置停止哨兵值
        dds_low_command.motor_cmd()[i].kp() = 0;       // 位置刚度 0
        dds_low_command.motor_cmd()[i].dq() = VelStopF;// 速度停止哨兵值
        dds_low_command.motor_cmd()[i].kd() = 0;       // 速度阻尼 0
        dds_low_command.motor_cmd()[i].tau() = 0;      // 前馈力矩 0
    }

    // 对实际使用的关节（经 joint_mapping 重排）写入有效指令
    for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
    {
        dds_low_command.motor_cmd()[this->params.Get<std::vector<int>>("joint_mapping")[i]].mode() = 0x01;
        dds_low_command.motor_cmd()[this->params.Get<std::vector<int>>("joint_mapping")[i]].q() = command->motor_command.q[i];     // 目标位置
        dds_low_command.motor_cmd()[this->params.Get<std::vector<int>>("joint_mapping")[i]].dq() = command->motor_command.dq[i];   // 目标速度
        dds_low_command.motor_cmd()[this->params.Get<std::vector<int>>("joint_mapping")[i]].kp() = command->motor_command.kp[i];   // 位置刚度（PD 的 P）
        dds_low_command.motor_cmd()[this->params.Get<std::vector<int>>("joint_mapping")[i]].kd() = command->motor_command.kd[i];   // 速度阻尼（PD 的 D）
        dds_low_command.motor_cmd()[this->params.Get<std::vector<int>>("joint_mapping")[i]].tau() = command->motor_command.tau[i]; // 前馈力矩
    }

    // 计算 CRC32 校验值并写入（校验范围：整个 LowCmd 结构体除以 4 个 uint32 后减 1）
    dds_low_command.crc() = Crc32Core((uint32_t *)&dds_low_command, (sizeof(unitree_go::msg::dds_::LowCmd_) >> 2) - 1);
    // 通过 DDS 发布者把指令下发到机器人
    lowcmd_publisher->Write(dds_low_command);

#ifdef PLOT
    this->unitree_low_command = dds_low_command;  // 供绘图线程读取目标位置
#endif
}

/**
 * @brief 高频控制流主体（loop_control 线程调用，周期 dt）。
 *
 * 完整链路：
 *   GetState（读状态） -> StateController（状态机 + 计算控制量）-> SetCommand（下发指令）
 * 注意中间调用了 ClearInput() 清空本次输入，避免手柄按键状态残留到下一周期。
 */
void RL_Real::RobotControl()
{
    this->GetState(&this->robot_state);                          // 1. 读取机器人状态
    this->StateController(&this->robot_state, &this->robot_command); // 2. 运行状态机、计算控制指令
    this->control.ClearInput();                                  // 3. 清空本次输入
    this->SetCommand(&this->robot_command);                      // 4. 下发指令
}

/**
 * @brief 低频策略推理主体（loop_rl 线程调用，周期 dt * decimation）。
 *
 * 只在 RL 初始化完成后运行。完整链路：
 *   组装观测（速度指令、IMU、关节位置/速度）-> Forward() 神经网络推理 -> ComputeOutput 换算成
 *   各关节的位置/速度/力矩目标 -> 写入并发队列，供控制线程消费。
 */
void RL_Real::RunModel()
{
    if (this->rl_init_done)  // 只有 RL 策略已成功初始化才推理
    {
        this->episode_length_buf += 1;  // episode 长度计数 +1

        // ---- 组装观测向量 ----
        this->obs.ang_vel = this->robot_state.imu.gyroscope;  // 机身角速度
        this->obs.commands[0] = this->control.x;   // 前后速度指令
        this->obs.commands[1] = this->control.y;   // 左右速度指令
        this->obs.commands[2] = this->control.yaw; // 转向角速度指令

        // 若启用了 ROS 导航模式，则用 /cmd_vel 话题的速度覆盖手柄速度
#if !defined(USE_CMAKE) && defined(USE_ROS)
        if (this->control.navigation_mode)
        {
            this->obs.commands[0] = (float)this->cmd_vel.linear.x;
            this->obs.commands[1] = (float)this->cmd_vel.linear.y;
            this->obs.commands[2] = (float)this->cmd_vel.angular.z;
        }
#endif
        this->obs.base_quat = this->robot_state.imu.quaternion; // 机身姿态四元数
        this->obs.dof_pos = this->robot_state.motor_state.q;    // 各关节位置
        this->obs.dof_vel = this->robot_state.motor_state.dq;   // 各关节速度

        // ---- 神经网络推理得到动作，再换算成关节控制目标 ----
        this->obs.actions = this->Forward();
        this->ComputeOutput(this->obs.actions, this->output_dof_pos, this->output_dof_vel, this->output_dof_tau);

        // ---- 把输出写入线程安全的并发队列，供控制线程读取 ----
        if (!this->output_dof_pos.empty())
        {
            output_dof_pos_queue.push(this->output_dof_pos);
        }
        if (!this->output_dof_vel.empty())
        {
            output_dof_vel_queue.push(this->output_dof_vel);
        }
        if (!this->output_dof_tau.empty())
        {
            output_dof_tau_queue.push(this->output_dof_tau);
        }

        // 下面两个是可选的安全保护（默认注释掉）：
        // this->TorqueProtect(this->output_dof_tau);   // 力矩限幅保护
        // this->AttitudeProtect(this->robot_state.imu.quaternion, 75.0f, 75.0f); // 姿态倾斜保护

#ifdef CSV_LOGGER
        std::vector<float> tau_est = this->robot_state.motor_state.tau_est;
        this->CSVLogger(this->output_dof_tau, tau_est, this->obs.dof_pos, this->output_dof_pos, this->obs.dof_vel);
#endif
    }
}

/**
 * @brief 神经网络前向推理：观测 -> 动作。
 *
 * 步骤：
 *   1. 尝试获取模型互斥锁（try_to_lock）。若模型正在被重新初始化，则直接返回上一次的动作，
 *      避免阻塞控制线程；
 *   2. ComputeObservation() 组装并裁剪观测向量；
 *   3. 若配置了观测历史（observations_history），则把历史帧也拼进输入；
 *   4. 调用模型 forward 得到动作，并按配置裁剪动作范围后返回。
 */
std::vector<float> RL_Real::Forward()
{
    // 尝试加锁：加锁失败说明模型正在被其它线程（如重新加载）占用
    std::unique_lock<std::mutex> lock(this->model_mutex, std::try_to_lock);

    // 如果模型正在被重新初始化，直接返回上一次的动作，避免阻塞
    if (!lock.owns_lock())
    {
        std::cout << LOGGER::WARNING << "Model is being reinitialized, using previous actions" << std::endl;
        return this->obs.actions;
    }

    // 组装观测（并做裁剪/归一化处理）
    std::vector<float> clamped_obs = this->ComputeObservation();

    std::vector<float> actions;
    // 若配置了观测历史：把当前观测插入历史缓冲区，再按指定索引取出拼成完整输入
    if (!this->params.Get<std::vector<int>>("observations_history").empty())
    {
        this->history_obs_buf.insert(clamped_obs);
        this->history_obs = this->history_obs_buf.get_obs_vec(this->params.Get<std::vector<int>>("observations_history"));
        actions = this->model->forward({this->history_obs});
    }
    else
    {
        actions = this->model->forward({clamped_obs});
    }

    // 若配置了动作上下限，则把动作裁剪到 [lower, upper] 范围内
    if (!this->params.Get<std::vector<float>>("clip_actions_upper").empty() && !this->params.Get<std::vector<float>>("clip_actions_lower").empty())
    {
        return clamp(actions, this->params.Get<std::vector<float>>("clip_actions_lower"), this->params.Get<std::vector<float>>("clip_actions_upper"));
    }
    else
    {
        return actions;
    }
}

/**
 * @brief 绘图主体（loop_plot 线程调用，仅在 PLOT 宏启用时编译）。
 *
 * 采用滑动窗口：每次去掉最旧的一个点、加入最新一个点，然后重绘所有关节的
 * 实际位置（红）与目标位置（蓝）曲线。
 */
void RL_Real::Plot()
{
    // 时间轴滑动：删除最旧的，追加最新的 motiontime
    this->plot_t.erase(this->plot_t.begin());
    this->plot_t.push_back(this->motiontime);
    plt::cla();  // 清除坐标轴
    plt::clf();  // 清除整张图
    for (int i = 0; i < this->params.Get<int>("num_of_dofs"); ++i)
    {
        // 每个关节的位置窗口滑动
        this->plot_real_joint_pos[i].erase(this->plot_real_joint_pos[i].begin());
        this->plot_target_joint_pos[i].erase(this->plot_target_joint_pos[i].begin());
        this->plot_real_joint_pos[i].push_back(this->unitree_low_state.motor_state()[i].q());   // 实际位置
        this->plot_target_joint_pos[i].push_back(this->unitree_low_command.motor_cmd()[i].q());  // 目标位置

        // 每个关节一个子图
        plt::subplot(this->params.Get<int>("num_of_dofs"), 1, i + 1);
        plt::named_plot("_real_joint_pos", this->plot_t, this->plot_real_joint_pos[i], "r");    // 红 = 实际
        plt::named_plot("_target_joint_pos", this->plot_t, this->plot_target_joint_pos[i], "b"); // 蓝 = 目标
        plt::xlim(this->plot_t.front(), this->plot_t.back());  // 固定 x 轴显示范围
    }
    // plt::legend();
    plt::pause(0.0001);  // 短暂暂停让图形刷新
}

/**
 * @brief 计算 32 位 CRC 校验值（宇树底层协议要求每条 LowCmd 带上校验值）。
 *
 * 这是标准的 CRC-32 实现，多项式为 0x04c11db7，初始值为 0xFFFFFFFF。
 * @param ptr 指向待校验数据的指针（按 uint32_t 为单位）
 * @param len 数据长度（uint32_t 的个数）
 * @return 计算出的 CRC32 值
 */
uint32_t RL_Real::Crc32Core(uint32_t *ptr, uint32_t len)
{
    unsigned int xbit = 0;
    unsigned int data = 0;
    unsigned int CRC32 = 0xFFFFFFFF;      // CRC 初值
    const unsigned int dwPolynomial = 0x04c11db7;  // 标准 CRC-32 多项式

    for (unsigned int i = 0; i < len; ++i)
    {
        xbit = 1 << 31;  // 从最高位开始逐位处理
        data = ptr[i];
        for (unsigned int bits = 0; bits < 32; bits++)
        {
            if (CRC32 & 0x80000000)  // 若当前最高位为 1
            {
                CRC32 <<= 1;
                CRC32 ^= dwPolynomial;
            }
            else
            {
                CRC32 <<= 1;
            }

            if (data & xbit)  // 若数据的当前位为 1
            {
                CRC32 ^= dwPolynomial;
            }
            xbit >>= 1;
        }
    }

    return CRC32;
}

/**
 * @brief 初始化底层控制指令：给全部 20 个电机填"停止"哨兵值，让机器人处于安全状态。
 */
void RL_Real::InitLowCmd()
{
    this->unitree_low_command.head()[0] = 0xFE;  // 帧头
    this->unitree_low_command.head()[1] = 0xEF;
    this->unitree_low_command.level_flag() = 0xFF;  // 标志位
    this->unitree_low_command.gpio() = 0;

    for (int i = 0; i < 20; ++i)
    {
        this->unitree_low_command.motor_cmd()[i].mode() = (0x01); // 电机切换到伺服（PMSM）模式
        this->unitree_low_command.motor_cmd()[i].q() = (PosStopF); // 位置停止
        this->unitree_low_command.motor_cmd()[i].kp() = (0);
        this->unitree_low_command.motor_cmd()[i].dq() = (VelStopF); // 速度停止
        this->unitree_low_command.motor_cmd()[i].kd() = (0);
        this->unitree_low_command.motor_cmd()[i].tau() = (0);
    }
}

/**
 * @brief 查询机器人当前运动服务是否处于激活状态。
 * @return 1 表示运动服务仍激活，0 表示已停用。
 */
int RL_Real::QueryMotionStatus()
{
    std::string robotForm, motionName;
    int motionStatus;
    int32_t ret = this->msc.CheckMode(robotForm, motionName);  // 查询当前运动模式
    if (ret == 0)
    {
        std::cout << "CheckMode succeeded." << std::endl;
    }
    else
    {
        std::cout << "CheckMode failed. Error code: " << ret << std::endl;
    }
    if (motionName.empty())  // 若返回的运动名为空，说明运动服务已停用
    {
        std::cout << "The motion control-related service is deactivated." << std::endl;
        motionStatus = 0;
    }
    else
    {
        std::string serviceName = QueryServiceName(robotForm, motionName);
        std::cout << "Service: " << serviceName << " is activate" << std::endl;
        motionStatus = 1;
    }
    return motionStatus;
}

/**
 * @brief 根据机型与模式名，返回对应的运动服务名（用于打印信息）。
 */
std::string RL_Real::QueryServiceName(std::string form, std::string name)
{
    if (form == "0")  // 足式机型
    {
        if (name == "normal" )   return "sport_mode";
        if (name == "ai" )       return "ai_sport";
        if (name == "advanced" ) return "advanced_sport";
    }
    else  // 轮式机型
    {
        if (name == "ai-w" )     return "wheeled_sport(go2W)";
        if (name == "normal-w" ) return "wheeled_sport(b2W)";
    }
    return "";
}

/**
 * @brief 底层状态回调：把收到的 LowState 消息存到成员变量里。
 * 该函数在订阅线程中触发，仅做简单的拷贝。
 */
void RL_Real::LowStateMessageHandler(const void *message)
{
    this->unitree_low_state = *(unitree_go::msg::dds_::LowState_ *)message;
}

/**
 * @brief 手柄回调：保存手柄消息，并把按键位域解析到 unitree_joy 联合体里。
 */
void RL_Real::JoystickHandler(const void *message)
{
    joystick = *(unitree_go::msg::dds_::WirelessController_ *)message;
    this->unitree_joy.value = joystick.keys();  // 整型按键值 -> 按位解析出各按键状态
}

/**
 * @brief ROS /cmd_vel 速度指令回调：保存最新速度指令。
 * 仅在不使用 CMAKE 且启用 ROS 时编译。
 */
#if !defined(USE_CMAKE) && defined(USE_ROS)
void RL_Real::CmdvelCallback(
#if defined(USE_ROS1) && defined(USE_ROS)
    const geometry_msgs::Twist::ConstPtr &msg
#elif defined(USE_ROS2) && defined(USE_ROS)
    const geometry_msgs::msg::Twist::SharedPtr msg
#endif
)
{
    this->cmd_vel = *msg;
}
#endif

/**
 * @brief 信号处理函数：收到 Ctrl+C 等信号时安全退出。
 * ROS1 版本直接关闭 ROS；CMAKE/非 ROS 版本设置一个全局标志，由主循环检查后退出。
 */
#if defined(USE_ROS1) && defined(USE_ROS)
void signalHandler(int signum)
{
    ros::shutdown();
    exit(0);
}
#elif defined(USE_CMAKE) || !defined(USE_ROS)
// CMAKE 模式下的信号处理
volatile sig_atomic_t g_shutdown_requested = 0;  // 全局退出标志（volatile 保证信号安全）
void signalHandler(int signum)
{
    std::cout << LOGGER::INFO << "Received signal " << signum << ", shutting down..." << std::endl;
    g_shutdown_requested = 1;  // 置位退出标志，主循环据此退出
}
#endif

/**
 * @brief 程序入口。
 *
 * 用法：./rl_real_go2 <网卡名> [wheel]
 *   - 第 1 个参数：网卡名（如 eth0），用于与机器人建立 DDS 通信；
 *   - 第 2 个参数（可选）："wheel" 表示运行在 Go2-W 轮式版上。
 *
 * 根据编译宏选择三种运行方式：
 *   - USE_ROS1：初始化 ROS1，用 ros::spin() 保持运行；
 *   - USE_ROS2：初始化 ROS2，用 rclcpp::spin() 保持运行；
 *   - 其它（CMAKE）：纯 C++ 方式，用 while 循环 + 信号标志保持运行。
 */
int main(int argc, char **argv)
{
    // 参数校验：至少需要网卡名
    if (argc < 2)
    {
        std::cout << LOGGER::ERROR << "Usage: " << argv[0] << " networkInterface [wheel]" << std::endl;
        throw std::runtime_error("Invalid arguments");
    }

    // 初始化 DDS 通信工厂：第 0 个参数为域 ID，第 1 个参数为网卡名
    ChannelFactory::Instance()->Init(0, argv[1]);

#if defined(USE_ROS1) && defined(USE_ROS)
    // ---- ROS1 运行方式 ----
    signal(SIGINT, signalHandler);        // 注册 Ctrl+C 处理
    ros::init(argc, argv, "rl_sar");      // 初始化 ROS1
    RL_Real rl_sar(argc, argv);           // 创建真机部署对象（构造函数里启动线程）
    ros::spin();                          // 进入 ROS 事件循环，保持运行
#elif defined(USE_ROS2) && defined(USE_ROS)
    // ---- ROS2 运行方式 ----
    rclcpp::init(argc, argv);
    auto rl_sar = std::make_shared<RL_Real>(argc, argv);
    rclcpp::spin(rl_sar->ros2_node);      // 进入 ROS2 事件循环
    rclcpp::shutdown();
#elif defined(USE_CMAKE) || !defined(USE_ROS)
    // ---- 纯 C++ / CMAKE 运行方式 ----
    signal(SIGINT, signalHandler);        // 注册 Ctrl+C 处理
    RL_Real rl_sar(argc, argv);           // 创建对象并启动后台线程
    while (!g_shutdown_requested) { sleep(1); }  // 主循环等待退出信号
    std::cout << LOGGER::INFO << "Exiting..." << std::endl;
#endif

    return 0;
}
