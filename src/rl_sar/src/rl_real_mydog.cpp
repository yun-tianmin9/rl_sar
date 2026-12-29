#include "rl_real_mydog.hpp"
#include "fsm_mydog.hpp"     // ★ 必须包含，触发 FSM 工厂自动注册
#include <csignal>           // signal()
#include <iostream>          // std::cerr
#include <unistd.h>          // sleep()

// ==================== 构造函数 ====================
RL_Real::RL_Real(int argc, char** argv)
{
    // 1. 读配置（关节数、dt、decimation、default_dof_pos 等）
    this->ang_vel_axis = "body";
    this->robot_name = "mydog";
    this->ReadYaml(this->robot_name, "base.yaml");

    // 2. 打开 4 条电机总线（每条腿一条 RS485）
    // ★ 设备名按实际 USB 枚举顺序调整，联调时看哪条腿动再对号入座
    const char* ports[kNumLegs] = {
        "/dev/ttyUSB0",  // 腿 0 = FR 前右
        "/dev/ttyUSB1",  // 腿 1 = FL 前左
        "/dev/ttyUSB2",  // 腿 2 = RR 后右
        "/dev/ttyUSB3"   // 腿 3 = RL 后左
    };
    for (int leg = 0; leg < kNumLegs; ++leg) {
        motor_ports_[leg] = ports[leg];
        if (!motor_buses_[leg].init(motor_ports_[leg], 6000000)) {
            std::cerr << "[ERROR] 打开电机总线失败: " << motor_ports_[leg] << std::endl;
        }
    }

    // 3. 打开 IMU（USB 虚拟串口，设备名常见 /dev/ttyACM0，需确认）
    imu_.init("/dev/ttyACM0");

    // 4. 创建 FSM 状态机
    if (FSMManager::GetInstance().IsTypeSupported(this->robot_name)) {
        auto fsm_ptr = FSMManager::GetInstance().CreateFSM(this->robot_name, this);
        if (fsm_ptr) this->fsm = *fsm_ptr;
    } else {
        std::cerr << "[ERROR] 没有注册 " << this->robot_name << " 的 FSM" << std::endl;
    }

    // 5. 初始化（关节数、输出、控制）
    this->InitJointNum(this->params.Get<int>("num_of_dofs"));
    this->InitOutputs();
    this->InitControl();

    // 6. 启动三个后台线程
    this->loop_keyboard = std::make_shared<LoopFunc>("loop_keyboard", 0.05,
        std::bind(&RL_Real::KeyboardInterface, this));
    this->loop_control = std::make_shared<LoopFunc>("loop_control", this->params.Get<float>("dt"),
        std::bind(&RL_Real::RobotControl, this));
    this->loop_rl = std::make_shared<LoopFunc>("loop_rl",
        this->params.Get<float>("dt") * this->params.Get<int>("decimation"),
        std::bind(&RL_Real::RunModel, this));
    this->loop_keyboard->start();
    this->loop_control->start();
    this->loop_rl->start();
}

// ==================== 析构函数 ====================
RL_Real::~RL_Real()
{
    this->loop_keyboard->shutdown();
    this->loop_control->shutdown();
    this->loop_rl->shutdown();
    std::cout << LOGGER::INFO << "RL_Real exit" << std::endl;
}

// ==================== GetState：读状态 ====================
void RL_Real::GetState(RobotState<float>* state)
{
    // 1. 读 IMU（非阻塞，读到就更新，没读到保持上一帧）
    ImuDriver::Data imu_data;
    if (imu_.readLatest(imu_data)) {
        for (int i = 0; i < 4; ++i) state->imu.quaternion[i] = imu_data.quaternion[i];
        for (int i = 0; i < 3; ++i) state->imu.gyroscope[i] = imu_data.gyro[i];
    }

    // 2. 电机反馈：用 SetCommand 里存好的反馈（上一帧，约 5ms 前）
    int n = this->params.Get<int>("num_of_dofs");
    for (int i = 0; i < n; ++i) {
        // 转子侧原始值 -> 关节侧物理量（除以减速比）
        state->motor_state.q[i]       = IM6014Motor::rawToPos(motor_feedback_[i].position_raw) / gear_ratio_;
        state->motor_state.dq[i]      = IM6014Motor::rawToSpeed(motor_feedback_[i].speed_raw) / gear_ratio_;
        state->motor_state.tau_est[i] = IM6014Motor::rawToTorque(motor_feedback_[i].torque_raw);
    }
}

// ==================== SetCommand：写指令 ====================
void RL_Real::SetCommand(const RobotCommand<float>* command)
{
    int n = this->params.Get<int>("num_of_dofs");
    for (int i = 0; i < n; ++i) {
        int leg = legOfJoint(i);   // 哪个总线
        int id  = motorOfJoint(i); // 该总线上哪个电机

        // 关节侧 -> 转子侧（乘减速比）
        float pos_rotor   = command->motor_command.q[i]  * gear_ratio_;
        float speed_rotor = command->motor_command.dq[i] * gear_ratio_;

        // 发送指令 + 读反馈（反馈存进 motor_feedback_，给下一帧 GetState 用）
        motor_buses_[leg].sendCommandWithFeedback(
            id, IM6014Motor::Mode::FOC,
            command->motor_command.tau[i],  // 前馈力矩（纯位置控制时通常为 0）
            speed_rotor,                    // 目标速度（转子侧）
            pos_rotor,                      // 目标位置（转子侧）
            command->motor_command.kp[i],   // 位置刚度
            command->motor_command.kd[i],   // 速度阻尼
            motor_feedback_[i]);            // ★ 反馈写这里
    }
}

// ==================== RobotControl：控制线程（dt 周期）====================
void RL_Real::RobotControl()
{
    this->GetState(&this->robot_state);
    this->StateController(&this->robot_state, &this->robot_command);
    this->control.ClearInput();
    this->SetCommand(&this->robot_command);
}

// ==================== RunModel：推理线程（dt×decimation 周期）====================
void RL_Real::RunModel()
{
    if (this->rl_init_done) {
        this->episode_length_buf += 1;

        // 组装观测
        this->obs.ang_vel   = this->robot_state.imu.gyroscope;
        this->obs.commands[0] = this->control.x;
        this->obs.commands[1] = this->control.y;
        this->obs.commands[2] = this->control.yaw;
        this->obs.base_quat = this->robot_state.imu.quaternion;
        this->obs.dof_pos   = this->robot_state.motor_state.q;
        this->obs.dof_vel   = this->robot_state.motor_state.dq;

        // 推理 + 换算成关节目标
        this->obs.actions = this->Forward();
        this->ComputeOutput(this->obs.actions, this->output_dof_pos, this->output_dof_vel, this->output_dof_tau);

        // 入队，供控制线程消费
        if (!this->output_dof_pos.empty()) output_dof_pos_queue.push(this->output_dof_pos);
        if (!this->output_dof_vel.empty()) output_dof_vel_queue.push(this->output_dof_vel);
        if (!this->output_dof_tau.empty()) output_dof_tau_queue.push(this->output_dof_tau);
    }
}

// ==================== Forward：神经网络推理 ====================
std::vector<float> RL_Real::Forward()
{
    std::unique_lock<std::mutex> lock(this->model_mutex, std::try_to_lock);
    if (!lock.owns_lock()) {
        // 模型正在重载，返回上一帧动作
        return this->obs.actions;
    }

    std::vector<float> clamped_obs = this->ComputeObservation();

    std::vector<float> actions;
    if (!this->params.Get<std::vector<int>>("observations_history").empty()) {
        this->history_obs_buf.insert(clamped_obs);
        this->history_obs = this->history_obs_buf.get_obs_vec(this->params.Get<std::vector<int>>("observations_history"));
        actions = this->model->forward({this->history_obs});
    } else {
        actions = this->model->forward({clamped_obs});
    }

    // 裁剪动作
    if (!this->params.Get<std::vector<float>>("clip_actions_upper").empty() &&
        !this->params.Get<std::vector<float>>("clip_actions_lower").empty()) {
        return clamp(actions, this->params.Get<std::vector<float>>("clip_actions_lower"),
                     this->params.Get<std::vector<float>>("clip_actions_upper"));
    }
    return actions;
}

// ==================== 信号处理 + 主函数 ====================
volatile sig_atomic_t g_shutdown_requested = 0;
void signalHandler(int signum)
{
    std::cout << LOGGER::INFO << "Received signal " << signum << ", shutting down..." << std::endl;
    g_shutdown_requested = 1;
}

int main(int argc, char** argv)
{
    signal(SIGINT, signalHandler);       // Ctrl+C 安全退出
    RL_Real rl_sar(argc, argv);          // 创建对象（构造函数里启动线程）
    while (!g_shutdown_requested) { sleep(1); }
    std::cout << LOGGER::INFO << "Exiting..." << std::endl;
    return 0;
}