/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file rl_real_go2.hpp
 * @brief 宇树 Go2 / Go2-W 四足机器人的强化学习（RL）真机部署类声明。
 *
 * ---------------------------------------------------------------------------
 * 这个文件在整个项目中的角色：
 * ---------------------------------------------------------------------------
 * 本项目 (rl_sar) 是一套 "仿真训练 -> 真机部署" 的强化学习运动控制框架。
 * 训练阶段在仿真环境（Isaac Gym / MuJoCo）里训练出一个神经网络策略（policy），
 * 而本文件对应的类 RL_Real，负责把训练好的策略搬到真实的宇树 Go2 机器狗上运行。
 *
 * 具体地说，RL_Real 做了三件事：
 *   1. 与机器人通信：通过宇树 SDK 的 DDS 通道订阅机器人的状态（LowState，含 IMU、关节状态），
 *      并发布底层控制指令（LowCmd，含各关节的目标位置/速度/力矩/刚度/阻尼）。
 *   2. 状态机管理：借助 FSM（有限状态机）在 "被动模式 / 起身 / 趴下 / 运动" 之间切换，
 *      保证机器人能安全地启动、站立和停止。
 *   3. 策略推理：用固定频率的线程调用神经网络（Torch 或 ONNX），把观测输入换算成动作输出。
 *
 * 运行节奏（对应 .cpp 里启动的三个 LoopFunc 线程）：
 *   - loop_keyboard : 50ms 周期，处理键盘/手柄输入；
 *   - loop_control  : dt（如 2ms）周期，高频 PD 位置/力矩控制；
 *   - loop_rl       : dt * decimation 周期，低频神经网络推理（推理慢，故降低频率）。
 * ---------------------------------------------------------------------------
 */

// 头文件保护宏：防止同一个头文件被多次包含时重复定义。
#ifndef RL_REAL_GO2_HPP
#define RL_REAL_GO2_HPP

// 下面三个是编译期功能开关（默认注释掉 = 关闭）。取消注释即可启用对应功能：
// #define PLOT        // 启用 matplotlib 实时绘图，把关节目标/实际位置画出来（调试用）
// #define CSV_LOGGER  // 启用 CSV 日志，把力矩等数据写入 csv 文件供离线分析
// #define USE_ROS     // 启用 ROS1/ROS2 集成，可用 /cmd_vel 话题进行导航控制

// ---- 本项目自己的头文件 ----
#include "rl_sdk.hpp"              // RL 基类，定义了机器人状态/指令结构体、FSM 入口等公共设施
#include "observation_buffer.hpp"  // 观测历史缓冲区（存放多帧历史观测，供策略网络使用）
#include "inference_runtime.hpp"   // 神经网络推理运行时（封装 TorchScript / ONNX 两种后端）
#include "loop.hpp"                // LoopFunc：封装一个固定周期的后台线程（定时调用某个函数）
#include "fsm_go2.hpp"             // Go2 的 FSM 状态定义与工厂（被动/起身/趴下/运动四个状态）
#include "fsm_go2w.hpp"            // Go2-W（轮式版）的 FSM 状态定义与工厂

// ---- 宇树机器人 SDK 头文件 ----
#include <unitree/robot/channel/channel_publisher.hpp>   // DDS 通道发布者（用于下发 LowCmd 控制指令）
#include <unitree/robot/channel/channel_subscriber.hpp>  // DDS 通道订阅者（用于接收 LowState 状态）
#include <unitree/idl/go2/LowState_.hpp>                 // 机器人底层状态消息类型（IMU、电机状态等）
#include <unitree/idl/go2/LowCmd_.hpp>                   // 机器人底层控制指令消息类型
#include <unitree/idl/go2/WirelessController_.hpp>       // 无线遥控器（手柄）消息类型
#include <unitree/common/time/time_tool.hpp>             // 宇树公共时间工具
#include <unitree/common/thread/thread.hpp>              // 宇树公共线程工具
#include <unitree/robot/b2/motion_switcher/motion_switcher_client.hpp> // 运动模式切换客户端（切换/释放运动服务）
#include <csignal>  // C 信号处理（用于 Ctrl+C 安全退出）

// ---- ROS 集成（只有同时定义了 USE_ROS 和对应的 ROS 版本宏才编译）----
#if defined(USE_ROS1) && defined(USE_ROS)
#include <ros/ros.h>                  // ROS1 核心
#include <geometry_msgs/Twist.h>      // ROS1 的 Twist 消息（用于接收速度指令）
#elif defined(USE_ROS2) && defined(USE_ROS)
#include <rclcpp/rclcpp.hpp>          // ROS2 核心
#include <geometry_msgs/msg/twist.hpp>// ROS2 的 Twist 消息
#endif

// matplotlib-cpp：一个基于 Python matplotlib 的 C++ 轻量绘图库（仅在启用 PLOT 时真正使用）
#include "matplotlibcpp.h"
namespace plt = matplotlibcpp;  // 起别名 plt，之后可直接写 plt::plot(...)

// 引入宇树相关命名空间，后续写代码时可省略前缀。
using namespace unitree::common;
using namespace unitree::robot;
using namespace unitree::robot::b2;

// ---- DDS 通信话题名（channel 名）----
#define TOPIC_LOWCMD   "rt/lowcmd"              // 底层控制指令话题：向机器人发送电机指令
#define TOPIC_LOWSTATE "rt/lowstate"            // 底层状态话题：接收机器人的 IMU 与电机状态
#define TOPIC_JOYSTICK "rt/wirelesscontroller"  // 无线手柄话题：接收遥控器按键/摇杆状态

// ---- 宇树底层协议的 "停机" 哨兵值 ----
// 在宇树的 LowCmd 协议中，给某个电机填上这两个特殊值，表示"不对该电机做主动控制"，
// 电机会进入安全保持状态。这里先给全部 20 个电机填入停止值，再只对实际使用的关节写有效值。
constexpr double PosStopF = (2.146E+9f);  // 位置"停止"哨兵值
constexpr double VelStopF = (16000.0f);   // 速度"停止"哨兵值

/**
 * @brief 手柄按键的位域联合体（union）。
 *
 * 宇树无线手柄把 16 个按键状态打包成一个 uint16_t 整型下发（每个按键占 1 bit）。
 * 这个 union 让我们既能把它当"一个整数"(value) 使用，也能当"16 个独立的按键标志"
 * (components.XXX) 使用，两者共享同一块内存，互不冲突。
 *
 * 例如：components.A 表示 A 键是否按下（1 或 0），components.R1 表示右肩键 R1。
 * 多个按键组合（如 L1 + A）在 GetState() 里会被映射成对应的 Gamepad 组合键。
 */
typedef union
{
    struct  // 位域结构体：每个成员只占 1 bit，按位解析手柄按键
    {
        uint8_t R1 : 1;      // 右肩键 R1
        uint8_t L1 : 1;      // 左肩键 L1
        uint8_t start : 1;   // Start 键
        uint8_t select : 1;  // Select 键
        uint8_t R2 : 1;      // 右扳机 R2
        uint8_t L2 : 1;      // 左扳机 L2
        uint8_t F1 : 1;      // 左摇杆按下
        uint8_t F2 : 1;      // 右摇杆按下
        uint8_t A : 1;       // 按键 A
        uint8_t B : 1;       // 按键 B
        uint8_t X : 1;       // 按键 X
        uint8_t Y : 1;       // 按键 Y
        uint8_t up : 1;      // 十字键上
        uint8_t right : 1;   // 十字键右
        uint8_t down : 1;    // 十字键下
        uint8_t left : 1;    // 十字键左
    } components;
    uint16_t value;          // 同一块内存的整型视图
} xKeySwitchUnion;

/**
 * @brief RL 真机部署类：继承自 RL 基类，专门负责宇树 Go2 / Go2-W 机器狗。
 *
 * 它实现了 RL 基类要求的三条纯虚函数：
 *   - Forward()     : 跑一次神经网络前向推理，输出动作；
 *   - GetState()    : 从机器人底层读取状态，填进 RobotState 结构体；
 *   - SetCommand()  : 把计算好的控制指令写入机器人底层 LowCmd。
 *
 * 同时维护与机器人通信所需的各种 SDK 对象（发布者/订阅者/状态机/手柄），
 * 并组织三个后台线程（键盘、控制、推理）协调工作。
 */
class RL_Real : public RL
{
public:
    /**
     * @brief 构造函数。
     * @param argc 命令行参数个数
     * @param argv 命令行参数：argv[1] 为网卡名（如 eth0），argv[2] 可选为 "wheel" 表示轮式版
     *             注意：具体逻辑在 .cpp 中实现，会完成初始化 FSM、通信通道、启动线程等工作。
     */
    RL_Real(int argc, char **argv);
    ~RL_Real();  // 析构函数：停止所有后台线程，释放资源

#if defined(USE_ROS2) && defined(USE_ROS)
    std::shared_ptr<rclcpp::Node> ros2_node;  // ROS2 节点（用于订阅 /cmd_vel 速度话题）
#endif

private:
    // ==================== RL 相关函数 ====================
    // 以下三个是基类 RL 的纯虚函数，必须实现：
    std::vector<float> Forward() override;              // 神经网络前向推理：观测 -> 动作
    void GetState(RobotState<float> *state) override;   // 从机器人读取当前状态（IMU + 关节）
    void SetCommand(const RobotCommand<float> *command) override; // 将控制指令下发到机器人

    void RunModel();     // loop_rl 线程的执行体：组装观测、调用 Forward、把结果写入输出队列
    void RobotControl(); // loop_control 线程的执行体：GetState -> StateController -> SetCommand

    // ==================== 后台线程（LoopFunc）====================
    // LoopFunc 会把传入的成员函数按固定周期反复调用，每个对应一个独立线程。
    std::shared_ptr<LoopFunc> loop_keyboard; // 键盘/手柄输入线程（周期约 50ms）
    std::shared_ptr<LoopFunc> loop_control;  // 高频控制线程（周期 dt，如 2ms）
    std::shared_ptr<LoopFunc> loop_rl;       // 低频策略推理线程（周期 dt * decimation）
    std::shared_ptr<LoopFunc> loop_plot;     // 绘图线程（仅在启用 PLOT 时创建）

    // ==================== 绘图相关（仅 PLOT 宏启用时使用）====================
    const int plot_size = 100;   // 绘图缓冲区长度（保存最近 100 个采样点）
    std::vector<int> plot_t;     // 时间轴
    std::vector<std::vector<float>> plot_real_joint_pos;   // 各关节的实际位置
    std::vector<std::vector<float>> plot_target_joint_pos; // 各关节的目标位置
    void Plot();  // 绘图执行体：把实际/目标关节位置实时画出来

    // ==================== 宇树机器人接口 ====================
    void InitLowCmd();  // 初始化底层控制指令（全部电机填停止哨兵值，进入安全态）
    int QueryMotionStatus();  // 查询机器人当前运动服务是否处于激活状态
    std::string QueryServiceName(std::string form, std::string name); // 根据机型/模式返回运动服务名
    uint32_t Crc32Core(uint32_t *ptr, uint32_t len);  // 计算 LowCmd 的 CRC32 校验值（协议要求）
    void LowStateMessageHandler(const void *messages); // 底层状态回调：把收到的 LowState 存起来
    void JoystickHandler(const void *message);         // 手柄回调：把收到的按键状态存起来

    MotionSwitcherClient msc;  // 运动模式切换客户端：用于释放/切换宇树自带的运动服务

    // 宇树消息对象：保存最新收到的状态 / 要下发的指令 / 手柄状态
    unitree_go::msg::dds_::LowCmd_ unitree_low_command{};     // 待下发的底层指令
    unitree_go::msg::dds_::LowState_ unitree_low_state{};     // 最新收到的底层状态
    unitree_go::msg::dds_::WirelessController_ joystick{};    // 最新收到的手柄状态

    // DDS 通道发布者/订阅者指针
    ChannelPublisherPtr<unitree_go::msg::dds_::LowCmd_> lowcmd_publisher;       // 下发指令
    ChannelSubscriberPtr<unitree_go::msg::dds_::LowState_> lowstate_subscriber; // 订阅状态
    ChannelSubscriberPtr<unitree_go::msg::dds_::WirelessController_> joystick_subscriber; // 订阅手柄

    xKeySwitchUnion unitree_joy;  // 手柄按键（用 union 解析位域）

    // ==================== 其它 ====================
    // 经过关节映射（joint_mapping）重排后的关节位置/速度。
    // 机器人的物理关节顺序与策略网络期望的顺序可能不同，这里存放"按策略顺序"排好的数据。
    std::vector<float> mapped_joint_positions;
    std::vector<float> mapped_joint_velocities;

    // ==================== ROS 速度指令订阅 ====================
#if defined(USE_ROS1) && defined(USE_ROS)
    geometry_msgs::Twist cmd_vel;                        // 最新收到的 ROS1 速度指令
    ros::Subscriber cmd_vel_subscriber;                  // ROS1 订阅者
    void CmdvelCallback(const geometry_msgs::Twist::ConstPtr &msg);  // ROS1 速度回调
#elif defined(USE_ROS2) && defined(USE_ROS)
    geometry_msgs::msg::Twist cmd_vel;                   // 最新收到的 ROS2 速度指令
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_subscriber; // ROS2 订阅者
    void CmdvelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);            // ROS2 速度回调
#endif
};

#endif // RL_REAL_GO2_HPP
