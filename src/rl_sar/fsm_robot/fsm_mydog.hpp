/*
 * Copyright (c) 2024-2025 Ziqi Fan
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file fsm_mydog.hpp
 * @brief 宇树 mydog 机器人的 FSM 状态定义与工厂。
 *
 * 定义了 mydog 的 4 个运行状态（对应状态机的 4 种模式）：
 *   1. RLFSMStatePassive     ：被动（趴着不动，电机只加阻尼，安全兜底态）
 *   2. RLFSMStateGetUp       ：起身（插值从趴姿到站姿）
 *   3. RLFSMStateGetDown     ：趴下（插值从站姿到趴姿）
 *   4. RLFSMStateRLLocomotion：RL 运动（跑神经网络策略，核心状态）
 *
 * 每个状态继承自 RLFSMState（最终继承 FSMState），实现 4 个虚函数：
 *   Enter() / Run() / Exit() / CheckChange()
 *
 * 文件末尾还定义了 MyDogFSMFactory（工厂）并用 REGISTER_FSM_FACTORY 自动注册。
 */

#ifndef MYDOG_FSM_HPP
#define MYDOG_FSM_HPP

#include "fsm.hpp"
#include "rl_sdk.hpp"

namespace mydog_fsm
{

/**
 * @brief 被动状态：机器人趴着不动，电机只加阻尼（不施加主动力）。
 *
 * 这是"安全兜底态"——开机初始状态、以及任何异常时退回的状态。
 * 在这个状态下机器人不会自己动，可以安全地拿起/放下。
 */
class RLFSMStatePassive : public RLFSMState
{
public:
    RLFSMStatePassive(RL *rl) : RLFSMState(*rl, "RLFSMStatePassive") {}

    // 进入被动状态：提示用户按 0 键（键盘）或 A 键（手柄）起身
    void Enter() override
    {
        std::cout << LOGGER::NOTE << "Entered passive mode. Press '0' (Keyboard) or 'A' (Gamepad) to switch to RLFSMStateGetUp." << std::endl;
    }

    // 每个控制周期执行：给所有关节"零力矩 + 阻尼"，让机器人软软地趴着
    void Run() override
    {
        for (int i = 0; i < rl.params.Get<int>("num_of_dofs"); ++i)
        {
            // fsm_command->motor_command.q[i] = fsm_state->motor_state.q[i];  // 被注释：不设位置目标
            fsm_command->motor_command.dq[i] = 0;    // 目标速度 0
            fsm_command->motor_command.kp[i] = 0;    // 刚度 0（不拉回位置）
            fsm_command->motor_command.kd[i] = 8;    // 阻尼 8（提供阻力，关节变"软"）
            fsm_command->motor_command.tau[i] = 0;   // 前馈力矩 0
        }
    }

    void Exit() override {}

    // 检查是否切换状态：按 0 键（键盘）或 A 键（手柄）→ 起身
    std::string CheckChange() override
    {
        if (rl.control.current_keyboard == Input::Keyboard::Num0 || rl.control.current_gamepad == Input::Gamepad::A)
        {
            return "RLFSMStateGetUp";
        }
        return state_name_;
    }
};

/**
 * @brief 起身状态：通过关节插值，让机器人从趴姿平滑站起。
 *
 * 关键成员：
 *   - percent_pre_getup ：第一阶段（先到预备位姿）的插值进度
 *   - percent_getup     ：第二阶段（到站立位姿）的插值进度
 *   - pre_running_pos   ：预备位姿（4 条腿先收到一个中间姿势）
 *   - stand_from_passive：是否从被动状态起身（决定是否走"两段式"插值）
 */
class RLFSMStateGetUp : public RLFSMState
{
public:
    RLFSMStateGetUp(RL *rl) : RLFSMState(*rl, "RLFSMStateGetUp") {}

    float percent_pre_getup = 0.0f;   // 第一阶段插值进度
    float percent_getup = 0.0f;       // 第二阶段插值进度
    std::vector<float> pre_running_pos = {
        0.00, 1.36, -2.65,
        0.00, 1.36, -2.65,
        0.00, 1.36, -2.65,
        0.00, 1.36, -2.65,
    };                                 // 预备位姿（每条腿相同的中间姿势）
    bool stand_from_passive = true;    // 是否从被动状态起身

    // 进入起身状态：重置插值进度，记录起始状态
    void Enter() override
    {
        percent_pre_getup = 0.0f;
        percent_getup = 0.0f;
        // 判断上一个状态是不是"被动"：是则走两段式插值（先到预备位姿，再到站姿）
        if (rl.fsm.previous_state_->GetStateName() == "RLFSMStatePassive")
        {
            stand_from_passive = true;
        }
        else
        {
            stand_from_passive = false;
        }
        rl.now_state = *fsm_state;    // 记录当前状态作为插值起点
        rl.start_state = rl.now_state;
    }

    // 每个控制周期执行：分两段插值，让关节从当前位姿平滑过渡到站立位姿
    void Run() override
    {
        if(stand_from_passive)
        {
            // 两段式：先到预备位姿（1秒），再到默认站立位姿（2秒）
            if (Interpolate(percent_pre_getup, rl.now_state.motor_state.q, pre_running_pos, 1.0f, "Pre Getting up", true)) return;
            if (Interpolate(percent_getup, pre_running_pos, rl.params.Get<std::vector<float>>("default_dof_pos"), 2.0f, "Getting up", true)) return;
        }
        else
        {
            // 一段式：直接从当前位姿到站立位姿（1秒）
            if (Interpolate(percent_getup, rl.now_state.motor_state.q, rl.params.Get<std::vector<float>>("default_dof_pos"), 1.0f, "Getting up", true)) return;
        }
    }

    void Exit() override {}

    // 检查是否切换状态
    std::string CheckChange() override
    {
        // 按 P 键（键盘）或 LB_X（手柄）→ 回被动（取消起身）
        if (rl.control.current_keyboard == Input::Keyboard::P || rl.control.current_gamepad == Input::Gamepad::LB_X)
        {
            return "RLFSMStatePassive";
        }
        // 起身完成后，再根据按键决定去"运动"还是"趴下"
        if (percent_getup >= 1.0f)
        {
            if (rl.control.current_keyboard == Input::Keyboard::Num1 || rl.control.current_gamepad == Input::Gamepad::RB_DPadUp)
            {
                return "RLFSMStateRLLocomotion";   // 1 键 / RB_DPadUp → 开始运动
            }
            else if (rl.control.current_keyboard == Input::Keyboard::Num9 || rl.control.current_gamepad == Input::Gamepad::B)
            {
                return "RLFSMStateGetDown";        // 9 键 / B → 趴下
            }
        }
        return state_name_;   // 其它情况保持当前状态
    }
};

/**
 * @brief 趴下状态：通过关节插值，让机器人从站姿平滑趴下。
 */
class RLFSMStateGetDown : public RLFSMState
{
public:
    RLFSMStateGetDown(RL *rl) : RLFSMState(*rl, "RLFSMStateGetDown") {}

    float percent_getdown = 0.0f;   // 趴下插值进度

    // 进入趴下状态：重置进度，记录当前状态作为插值起点
    void Enter() override
    {
        percent_getdown = 0.0f;
        rl.now_state = *fsm_state;
    }

    // 每个控制周期执行：从当前位姿插值回"起始状态"（即站起前的趴姿），2秒完成
    void Run() override
    {
        Interpolate(percent_getdown, rl.now_state.motor_state.q, rl.start_state.motor_state.q, 2.0f, "Getting down", true);
    }

    void Exit() override {}

    // 检查是否切换状态
    std::string CheckChange() override
    {
        // 按 P / LB_X，或趴下完成 → 回被动
        if (rl.control.current_keyboard == Input::Keyboard::P || rl.control.current_gamepad == Input::Gamepad::LB_X || percent_getdown >= 1.0f)
        {
            return "RLFSMStatePassive";
        }
        // 趴下过程中按 0 / A → 重新起身
        else if (rl.control.current_keyboard == Input::Keyboard::Num0 || rl.control.current_gamepad == Input::Gamepad::A)
        {
            return "RLFSMStateGetUp";
        }
        return state_name_;
    }
};

/**
 * @brief RL 运动状态：跑神经网络策略，让机器人自主行走。这是核心状态。
 *
 * 进入时（Enter）会初始化 RL（读配置 + 加载模型）；
 * 运行时（Run）每个周期调 RLControl() 从队列取策略输出并执行。
 */
class RLFSMStateRLLocomotion : public RLFSMState
{
public:
    RLFSMStateRLLocomotion(RL *rl) : RLFSMState(*rl, "RLFSMStateRLLocomotion") {}

    float percent_transition = 0.0f;   // 过渡进度（从默认位姿到策略位姿，当前未启用）

    // 进入运动状态：初始化 RL 策略（读配置 + 加载神经网络模型）
    void Enter() override
    {
        percent_transition = 0.0f;
        rl.episode_length_buf = 0;   // episode 计数清零

        // 读取策略配置：策略名为 "himloco"
        rl.config_name = "himloco";
        std::string robot_config_path = rl.robot_name + "/" + rl.config_name;  // 如 "mydog/himloco"
        try
        {
            rl.InitRL(robot_config_path);   // 读配置、加载模型
            rl.now_state = *fsm_state;
        }
        catch (const std::exception& e)
        {
            // 初始化失败：退回被动状态
            std::cout << LOGGER::ERROR << "InitRL() failed: " << e.what() << std::endl;
            rl.rl_init_done = false;
            rl.fsm.RequestStateChange("RLFSMStatePassive");
        }
    }

    // 每个控制周期执行：执行 RL 策略输出
    void Run() override
    {
        // 位置过渡：从上一个默认位姿到当前默认位姿（当前被注释掉，未启用）
        // if (Interpolate(percent_transition, rl.now_state.motor_state.q, rl.params.Get<std::vector<float>>("default_dof_pos"), 0.5f, "Policy transition", true)) return;

        if (!rl.rl_init_done) rl.rl_init_done = true;   // 标记 RL 已初始化

        // 打印实时状态栏（当前策略名、速度指令 x/y/yaw）
        std::cout << "\r\033[K" << std::flush << LOGGER::INFO << "RL Controller [" << rl.config_name << "] x:" << rl.control.x << " y:" << rl.control.y << " yaw:" << rl.control.yaw << std::flush;
        RLControl();   // 从队列取策略输出并执行（核心！）
    }

    // 离开运动状态：标记 RL 未初始化（下次进入会重新加载）
    void Exit() override
    {
        rl.rl_init_done = false;
    }

    // 检查是否切换状态
    std::string CheckChange() override
    {
        // P / LB_X → 回被动
        if (rl.control.current_keyboard == Input::Keyboard::P || rl.control.current_gamepad == Input::Gamepad::LB_X)
        {
            return "RLFSMStatePassive";
        }
        // 9 / B → 趴下
        else if (rl.control.current_keyboard == Input::Keyboard::Num9 || rl.control.current_gamepad == Input::Gamepad::B)
        {
            return "RLFSMStateGetDown";
        }
        // 0 / A → 起身
        else if (rl.control.current_keyboard == Input::Keyboard::Num0 || rl.control.current_gamepad == Input::Gamepad::A)
        {
            return "RLFSMStateGetUp";
        }
        // 1 / RB_DPadUp → 保持运动（重新进入，会重新 InitRL）
        else if (rl.control.current_keyboard == Input::Keyboard::Num1 || rl.control.current_gamepad == Input::Gamepad::RB_DPadUp)
        {
            return "RLFSMStateRLLocomotion";
        }
        return state_name_;
    }
};

} // namespace mydog_fsm

/**
 * @brief mydog 状态工厂：根据状态名创建对应的状态对象。
 *
 * 被 FSMManager 调用来构建 mydog 的状态机。
 */
class MyDogFSMFactory : public FSMFactory
{
public:
    MyDogFSMFactory(const std::string& initial) : initial_state_(initial) {}

    // 根据状态名创建状态对象（context 是 RL 对象指针）
    std::shared_ptr<FSMState> CreateState(void *context, const std::string &state_name) override
    {
        RL *rl = static_cast<RL *>(context);   // 把 context 转回 RL*
        if (state_name == "RLFSMStatePassive")
            return std::make_shared<mydog_fsm::RLFSMStatePassive>(rl);
        else if (state_name == "RLFSMStateGetUp")
            return std::make_shared<mydog_fsm::RLFSMStateGetUp>(rl);
        else if (state_name == "RLFSMStateGetDown")
            return std::make_shared<mydog_fsm::RLFSMStateGetDown>(rl);
        else if (state_name == "RLFSMStateRLLocomotion")
            return std::make_shared<mydog_fsm::RLFSMStateRLLocomotion>(rl);
        return nullptr;
    }

    // 返回机型类型名
    std::string GetType() const override { return "mydog"; }

    // 返回支持的所有状态名
    std::vector<std::string> GetSupportedStates() const override
    {
        return {
            "RLFSMStatePassive",
            "RLFSMStateGetUp",
            "RLFSMStateGetDown",
            "RLFSMStateRLLocomotion"
        };
    }

    // 返回初始状态名
    std::string GetInitialState() const override { return initial_state_; }
private:
    std::string initial_state_;   // 初始状态名
};

// 自动注册 mydog 工厂：程序启动时把 MyDogFSMFactory 登记进 FSMManager
REGISTER_FSM_FACTORY(MyDogFSMFactory, "RLFSMStatePassive")

#endif // MYDOG_FSM_HPP
