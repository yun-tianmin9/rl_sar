#pragma once

#include <array>          // ★ 新增：std::array
#include <string>
#include "rl_sdk.hpp"       // RL 基类（观测/推理/状态机等公共逻辑）
#include "loop.hpp"         // LoopFunc 定时线程
#include "im6014_motor.hpp" // 电机驱动
#include "imu_driver.hpp"   // IMU 驱动

/**
 * @brief 自定义四足机器人的真机部署类（IM6014 电机 + USB IMU）。
 *
 * 硬件：USB 转 4 路 RS485，每条腿一路（每路 3 个电机，ID 0/1/2 复用）。
 */
class RL_Real : public RL
{
public:
    RL_Real(int argc, char** argv);
    ~RL_Real();

private:
    // ---- 必须实现的 RL 接口 ----
    std::vector<float> Forward() override;
    void GetState(RobotState<float>* state) override;
    void SetCommand(const RobotCommand<float>* command) override;

    // ---- 两个主循环 ----
    void RunModel();
    void RobotControl();

    // ---- 硬件接口 ----
    static constexpr int kNumLegs = 4;        // ★ 4 条腿
    static constexpr int kMotorsPerLeg = 3;   // ★ 每条腿 3 个电机

   
    std::array<IM6014Motor, kNumLegs> motor_buses_;  // ★ 4 条总线，每条腿一个
    std::array<std::string, kNumLegs> motor_ports_;  // ★ 每条腿的串口设备名
    ImuDriver imu_;

    std::array<IM6014Motor::Feedback, kNumLegs * kMotorsPerLeg> motor_feedback_{};  // 每关节最近一次反馈

    float gear_ratio_ = 38.0f / 3.0f;   // 减速比（转子侧 / 关节侧）

    // ★ 关节 i -> (总线, 电机ID)：腿 = i/3，腿内电机 = i%3
    int legOfJoint(int joint)   const { return joint / kMotorsPerLeg; }
    int motorOfJoint(int joint) const { return joint % kMotorsPerLeg; }

    // ---- 三个后台线程 ----
    std::shared_ptr<LoopFunc> loop_keyboard;
    std::shared_ptr<LoopFunc> loop_control;
    std::shared_ptr<LoopFunc> loop_rl;
};