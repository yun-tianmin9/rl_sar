/**
 * @file fsm.hpp
 * @brief 有限状态机（Finite State Machine, FSM）核心实现。
 *
 * ---------------------------------------------------------------------------
 * 这个文件在整个项目里的作用：
 * ---------------------------------------------------------------------------
 * 机器狗需要几种"运行模式"：被动（趴着不动）、起身、趴下、RL 运动。
 * 每种模式是一个"状态"，它们之间按按键/条件切换。FSM 就是管理这些状态的框架。
 *
 * 本文件定义了 4 样东西：
 *   1. FSMState   ：单个状态的抽象接口（Enter/Run/Exit/CheckChange 四个动作）
 *   2. FSM        ：状态机本体，负责运行当前状态、处理状态切换
 *   3. FSMFactory ：状态工厂接口（用工厂模式创建一组状态）
 *   4. FSMManager ：工厂管理器（单例，登记/查找各机型的工厂）
 *   5. REGISTER_FSM_FACTORY 宏：程序启动时自动注册工厂
 *
 * 核心概念：一个"状态"有 4 个关键动作——
 *   - Enter()      ：进入状态时执行一次（如初始化）
 *   - Run()        ：状态活跃期间，每个控制周期反复执行（主逻辑）
 *   - Exit()       ：离开状态时执行一次（如清理）
 *   - CheckChange()：每个周期询问"要不要切换到别的状态"，返回目标状态名
 * ---------------------------------------------------------------------------
 */

#ifndef FSM_CORE_HPP
#define FSM_CORE_HPP

#include <iostream>
#include <string>
#include <unordered_map>
#include <memory>
#include <vector>
#include "logger.hpp"

/**
 * @brief 状态抽象基类：定义了一个"状态"必须具备的接口。
 *
 * 具体状态（如 RLFSMStateGetUp）继承它并实现这 4 个虚函数。
 */
class FSMState
{
public:
    FSMState(std::string name) : state_name_(std::move(name)) {}  // 构造函数：保存状态名
    virtual ~FSMState() = default;

    virtual void Enter() = 0;   // 进入状态时调用一次
    virtual void Run() = 0;     // 状态活跃期间反复调用（主逻辑）
    virtual void Exit() = 0;    // 离开状态时调用一次

    // 默认实现：返回自身状态名（即"不切换"）。子类可重写，返回要切换到的状态名
    virtual std::string CheckChange() { return state_name_; }

    // 获取状态名
    const std::string &GetStateName() const { return state_name_; }

protected:
    std::string state_name_;  // 状态名
};

/**
 * @brief 有限状态机：管理多个状态，运行当前状态并处理切换。
 *
 * 内部维护：
 *   - states_          ：所有状态（名字 → 状态对象）的映射表
 *   - current_state_   ：当前状态
 *   - next_state_      ：将要切换到的状态
 *   - previous_state_  ：上一个状态
 *   - mode_            ：运行模式（NORMAL 正常运行 / CHANGE 正在切换）
 */
class FSM
{
public:
    // 构造函数：初始化为空状态、NORMAL 模式
    FSM() : current_state_(nullptr), next_state_(nullptr), previous_state_(nullptr), mode_(Mode::NORMAL) {}

    // 添加一个状态到映射表
    void AddState(std::shared_ptr<FSMState> state)
    {
        states_[state->GetStateName()] = state;
    }

    // 设置初始状态：设当前状态并立即执行其 Enter()
    void SetInitialState(const std::string &name)
    {
        current_state_ = states_.at(name);
        current_state_->Enter();
        next_state_ = current_state_;
        std::cout << LOGGER::INFO << "[FSM] Set initial state: " << name << std::endl;
    }

    // 请求切换到某状态（若存在且与当前不同，则标记为 CHANGE，真正切换在 Run() 里完成）
    void RequestStateChange(const std::string& state_name)
    {
        if (states_.find(state_name) == states_.end())
        {
            std::cout << LOGGER::ERROR << "[FSM] State '" << state_name << "' not found!" << std::endl;
            return;
        }

        if (current_state_ && current_state_->GetStateName() != state_name)
        {
            next_state_ = states_.at(state_name);
            mode_ = Mode::CHANGE;
            std::cout << std::endl << LOGGER::INFO << "[FSM] Request switch from " << current_state_->GetStateName() << " to " << next_state_->GetStateName() << std::endl;
        }
    }

    /**
     * @brief 运行状态机：每个控制周期调用一次。
     *
     * 两种模式：
     *   - NORMAL：执行当前状态的 Run()，然后 CheckChange() 决定是否要切换；
     *             若要切换，则标记为 CHANGE（真正切换在下一拍执行）。
     *   - CHANGE：执行"离开旧状态 Exit() → 进入新状态 Enter() → 新状态 Run()"。
     */
    void Run()
    {
        if (!current_state_)
            return;

        if (mode_ == Mode::NORMAL)
        {
            // ---- 正常运行 ----
            current_state_->Run();                      // 执行当前状态主逻辑
            std::string next = current_state_->CheckChange();  // 询问是否要切换
            if (next != current_state_->GetStateName()) // 要切换
            {
                mode_ = Mode::CHANGE;                   // 标记为切换模式
                next_state_ = states_.at(next);         // 记下目标状态
                std::cout << std::endl << LOGGER::NOTE << "[FSM] Switch from " << current_state_->GetStateName() << " to " << next_state_->GetStateName() << std::endl;
            }
        }
        else if (mode_ == Mode::CHANGE)
        {
            // ---- 执行切换 ----
            current_state_->Exit();          // ① 离开旧状态
            previous_state_ = current_state_;  // 记录"上一个状态"
            current_state_ = next_state_;      // ② 切到新状态
            auto expected_state = next_state_;  // 保存正要进入的状态
            current_state_->Enter();         // ③ 进入新状态（执行其 Enter）

            // 若 Enter() 里又请求了新的状态切换，则返回，留到下一周期处理
            if (mode_ == Mode::CHANGE && next_state_ != expected_state) {
                return;
            }

            mode_ = Mode::NORMAL;
            current_state_->Run();           // ④ 新状态立即执行一次 Run
        }
    }

    // 运行模式枚举
    enum class Mode
    {
        NORMAL,  // 正常运行
        CHANGE   // 正在切换状态
    };

    std::unordered_map<std::string, std::shared_ptr<FSMState>> states_;  // 所有状态（名字 → 对象）
    std::shared_ptr<FSMState> current_state_;   // 当前状态
    std::shared_ptr<FSMState> next_state_;      // 将要切换到的状态
    std::shared_ptr<FSMState> previous_state_;  // 上一个状态
    Mode mode_;                                 // 运行模式
};

/**
 * @brief 状态工厂接口：负责"按名字创建一组状态"。
 *
 * 每种机型（go2、a1、g1 等）实现一个自己的工厂，用于创建该机型的状态集合。
 */
class FSMFactory
{
public:
    virtual ~FSMFactory() = default;
    // 创建指定名字的状态（context 通常是 RL 对象的指针）
    virtual std::shared_ptr<FSMState> CreateState(void *context, const std::string &state_name) = 0;
    // 返回机型类型名（如 "go2"）
    virtual std::string GetType() const = 0;
    // 返回该机型支持的所有状态名
    virtual std::vector<std::string> GetSupportedStates() const = 0;
    // 返回初始状态名
    virtual std::string GetInitialState() const = 0;
};

/**
 * @brief 工厂管理器（单例）：统一登记和查找各机型的工厂。
 *
 * 程序启动时，各机型的工厂通过 REGISTER_FSM_FACTORY 宏自动注册进来；
 * 运行时根据机器人名（如 "go2"）查找对应工厂，创建该机型的状态机。
 */
class FSMManager
{
public:
    // 获取全局唯一实例（单例模式）
    static FSMManager &GetInstance()
    {
        static FSMManager instance;
        return instance;
    }

    // 登记一个工厂（按机型名索引）
    void RegisterFactory(std::shared_ptr<FSMFactory> factory)
    {
        if (factory)
        {
            std::string type = factory->GetType();
            factories_[type] = factory;
            std::cout << LOGGER::INFO << "[FSMManager] Registered type: " << type << std::endl;
        }
    }

    // 根据机型名创建一个完整的状态机（创建所有状态并设置初始状态）
    std::shared_ptr<FSM> CreateFSM(const std::string &type, void *context)
    {
        auto it = factories_.find(type);
        if (it == factories_.end())
        {
            std::cout << LOGGER::ERROR << "[FSMManager] Error: Unsupported type: " << type << std::endl;
            return nullptr;
        }
        auto factory = it->second;
        auto state_names = factory->GetSupportedStates();
        if (state_names.empty())
        {
            std::cout << LOGGER::ERROR << "[FSMManager] Error: No states registered for type: " << type << std::endl;
            return nullptr;
        }
        // 新建一个 FSM，逐个创建状态并加入
        auto fsm = std::make_shared<FSM>();
        for (const auto &state_name : state_names)
        {
            auto state = factory->CreateState(context, state_name);
            if (state)
                fsm->AddState(state);
        }
        fsm->SetInitialState(factory->GetInitialState());  // 设置初始状态
        std::cout << LOGGER::INFO << "[FSMManager] FSM created for type: " << type << std::endl;
        return fsm;
    }

    // 判断某机型是否已注册工厂
    bool IsTypeSupported(const std::string &type) const
    {
        return factories_.find(type) != factories_.end();
    }

    // 获取所有已注册的机型名
    std::vector<std::string> GetSupportedTypes() const
    {
        std::vector<std::string> types;
        for (const auto &pair : factories_)
            types.push_back(pair.first);
        return types;
    }

private:
    FSMManager() = default;  // 构造函数私有：保证只能通过 GetInstance 获取
    std::unordered_map<std::string, std::shared_ptr<FSMFactory>> factories_;  // 机型名 → 工厂
};

// 以下两个宏用于字符串拼接（把 x 和 y 拼成一个标识符）
#define CONCATENATE_DETAIL(x, y) x##y
#define CONCATENATE(x, y) CONCATENATE_DETAIL(x, y)

/**
 * @brief 自动注册工厂的宏。
 *
 * 用法：在某个 fsm_xxx.hpp 文件末尾写一行
 *       REGISTER_FSM_FACTORY(Go2FSMFactory, "RLFSMStatePassive")
 *
 * 展开后大致是：定义一个静态 bool 变量，其初始化是一个"立即执行的 lambda"，
 * 该 lambda 调用 FSMManager::GetInstance().RegisterFactory(...) 把工厂注册进去。
 * 因为静态变量在 main() 之前就初始化，所以工厂在程序启动时自动注册完成。
 *
 * 使用 __COUNTER__ 保证每次展开生成的变量名唯一（避免重复定义）。
 */
#define REGISTER_FSM_FACTORY(FactoryClass, initialStateName) \
    namespace { \
        const bool CONCATENATE(registered_fsm_factory_, __COUNTER__) = []() { \
            FSMManager::GetInstance().RegisterFactory(std::make_shared<FactoryClass>(initialStateName)); \
            return true; \
        }(); \
    }

#endif // FSM_CORE_HPP
