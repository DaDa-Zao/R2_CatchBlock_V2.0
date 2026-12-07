#pragma once
#include "System.hpp"
#include "catch_block_driver.hpp"
class CatchBlock final : public Application
{
  SINGLETON(CatchBlock) : Application("CatchBlock") {}
  APPLICATION_OVERRIDE
public:
  static volatile CatchBlockDebug debug; // Keil Watch 的八轴目标、使能与反馈。
  /** @brief 接收 Keil 的动作组指令。 @note 仅由 StateCore 任务调用，等待时挂起该任务。 */
  void ProcessDebugCommand();
private:
  /** @brief 顺序执行取块动作组 1。 @note App 和 Control 任务在等待期间继续运行。 */
  void RunAction1();
  /** @brief 执行动作组 2。 @note 通过自动夹紧后输送。 */
  void RunAction2();
  /** @brief 执行动作组 3。 @note 通过开合位置步进后输送。 */
  void RunAction3();
  /** @brief 顺序执行双带出料。 @note 等待实测行程和到位反馈，可通过总失能中止。 */
  void RunAction4();
  /**
   * @brief 执行动作组 2 和 3 共用的俯仰、使能、开合和输送时序。
   * @note 等待期间可通过总失能结束动作组。
   * @param use_clamp_step 为 true 时执行动作组 3，为 false 时执行动作组 2。
   */
  void RunClampAndFeed(bool use_clamp_step);
  CatchBlockDriver driver_;
  uint8_t previous_command_ = 0;
};
/** @brief 注册取块机构应用。 @note 主框架在启动调度前调用。 */
bool CatchBlock_Register();
