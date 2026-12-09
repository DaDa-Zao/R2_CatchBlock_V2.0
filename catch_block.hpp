#pragma once
#include "System.hpp"
#include "catch_block_driver.hpp"

struct CatchBlockAction4Settings
{
  float lift_code;
  float PitchFinalPos_rad;
  int32_t PitchStartRaise_code;
  int32_t ClampStartRelax_code;
  int32_t FeedPosSum_code;
  float grip_current_a;
  float feed_grip_current_a;
};

struct CatchBlockFeedWhileRelaxSettings
{
  int32_t clamp_start_relax; // 皮带启动前的单侧张开距离，计入最大张开量。
  int32_t feed_sum_code; // 双侧各自的正行程，单位转子 code。
  int32_t clamp_max_relax; // 单侧最大张开距离，单位转子 code。
  float k; // 单侧开合 code / 输送 code。
  int8_t direction; // +1 往外输送，-1 往内输送。
  float left_clamp_current_threshold_a; // 左侧收拢电流上沿，单位 A。
  float right_clamp_current_threshold_a; // 右侧收拢电流上沿，单位 A。
  float clamp_current_relax_gain; // 每超出电流上沿 1 A 对应的额外张开量，单位 code/A。
};

class CatchBlock final : public Application
{
  SINGLETON(CatchBlock) : Application("CatchBlock") {}
  APPLICATION_OVERRIDE
public:
  static volatile CatchBlockDebug debug; // Keil Watch 的八轴目标、使能与反馈。
  /** @brief 接收 Keil 的动作组指令。 @note 仅由 StateCore 任务调用，等待时挂起该任务。 */
  void ProcessDebugCommand();
  /** @brief 顺序执行双向输送与开合联动。 @note 由动作任务在轴使能且开合回零后调用，到位返回 true。 */
  bool FeedWhileRelax(const CatchBlockFeedWhileRelaxSettings &settings);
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
