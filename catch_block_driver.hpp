#pragma once

#include "motor_dji.hpp"
#include "motor_dm_driver.hpp"

struct CatchBlockMotor
{
  constexpr CatchBlockMotor(int8_t sign) : direction(sign) {}
  int8_t direction; // +1 同电机坐标，-1 反向。
  bool enable_flag = false;
};

struct CatchBlockM2006
{
  constexpr CatchBlockM2006(CatchBlockMotor settings) : motor(settings) {}
  CatchBlockMotor motor;
  float position = 0.0f; // 升降为绝对位置，开合为单次相对步进，单位为转子 code。
  int32_t position_code = 0; // 实测位置，机构方向，开合回零后以全开端为 0。
  float current_a = 0.0f; // 电调反馈电流，保留反馈字符号。
};

struct CatchBlockFeed
{
  constexpr CatchBlockFeed(CatchBlockMotor settings) : motor(settings) {}
  CatchBlockMotor motor;
  float position = 0.0f; // 单次相对步进，单位为转子 code，机构方向。
  int32_t position_code = 0; // 实测多圈位置，单位为转子 code，机构方向。
  int32_t speed_rpm = 0; // 实测转子转速，机构方向。
  float current_a = 0.0f; // 电调反馈电流，保留反馈字符号。
};

struct CatchBlockJ4310
{
  struct PosVel
  {
    float target_rad;
    float speed_rad_s; // 位置速度模式的速度上限，输出轴侧。
  };
  constexpr CatchBlockJ4310(CatchBlockMotor settings, PosVel command)
    : motor(settings), pos_vel(command)
  {
  }
  CatchBlockMotor motor;
  PosVel pos_vel;
  float rad = 0.0f; // 实测俯仰角，机构方向。
  bool set_zero = false; // 写 1 请求将当前位置标定为零点。
};

struct CatchBlockClampGripFeedback
{
  float z3_rad_s2 = 0.0f; // 最近一次闭合探测的 ESO 扰动，保留符号。
};

struct CatchBlockPairTargets
{
  struct Position
  {
    float position = 0.0f; // 单位为转子 code。
  };
  struct Clamp
  {
    float position = 0.0f; // 相对步进，单位为转子 code。
    bool set_zero = false; // 写 1 请求左右开合轴重新回零。
    bool grip = false; // 写 1 提交一次夹紧指令，接收后清零。
    CatchBlockClampGripFeedback left_grip;
    CatchBlockClampGripFeedback right_grip;
  };
  struct Pitch
  {
    constexpr Pitch(float speed_rad_s) : pos_vel{0.0f, speed_rad_s} {}
    CatchBlockJ4310::PosVel pos_vel;
  };

  Position lift; // 绝对位置。
  Clamp clamp;
  Position feed; // 左右轴各自从实测位置走相同的相对步进。
  Pitch pitch;
};

struct CatchBlockAction4Settings
{
  float lift_code = 590000.0f; // 送料时固定的升降高度，最低点为 0 code。
  float PitchFinalPos_rad = 0.7f; // 送料时俯仰最终要到的角度，单位 rad。
  // 下面三个行程都从皮带开始送料的位置算起，单位 code。
  int32_t PitchStartRaise_code = 100000; // 送到这里开始抬出口。
  int32_t ClampStartRelax_code = 800000; // 送到这里减小夹持电流上限，保持当前开度。
  int32_t FeedPosSum_code = 1000000; // 这一趟总共送多远。
  float grip_current_a = 2.0f; // 正常夹住物块用的电流，单位 A。
  float feed_grip_current_a = 1.0f; // 末段轻夹物块用的电流，单位 A。
};

struct CatchBlockPairEnable
{
  // -1 空闲，0 提交失能，1 提交使能。
  int8_t lift = -1;
  int8_t clamp = -1;
  int8_t feed = -1;
  int8_t pitch = -1;
};

struct CatchBlockDebug
{
  bool enable_all; // 写 1 一次性请求使能八轴。
  bool disable_all; // 为 1 时保持八轴失能。
  CatchBlockPairTargets send_to_both;
  CatchBlockPairEnable enable_both;
  CatchBlockM2006 left_lift, right_lift, left_clamp, right_clamp;
  CatchBlockFeed left_feed, right_feed;
  CatchBlockJ4310 left_pitch, right_pitch;
  uint8_t command; // Keil 从 0 写 1 至 4 触发对应动作组，固件不清零。
  CatchBlockAction4Settings action4;
};

class CatchBlockDriver
{
public:
  struct PitchSpeedSettings
  {
    float acceleration_rad_s2;
    float cruise_rad_s;
    float brake_start_rad;
  };

  struct ClampHomingSettings
  {
    uint32_t startup_ticks; // 慢速起步和禁止判限位的拍数。
    int32_t slow_step_code; // 起步时每拍向全开端增加的距离，单位为转子 code。
    int32_t fast_step_code; // 起步结束后每拍向全开端增加的距离，单位为转子 code。
    float z3_threshold_rad_s2;
    uint32_t contact_ticks; // 连续超阈值多少拍后确认。
  };

  struct ClampGripSettings
  {
    uint32_t startup_ticks; // 慢速起步和禁止确认夹紧的拍数，每拍 5 ms。
    int32_t slow_step_code; // 起步向闭合端推进的转子 code/拍。
    int32_t fast_step_code; // 正常探测的转子 code/拍。
    float z3_threshold_rad_s2;
    uint32_t contact_ticks; // 连续超阈值的确认拍数。
    float hold_current_a; // 夹紧确认后的闭合电流幅值。
    int32_t close_limit_code; // 单侧自动闭合上限，相对全开零点，单位为转子 code。
  };

  /** @brief 注册八轴 CAN 驱动。 @note 由应用在启动调度前调用。 */
  void Init(volatile CatchBlockDebug &debug, const PitchSpeedSettings &pitch_speed,
            const ClampHomingSettings &left_clamp_homing,
            const ClampHomingSettings &right_clamp_homing,
            const ClampGripSettings &left_clamp_grip,
            const ClampGripSettings &right_clamp_grip);
  /** @brief 按 CAN ID 取 M2006 控制器。 @note C610 ID 范围为 1–6。 */
  MotorDJI &M2006Motor(uint8_t id) { return m2006_[id - 1].Motor(); }
  /** @brief 开始 C610 反馈观测。 @note Start 配置完成后调用。 */
  void StartObservation();
  /** @brief 处理总使能并交替更新左右俯仰。 @note 应用每 5 ms 调用一次。 */
  void RunPitch(volatile CatchBlockDebug &debug);
  /** @brief 启动动作组准备。 @note 停住升降和输送，回零开合并设置起始俯仰。 */
  void PrepareAction(volatile CatchBlockDebug &debug, float pitch_rad, float grip_current_a);
  /** @brief 停止动作组运动。 @note 由各轴所在的任务应用停止请求。 */
  void StopAction(volatile CatchBlockDebug &debug);
  /** @brief 设置动作中的双侧俯仰角。 @note 保留 Keil 中设定的起始角。 */
  void SetActionPitch(volatile CatchBlockDebug &debug, float target_rad);
  /** @brief 设置双侧输送绝对目标。 @note 目标使用机构坐标，单位转子 code。 */
  void MoveFeedTo(float left_code, float right_code);
  /** @brief 设定动作保夹电流或送料时的保夹限流。 @note 0 恢复启动配置。 */
  void SetGripCurrent(float current_a) { action_.grip_current_a = current_a; }
  /** @brief 保持两侧当前开度。 @note 开合驱动处理后清除请求。 */
  void HoldCurrentClampOpening() { action_.hold_opening = true; }
  /** @brief 查询开度保持请求是否处理完毕。 @note 由动作任务等待。 */
  bool ClampOpeningHeld() const { return !action_.hold_opening; }
  /** @brief 查询八轴是否就绪。 @note 各控制任务发布反馈。 */
  bool AxesReady() const;
  /** @brief 查询准备动作是否执行完毕。 @note 包括开合回零和升降、输送停止请求。 */
  bool ActionPrepared() const;
  /** @brief 查询两侧夹紧是否已确认。 @note 送料固定开度时仍保留夹紧确认。 */
  bool ClampsHolding() const;

private:
  // 动作任务写入，Control 消费 M2006 请求，App 消费俯仰请求。
  struct ActionCommands
  {
    float grip_current_a = 0.0f;
    float left_feed_code = 0.0f;
    float right_feed_code = 0.0f;
    bool move_feed = false;
    bool hold_lift = false;
    bool hold_clamp = false;
    bool hold_feed = false;
    bool hold_pitch = false;
    bool hold_opening = false;
  };

  class M2006
  {
  public:
    struct Signals
    {
      Signals() = default;
      Signals(volatile CatchBlockM2006 &axis, bool use_relative_position = false)
        : settings(&axis.motor), target(&axis.position), current(&axis.current_a),
          feedback(&axis.position_code), relative_position(use_relative_position)
      {
      }
      Signals(volatile CatchBlockFeed &axis)
        : settings(&axis.motor), target(&axis.position), current(&axis.current_a),
          feedback(&axis.position_code), feed(&axis)
      {
      }

      volatile CatchBlockMotor *settings = nullptr;
      volatile float *target = nullptr;
      volatile float *current = nullptr;
      volatile int32_t *feedback = nullptr;
      volatile CatchBlockFeed *feed = nullptr;
      bool relative_position = false;
    };

    void Init(uint8_t id, Signals signals, const volatile bool &disable_all, volatile ActionCommands &action,
              M2006 *right = nullptr, volatile int8_t *enable_both = nullptr,
              volatile float *pair_target = nullptr);
    /** @brief 设置开合轴回零参数。 @note 启动 C610 控制任务前调用。 */
    void ConfigureClampHoming(const ClampHomingSettings &settings);
    /** @brief 绑定夹紧参数、组命令和本轴反馈。 @note 启动 C610 控制任务前调用。 */
    void ConfigureClampGrip(const ClampGripSettings &settings, volatile CatchBlockClampGripFeedback &feedback,
                            volatile CatchBlockPairTargets::Clamp &pair);
    /** @brief 绑定送料时需要限制继续收拢的开合轴。 @note 控制任务启动前调用。 */
    void BindFeedClamps(M2006 &left, M2006 &right);
    MotorDJI &Motor() { return motor_; }
    void StartObservation() { resetting_adrc_ = false; }
    bool Ready() const { return ready_; }
    bool Homed() const { return clamp_origined_; }
    bool Holding() const { return clamp_holding_; }

  private:
    void ApplyPairCommands(bool disable_all);
    /** @brief 应用成组相对步进、绝对送料和停止请求。 @note 由左输送轴控制回调调用。 */
    void ApplyFeedCommands();
    /** @brief 停止当前轴的位置运动。 @note 只在控制任务内重置位置目标。 */
    void HoldCurrentPosition();
    /** @brief 请求从实测位置重新回零。 @note 在控制任务中调用，清除待执行的开合步进。 */
    void RequestClampHoming();
    /** @brief 用 ADRC 扰动观测寻找全开原点。 @note 回零期间每 5 ms 调用一次。 */
    void GetClampOrigin();
    /** @brief 向闭合端探测并确认夹紧。 @note 闭合期间每 5 ms 调用，会下发位置目标。 */
    bool IsClamped();
    /** @brief 从实测位置开始夹紧。 @note 已使能且归零的开合轴在控制任务中响应。 */
    void RequestClampGrip();
    /** @brief 退出电流保夹并保持当前开度。 @note 控制任务在两轴就绪后调用。 */
    void HoldClampOpening();
    /** @brief 送料开始时限制夹爪继续收拢的距离。 @note 已夹紧时保留电流保夹。 */
    void LimitGripForFeed();
    /** @brief 获取保夹电流或固定开度的限流值。 @note 单位 A。 */
    float GripCurrent() const;
    /** @brief 停止回零或开合位置运动。 @note 已确认夹紧时保留保夹输出。 */
    void StopClampMotion();
    /** @brief 更新夹紧探测及闭合限位。 @note 未到限位且确认夹紧时返回 true。 */
    bool RunClampGrip(int32_t position_code);
    /** @brief 将闭环目标和观测器重置到当前位置。 @note 重置时暂停该轴的中断观测。 */
    void ResetControl();
    static void Decode(void *context);
    static int16_t Control(void *context);
    MotorDJI motor_;
    Signals signals_{};
    const volatile bool *disable_all_ = nullptr;
    volatile ActionCommands *action_ = nullptr;
    M2006 *right_ = nullptr;
    M2006 *left_clamp_ = nullptr;
    M2006 *right_clamp_ = nullptr;
    volatile float *pair_target_ = nullptr;
    float last_pair_target_ = 0.0f;
    volatile int8_t *enable_both_ = nullptr;
    volatile bool resetting_adrc_ = true;
    ClampHomingSettings clamp_homing_settings_{};
    bool clamp_homing_configured_ = false;
    float feed_target_code_ = 0.0f;
    bool feed_target_pending_ = false;
    bool clamp_restart_requested_ = false;
    uint32_t clamp_probe_ticks_ = 0; // 本次回零函数已执行的总拍数。
    int32_t clamp_probe_code_ = 0; // 机构方向，负值向全开端移动。
    uint32_t clamp_probe_count_ = 0; // z3 连续超阈值的拍数。
    uint32_t last_clamp_probe_ms_ = 0;
    volatile bool ready_ = false;
    volatile bool clamp_origined_ = false;
    volatile bool clamp_holding_ = false;
    int32_t clamp_origin_code_ = 0; // 全开时的电机原始多圈位置。
    int32_t clamp_feed_limit_code_ = 0; // 本次保夹可收拢到的位置，相对全开原点。
    ClampGripSettings clamp_grip_settings_{};
    volatile CatchBlockPairTargets::Clamp *clamp_pair_ = nullptr;
    volatile CatchBlockClampGripFeedback *clamp_grip_feedback_ = nullptr;
    uint32_t last_clamp_grip_probe_ms_ = 0;
    uint32_t clamp_grip_ticks_ = 0; // 本次闭合探测总拍数，0 表示尚未开始。
    uint32_t clamp_contact_ticks_ = 0; // z3 连续超阈值拍数。
    float clamp_grip_target_code_ = 0.0f; // 机构方向，相对全开零点。
  };

  class J4310
  {
  public:
    void Init(uint8_t id, const PitchSpeedSettings &pitch_speed);
    void Run(volatile CatchBlockJ4310 &debug, bool disable_all);
    bool Ready() const { return ready_; }
  private:
    bool Send(uint8_t *data) const;
    MotorDM_Driver driver_;
    uint32_t last_send_ms_ = 0;
    uint32_t last_speed_send_ms_ = 0;
    float last_rad_s_ = 0.0f;
    PitchSpeedSettings pitch_speed_{};
    bool enabled_ = false;
    bool zero_settling_ = false;
    volatile bool ready_ = false;
  };

  volatile ActionCommands action_{};
  M2006 m2006_[6];
  J4310 j4310_[2];
  CatchBlockJ4310::PosVel last_pitch_group_target_{};
  bool right_pitch_slot_ = false;
};
