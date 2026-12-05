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
  float target_rpm = 0.0f; // 目标转子转速，机构方向。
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

struct CatchBlockPairTargets
{
  struct Position
  {
    float position = 0.0f; // 开合相对步进，单位为转子 code。
  };
  struct Lift
  {
    float position = 0.0f; // 双轴普通绝对目标，单位为转子 code。
    bool sync_to_top = false; // 写 1 请求同步上升至各自最高工作点。
  };
  struct Speed
  {
    float target_rpm = 0.0f;
  };
  struct Pitch
  {
    constexpr Pitch(float speed_rad_s) : pos_vel{0.0f, speed_rad_s} {}
    CatchBlockJ4310::PosVel pos_vel;
  };

  Lift lift;
  Position clamp;
  Speed feed;
  Pitch pitch;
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

  struct LiftSyncSettings
  {
    float left_top_code;
    float right_top_code;
    float max_speed_code_s;
    float acceleration_code_s2;
    float lag_slowdown_code;
    float lag_stop_code;
    float arrival_tolerance_code;
    float arrival_speed_rpm;
  };

  struct ClampHomingSettings
  {
    uint32_t startup_ticks; // 慢速起步和禁止判限位的拍数。
    int32_t slow_step_code; // 起步时每拍向全开端增加的距离，单位为转子 code。
    int32_t fast_step_code; // 起步结束后每拍向全开端增加的距离，单位为转子 code。
    float z3_threshold_rad_s2;
    uint32_t contact_ticks; // 连续超阈值多少拍后确认。
  };

  /** @brief 注册八轴 CAN 驱动。 @note 由应用在启动调度前调用。 */
  void Init(volatile CatchBlockDebug &debug, const PitchSpeedSettings &pitch_speed,
            const LiftSyncSettings &lift_sync, const ClampHomingSettings &left_clamp_homing,
            const ClampHomingSettings &right_clamp_homing);
  /** @brief 按 CAN ID 取 M2006 控制器。 @note C610 ID 范围为 1–6。 */
  MotorDJI &M2006Motor(uint8_t id) { return m2006_[id - 1].Motor(); }
  /** @brief 开始 C610 反馈观测。 @note Start 配置完成后调用。 */
  void StartObservation();
  /** @brief 处理总使能并交替更新左右俯仰。 @note 应用每 5 ms 调用一次。 */
  void RunPitch(volatile CatchBlockDebug &debug);

private:
  class LiftSync
  {
  public:
    struct AxisFeedback
    {
      float position_code;
      int16_t rotor_speed_rpm;
      volatile float &target;
    };

    /** @brief 绑定同步命令和参数。 @note 在 C610 控制任务启动前调用。 */
    void Init(volatile CatchBlockPairTargets::Lift &command, const LiftSyncSettings &settings);
    bool HasWork() const { return active_ || command_->sync_to_top; }
    void Cancel();
    /** @brief 按两轴反馈推进同步目标。 @note 每个 C610 控制周期只调用一次。 */
    void Update(const AxisFeedback &left, const AxisFeedback &right, bool both_ready);

  private:
    struct Stroke
    {
      float start_code = 0.0f;
      float travel_code = 0.0f;

      float Progress(float position_code, float arrival_tolerance_code) const;
    };

    volatile CatchBlockPairTargets::Lift *command_ = nullptr;
    LiftSyncSettings settings_{};
    Stroke left_, right_;
    float travel_code_ = 0.0f;
    float progress_code_ = 0.0f;
    float speed_code_s_ = 0.0f;
    bool active_ = false;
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
        : settings(&axis.motor), target(&axis.target_rpm), current(&axis.current_a),
          feedback(&axis.speed_rpm), mode(SpeedC)
      {
      }

      volatile CatchBlockMotor *settings = nullptr;
      volatile float *target = nullptr;
      volatile float *current = nullptr;
      volatile int32_t *feedback = nullptr;
      MotorDJIMode mode = PosC;
      bool relative_position = false;
    };
    struct PairTarget
    {
      const volatile float *value;
      LiftSync *lift_sync;
    };

    void Init(uint8_t id, Signals signals, const volatile bool &disable_all,
              M2006 *right = nullptr, volatile int8_t *enable_both = nullptr,
              PairTarget pair_target = {});
    /** @brief 设置该开合轴的回零标定值。 @note 在启动 C610 控制任务前调用。 */
    void ConfigureClampHoming(const ClampHomingSettings &settings);
    MotorDJI &Motor() { return motor_; }
    void StartObservation() { resetting_adrc_ = false; }

  private:
    void ApplyPairCommands(bool disable_all);
    /** @brief 用 ADRC 扰动观测寻找全开原点。 @note 首次使能后每 5 ms 调用一次。 */
    void GetClampOrigin();
    LiftSync::AxisFeedback ReadLiftFeedback();
    static void Decode(void *context);
    static int16_t Control(void *context);
    MotorDJI motor_;
    Signals signals_{};
    const volatile bool *disable_all_ = nullptr;
    M2006 *right_ = nullptr;
    PairTarget pair_target_{};
    float last_pair_target_ = 0.0f;
    volatile int8_t *enable_both_ = nullptr;
    volatile bool resetting_adrc_ = true;
    ClampHomingSettings clamp_homing_settings_{};
    bool clamp_homing_configured_ = false;
    uint32_t clamp_probe_ticks_ = 0; // 本次回零函数已执行的总拍数。
    int32_t clamp_probe_code_ = 0; // 机构方向，负值向全开端移动。
    uint32_t clamp_probe_count_ = 0; // z3 连续超阈值的拍数。
    uint32_t last_clamp_probe_ms_ = 0;
    bool clamp_origined_ = false;
    int32_t clamp_origin_code_ = 0; // 全开时的电机原始多圈位置。
  };

  class J4310
  {
  public:
    void Init(uint8_t id, const PitchSpeedSettings &pitch_speed);
    void Run(volatile CatchBlockJ4310 &debug, bool disable_all);
  private:
    bool Send(uint8_t *data) const;
    MotorDM_Driver driver_;
    uint32_t last_send_ms_ = 0;
    uint32_t last_speed_send_ms_ = 0;
    float last_rad_s_ = 0.0f;
    PitchSpeedSettings pitch_speed_{};
    bool enabled_ = false;
    bool zero_settling_ = false;
  };

  M2006 m2006_[6];
  J4310 j4310_[2];
  LiftSync lift_sync_;
  CatchBlockJ4310::PosVel last_pitch_group_target_{};
  bool right_pitch_slot_ = false;
};
