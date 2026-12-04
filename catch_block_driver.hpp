#pragma once

#include "adrc.hpp"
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
  int32_t position_code = 0; // 实测位置，机构方向。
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
    float position = 0.0f; // 升降是绝对目标；开合是相对步进。
    bool submit = false;
  };
  struct Speed
  {
    float target_rpm = 0.0f;
    bool submit = false;
  };
  struct Pitch
  {
    constexpr Pitch(float speed_rad_s) : pos_vel{0.0f, speed_rad_s} {}
    CatchBlockJ4310::PosVel pos_vel;
    bool submit = false;
  };

  Position lift, clamp;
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
  /** @brief 注册八轴 CAN 驱动。 @note 由应用在启动调度前调用。 */
  void Init(volatile CatchBlockDebug &debug, float pitch_acceleration_rad_s2,
            float pitch_speed_gain);
  /** @brief 按 CAN ID 取控制器。 @note Start 中配置 C610 ID 1–6、J4310 ID 7–8。 */
  MotorDJI &M2006Motor(uint8_t id) { return m2006_[id - 1].Motor(); }
  ADRC &PitchAdrc(uint8_t id) { return j4310_[id - 7].Controller(); }
  /** @brief 开始 C610 反馈观测。 @note Start 配置完成后调用。 */
  void StartObservation();
  /** @brief 交替更新左右俯仰。 @note 应用每 5 ms 调用一次。 */
  void RunPitch(volatile CatchBlockDebug &debug);

private:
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
      volatile bool *submit;
    };

    void Init(uint8_t id, Signals signals, const volatile bool &disable_all,
              M2006 *right = nullptr, volatile int8_t *enable_both = nullptr,
              PairTarget pair_target = {});
    MotorDJI &Motor() { return motor_; }
    void StartObservation() { resetting_adrc_ = false; }

  private:
    void ApplyPairCommands(bool disable_all);
    static void Decode(void *context);
    static int16_t Control(void *context);
    MotorDJI motor_;
    Signals signals_{};
    const volatile bool *disable_all_ = nullptr;
    M2006 *right_ = nullptr;
    PairTarget pair_target_{};
    volatile int8_t *enable_both_ = nullptr;
    volatile bool resetting_adrc_ = true;
  };

  class J4310
  {
  public:
    void Init(uint8_t id, float acceleration_rad_s2, float speed_gain);
    void Run(volatile CatchBlockJ4310 &debug, bool disable_all);
    ADRC &Controller() { return adrc_; }
  private:
    bool Send(uint8_t *data) const;
    MotorDM_Driver driver_;
    ADRC adrc_{};
    uint32_t last_send_ms_ = 0;
    uint32_t last_speed_send_ms_ = 0;
    float last_rad_s_ = 0.0f;
    float acceleration_rad_s2_ = 0.0f;
    float speed_gain_ = 0.0f;
    bool enabled_ = false;
    bool zero_settling_ = false;
  };

  M2006 m2006_[6];
  J4310 j4310_[2];
  bool right_pitch_slot_ = false;
};
