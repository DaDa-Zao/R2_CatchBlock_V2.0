#include "catch_block.hpp"
#include "bsp_halport.hpp"
#include "bsp_log.hpp"
#include <cmath>

volatile CatchBlockDebug CatchBlock::debug{
    false, // 全部使能请求。
    false, // 全部失能标志。
    {{}, {}, {}, {20.0f}}, // 双轴目标。
    {}, // 双轴使能指令初始为 -1。
    {{-1}}, {{+1}}, // 左右升降
    {{-1}}, {{+1}}, // 左右开合
    {{-1}}, {{+1}}, // 左右输送
    {{-1}, {0.0f, 20.0f}},
    {{+1}, {0.0f, 20.0f}},
    0, // 动作组选择初始值。
    {}, // 动作组 4 实物标定参数。
};

void CatchBlock::Start()
{
  constexpr CatchBlockDriver::PitchSpeedSettings pitch_speed{
      3.0f,  // 上升斜率，单位 rad/s²。
      1.25f, // 巡航速度上限，单位 rad/s。
      0.30f, // 开始减速的剩余角度，单位 rad。
  };
  // 单轴实测约 3331 code/mm。左右开合轴使用相同的回零参数。
  constexpr CatchBlockDriver::ClampHomingSettings left_clamp_homing{
      20,       // 慢速起步拍数，约 100 ms。
      24,       // 起步步长，单位为转子 code/拍。
      1800,      // 正常探测步长，单位为转子 code/拍。
      3800.0f,  // ESO 扰动阈值，单位为 rad/s²，待实机确认。
      8,        // 连续超阈值的确认拍数，约 40 ms。
  };
  constexpr CatchBlockDriver::ClampHomingSettings right_clamp_homing{
      20,
      24,
      1800,
      5000.0f,//原先3800.0f
      8,
  };
  constexpr CatchBlockDriver::ClampGripSettings left_clamp_grip{
      12,                         // 慢速起步约 60 ms。
      60,                         // 起步步长，转子 code/拍。
      1800,                       // 正常步长，目标约 108 mm/s。
      5500.0f,                    // 夹紧 z3 阈值，rad/s²，实机试调值。
      10,                         // 连续确认约 50 ms。
      2.0f,                       // 保夹电流，A，实机试调初值。
      110 * 3331,                 // 单侧闭合上限 110 mm，按实测 code/mm 换算。
  };
  constexpr auto right_clamp_grip = left_clamp_grip;
  driver_.Init(debug, pitch_speed, left_clamp_homing, right_clamp_homing,
               left_clamp_grip, right_clamp_grip);

  // 左升降，C610 ID 1。重力前馈电流以向上为正。
  static constexpr float left_lift_gravity_a = 1.6f;
  driver_.M2006Motor(1).ConfigADRC()
      .AsPosC()
      .ADRC_Womega(42.0f, 9.6f)
      .ADRC_Physic(7.5e-5f, 0.18f, 0.0868f)
      .ADRC_Limit(4.0f)
      .ADRC_MaxPlannedVel(6000.0f)
      .ADRC_SOTF(0.3f)
      .Feedforward([](const FeedforwardInfo &)
      {
        return CatchBlock::debug.left_lift.motor.direction * left_lift_gravity_a;
      })
      .Apply();

  // 右升降，C610 ID 4。重力前馈电流以向上为正。
  static constexpr float right_lift_gravity_a = 0.0f;
  driver_.M2006Motor(4).ConfigADRC()
      .AsPosC()
      .ADRC_Womega(42.0f, 9.6f)
      .ADRC_Physic(9.0e-5f, 0.18f, 0.0868f)
      .ADRC_Limit(4.0f)
      .ADRC_MaxPlannedVel(6000.0f)
      .ADRC_SOTF(0.5f)
      .Feedforward([](const FeedforwardInfo &)
      {
        return CatchBlock::debug.right_lift.motor.direction * right_lift_gravity_a;
      })
      .Apply();

  // 左开合，C610 ID 2。
  driver_.M2006Motor(2).ConfigADRC()
      .AsPosC()
      .ADRC_Womega(42.0f, 9.6f)
      .ADRC_Physic(8.0e-5f, 0.18f, 0.0868f)
      .ADRC_Limit(3.0f)
      .ADRC_MaxPlannedVel(6000.0f)
      .ADRC_SOTF(0.3f)
      .Apply();

  // 右开合，C610 ID 5。
  driver_.M2006Motor(5).ConfigADRC()
      .AsPosC()
      .ADRC_Womega(42.0f, 9.6f)
      .ADRC_Physic(8.0e-5f, 0.18f, 0.0868f)
      .ADRC_Limit(3.0f)
      .ADRC_MaxPlannedVel(6000.0f)
      .ADRC_SOTF(0.3f)
      .Apply();

  // 左输送，C610 ID 3。
  driver_.M2006Motor(3).ConfigADRC()
      .AsPosC()
      .ADRC_Womega(42.0f, 9.6f)
      .ADRC_Physic(5.0e-5f, 0.18f, 0.0868f)
      .ADRC_Limit(4.0f)
      .ADRC_MaxPlannedVel(6000.0f)
      .ADRC_SOTF(0.1f)
      .Apply();

  // 右输送，C610 ID 6。
  driver_.M2006Motor(6).ConfigADRC()
      .AsPosC()
      .ADRC_Womega(42.0f, 9.6f)
      .ADRC_Physic(2.0e-4f, 0.18f, 0.0868f)
      .ADRC_Limit(4.0f)
      .ADRC_MaxPlannedVel(6000.0f)
      .ADRC_SOTF(0.4f)
      .Apply();

  driver_.StartObservation();
}

void CatchBlock::ProcessDebugCommand()
{
  const uint8_t command = debug.command;
  const bool from_idle = previous_command_ == 0;
  previous_command_ = command;
  if (!from_idle)
  {
    return;
  }
  if (command == 1)
  {
    RunAction1();
  }
  else if (command == 2)
  {
    RunAction2();
  }
  else if (command == 3)
  {
    RunAction3();
  }
  else if (command == 4)
  {
    RunAction4();
  }
}

void CatchBlock::RunAction1()
{
  if (debug.disable_all)
  {
    return;
  }

  debug.enable_all = true;
  Seq::Wait(2.0f);
  if (debug.disable_all)
  {
    return;
  }

  auto &targets = debug.send_to_both;
  targets.clamp.grip = true;
  Seq::Wait(1.0f);
  if (debug.disable_all)
  {
    return;
  }

  targets.lift.position = 490000.0f;
  Seq::Wait(2.0f);
  targets.lift.position = 0.0f;
  Seq::Wait(2.0f);
  if (!debug.disable_all)
  {
    targets.clamp.set_zero = true;
  }
}

void CatchBlock::RunAction2()
{
  RunClampAndFeed(false);
}

void CatchBlock::RunAction3()
{
  RunClampAndFeed(true);
}

void CatchBlock::RunClampAndFeed(bool use_clamp_step)
{
  const float pitch_target_rad = use_clamp_step ? 0.5f : 0.65f;
  constexpr float clamp_step_code = 70000.0f;
  constexpr float feed_step_code = 500000.0f;
  constexpr float enable_delay_s = 1.5f;

  if (debug.disable_all)
  {
    return;
  }

  auto &targets = debug.send_to_both;
  if (use_clamp_step)
  {
    // 开合组按数值变化接收命令，利用使能后的等待让控制任务先读到零。
    targets.clamp.position = 0.0f;
  }
  // 同步预置组目标和单轴目标，再发布使能请求。重跑时也覆盖单轴调试值。
  const uint32_t mask = __get_PRIMASK();
  __disable_irq();
  targets.pitch.pos_vel.target_rad = pitch_target_rad;
  debug.left_pitch.pos_vel.target_rad = pitch_target_rad;
  debug.right_pitch.pos_vel.target_rad = pitch_target_rad;
  debug.enable_all = true;
  __set_PRIMASK(mask);

  Seq::Wait(enable_delay_s);
  if (debug.disable_all)
  {
    return;
  }

  if (use_clamp_step)
  {
    targets.clamp.position = clamp_step_code;
  }
  else
  {
    targets.clamp.grip = true;
  }
  Seq::Wait(2.0f);
  if (!debug.disable_all)
  {
    targets.feed.position = feed_step_code;
  }
}

/** @brief 等待动作条件或退出。 @note 每 5 ms 让出任务，电机闭环继续运行。 */
template <class Condition, class Interlock>
static bool WaitAction4(CatchBlockDriver &driver, const char *operation, Condition reached,
                       Interlock check, uint32_t settle_ms = 0)
{
  auto &debug = CatchBlock::debug;
  uint32_t settle_start_ms = HAL_GetTick();
  while (true)
  {
    const char *fault = debug.disable_all ? "disabled" : check();
    if (fault != nullptr)
    {
      driver.StopAction(debug);
      BspLog_LogWarning("[Action4] %s: %s", operation, fault);
      return false;
    }
    const uint32_t now = HAL_GetTick();
    if (!reached())
    {
      settle_start_ms = now;
    }
    else if (now - settle_start_ms >= settle_ms)
    {
      return true;
    }
    Seq::Wait(0.005f); // 每 5 ms 看一次电机反馈。
  }
}

void CatchBlock::RunAction4()
{
  constexpr float pitch_tolerance_rad = 0.04f; // 俯仰差这么多以内算到位。
  constexpr float lift_tolerance_code = 5000.0f; // 升降差这么多以内算到位。
  constexpr float feed_tolerance_code = 3000.0f; // 送料差这么多以内算到位。
  constexpr float feed_skew_limit_code = 30000.0f; // 两条皮带相差超过此值就停。
  constexpr float max_clamp_current_a = 3.0f; // 开合电机允许的最大电流。
  const float start_pitch_rad = 0.5f; // 夹块和开始送料的角度。
  const auto &input = debug.action4;
  CatchBlockAction4Settings settings;
  settings.lift_code = input.lift_code;
  settings.PitchFinalPos_rad = input.PitchFinalPos_rad;
  settings.PitchStartRaise_code = input.PitchStartRaise_code;
  settings.ClampStartRelax_code = input.ClampStartRelax_code;
  settings.FeedPosSum_code = input.FeedPosSum_code;
  settings.grip_current_a = input.grip_current_a;
  settings.feed_grip_current_a = input.feed_grip_current_a;
  if (debug.disable_all)
  {
    BspLog_LogWarning("[Action4] Disabled");
    return;
  }
  if (!std::isfinite(settings.lift_code) || settings.lift_code < 0.0f ||
      !std::isfinite(settings.PitchFinalPos_rad) ||
      fabsf(settings.PitchFinalPos_rad - start_pitch_rad) <= pitch_tolerance_rad ||
      settings.PitchStartRaise_code <= 0 || settings.ClampStartRelax_code <= settings.PitchStartRaise_code ||
      settings.FeedPosSum_code <= settings.ClampStartRelax_code ||
      !std::isfinite(settings.grip_current_a) || settings.grip_current_a > max_clamp_current_a ||
      !std::isfinite(settings.feed_grip_current_a) || settings.feed_grip_current_a <= 0.0f ||
      settings.feed_grip_current_a >= settings.grip_current_a)
  {
    BspLog_LogWarning("[Action4] Calibrate feed travel, pitch and clamp settings");
    return;
  }

  auto &targets = debug.send_to_both;
  auto &clamp = targets.clamp;
  const auto axis_fault = [&]() -> const char *
  {
    return driver_.AxesReady() ? nullptr : "axis disabled or feedback lost";
  };
  const auto pitch_near = [&](float angle_rad)
  {
    return fabsf(debug.left_pitch.rad - angle_rad) <= pitch_tolerance_rad &&
           fabsf(debug.right_pitch.rad - angle_rad) <= pitch_tolerance_rad;
  };

  driver_.PrepareAction(debug, start_pitch_rad, settings.grip_current_a);
  if (!WaitAction4(driver_, "home and pitch ready", [&]()
      {
        return driver_.AxesReady() && !clamp.set_zero && driver_.ActionPrepared() && pitch_near(start_pitch_rad);
      }, []() -> const char * { return nullptr; }, 40)) // 到位保持 40 ms。
  {
    return;
  }

  clamp.grip = true;
  if (!WaitAction4(driver_, "grip", [&]() { return driver_.ClampsHolding(); }, axis_fault))
  {
    return;
  }

  const uint32_t lift_mask = __get_PRIMASK();
  __disable_irq();
  targets.lift.position = settings.lift_code;
  debug.left_lift.position = settings.lift_code;
  debug.right_lift.position = settings.lift_code;
  __set_PRIMASK(lift_mask);
  if (!WaitAction4(driver_, "lift", [&]()
      {
        return fabsf(debug.left_lift.position_code - settings.lift_code) <= lift_tolerance_code &&
               fabsf(debug.right_lift.position_code - settings.lift_code) <= lift_tolerance_code;
      }, axis_fault, 50)) // 升降到位保持 50 ms。
  {
    return;
  }

  const uint32_t feed_mask = __get_PRIMASK();
  __disable_irq();
  const int32_t left_start_code = debug.left_feed.position_code;
  const int32_t right_start_code = debug.right_feed.position_code;
  __set_PRIMASK(feed_mask);
  const auto move_feed = [&](int32_t travel_code)
  {
    // 输送驱动已按各轴 direction 将目标和反馈统一为出料正方向。
    const float step_code = static_cast<float>(travel_code);
    driver_.MoveFeedTo(left_start_code + step_code, right_start_code + step_code);
  };

  float left_travel_code = 0.0f;
  float right_travel_code = 0.0f;
  const auto feed_fault = [&]() -> const char *
  {
    const char *fault = axis_fault();
    if (fault != nullptr)
    {
      return fault;
    }
    const uint32_t sample_mask = __get_PRIMASK();
    __disable_irq();
    const int32_t left_code = debug.left_feed.position_code;
    const int32_t right_code = debug.right_feed.position_code;
    __set_PRIMASK(sample_mask);
    left_travel_code = static_cast<int64_t>(left_code) - left_start_code;
    right_travel_code = static_cast<int64_t>(right_code) - right_start_code;
    return fabsf(left_travel_code - right_travel_code) > feed_skew_limit_code
        ? "feed travel mismatch" : nullptr;
  };
  const auto feed_past = [&](float travel_code)
  {
    return left_travel_code >= travel_code && right_travel_code >= travel_code;
  };

  move_feed(settings.FeedPosSum_code);
  if (!WaitAction4(driver_, "feed to pitch point",
      [&]() { return feed_past(settings.PitchStartRaise_code); }, feed_fault))
  {
    return;
  }
  driver_.SetActionPitch(debug, settings.PitchFinalPos_rad);

  if (!WaitAction4(driver_, "feed to relax point",
      [&]() { return feed_past(settings.ClampStartRelax_code); }, feed_fault))
  {
    return;
  }
  driver_.SetGripCurrent(settings.feed_grip_current_a);
  driver_.HoldCurrentClampOpening();
  // 皮带继续送料，等待开合驱动锁住当前开度。
  if (!WaitAction4(driver_, "hold clamp opening", [&]() { return driver_.ClampOpeningHeld(); }, feed_fault))
  {
    return;
  }

  if (!WaitAction4(driver_, "feed at finish", [&]()
      {
        return fabsf(left_travel_code - settings.FeedPosSum_code) <= feed_tolerance_code &&
               fabsf(right_travel_code - settings.FeedPosSum_code) <= feed_tolerance_code;
      }, feed_fault, 40)) // 送料到位保持 40 ms。
  {
    return;
  }
  driver_.SetGripCurrent(0.0f);
  BspLog_LogInfo("[Action4] Feed complete");
}

void CatchBlock::Update()
{
  driver_.RunPitch(debug);
}

bool CatchBlock_Register()
{
  static const bool registered = System.RegistApp(CatchBlock::GetInstance());
  return registered;
}
