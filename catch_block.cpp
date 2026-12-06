#include "catch_block.hpp"
#include "bsp_halport.hpp"

static constexpr float default_pitch_speed_rad_s = 20.0f;
static constexpr float action_delay_s = 2.0f;
static constexpr float action_grip_delay_s = 1.0f;
static constexpr float action_lift_top_code = 490000.0f;

volatile CatchBlockDebug CatchBlock::debug{
    false, // 全部使能请求。
    false, // 全部失能标志。
    {{}, {}, {}, {default_pitch_speed_rad_s}}, // 双轴目标。
    {}, // 双轴使能指令初始为 -1。
    {{-1}}, {{+1}}, // 左右升降
    {{-1}}, {{+1}}, // 左右开合
    {{-1}}, {{+1}}, // 左右输送
    {{-1}, {0.0f, default_pitch_speed_rad_s}},
    {{+1}, {0.0f, default_pitch_speed_rad_s}},
    0, // 动作组选择初始值。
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
      5000.0f,
      8,
  };
  constexpr CatchBlockDriver::ClampGripSettings left_clamp_grip{
      12,                         // 慢速起步约 60 ms。
      60,                         // 起步步长，转子 code/拍。
      1800,                       // 正常步长，目标约 108 mm/s。
      9000.0f, //原先4500.0f              // 夹紧 z3 阈值，rad/s²，实机试调初值。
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
  else if (command == 2 || command == 3)
  {
    RunFeedAction(command == 3);
  }
}

void CatchBlock::RunAction1()
{
  if (debug.disable_all)
  {
    return;
  }

  debug.enable_all = true;
  Seq::Wait(action_delay_s);
  if (debug.disable_all)
  {
    return;
  }

  auto &targets = debug.send_to_both;
  targets.clamp.grip = true;
  Seq::Wait(action_grip_delay_s);
  if (debug.disable_all)
  {
    return;
  }

  targets.lift.position = action_lift_top_code;
  Seq::Wait(action_delay_s);
  targets.lift.position = 0.0f;
  Seq::Wait(action_delay_s);
  if (!debug.disable_all)
  {
    targets.clamp.set_zero = true;
  }
}

void CatchBlock::RunFeedAction(bool use_clamp_step)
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
  Seq::Wait(action_delay_s);
  if (!debug.disable_all)
  {
    targets.feed.position = feed_step_code;
  }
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
