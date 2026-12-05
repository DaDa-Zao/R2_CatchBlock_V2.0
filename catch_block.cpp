#include "catch_block.hpp"

static constexpr float default_pitch_speed_rad_s = 20.0f;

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
};

void CatchBlock::Start()
{
  constexpr CatchBlockDriver::PitchSpeedSettings pitch_speed{
      3.0f,  // 上升斜率，单位 rad/s²。
      1.25f, // 巡航速度上限，单位 rad/s。
      0.30f, // 开始减速的剩余角度，单位 rad。
  };
  constexpr CatchBlockDriver::LiftSyncSettings lift_sync{
      499827.0f,  // 左轴最高工作点，0x0007A073。
      499643.0f,  // 右轴最高工作点，0x00079FBB。
      1000000.0f,  // 较长行程的巡航速度上限，单位 code/s。
      1650000.0f, // 公共轨迹的加减速度，单位 code/s²。
      20000.0f,   // 较慢轴落后到此值时开始降速，单位 code。
      50000.0f,   // 较慢轴落后到此值时速度目标降为零，单位 code。
      500.0f,     // 单轴到位位置误差，单位 code。
      30.0f,      // 到位时的转子转速上限，单位 rpm。
  };
  // 单轴实测约 3331 code/mm。左右先用相同的回零初值，分别保留调参入口。
  constexpr CatchBlockDriver::ClampHomingSettings left_clamp_homing{
      20,       // 慢速起步拍数，约 100 ms。
      8,        // 起步步长，单位为转子 code/拍。
      2400,     // 正常探测步长，单位为转子 code/拍。
      1000.0f,  // ESO 扰动阈值，单位为 rad/s²，待实机确认。
      8,        // 连续超阈值的确认拍数，约 40 ms。
  };
  constexpr CatchBlockDriver::ClampHomingSettings right_clamp_homing{
      20,
      8,
      2400,
      1000.0f,
      8,
  };
  driver_.Init(debug, pitch_speed, lift_sync, left_clamp_homing, right_clamp_homing);

  // 左升降，C610 ID 1。重力前馈电流以向上为正。
  static constexpr float left_lift_gravity_a = 1.6f;
  driver_.M2006Motor(1).ConfigADRC()
      .AsPosC()
      .ADRC_Womega(42.0f, 9.6f)
      .ADRC_Physic(5.0e-5f, 0.18f, 0.0868f)
      .ADRC_Limit(3.5f)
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
      .ADRC_Physic(5.0e-5f, 0.18f, 0.0868f)
      .ADRC_Limit(3.5f)
      .ADRC_MaxPlannedVel(6000.0f)
      .ADRC_SOTF(0.3f)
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
      .AsSpeedC()
      .ADRC_Womega(42.0f, 9.6f)
      .ADRC_Physic(5.0e-5f, 0.18f, 0.0868f)
      .ADRC_Limit(3.0f)
      .SpdLimit(10000.0f)
      .ADRC_MaxPlannedVel(6000.0f)
      .ADRC_SOTF(0.3f)
      .Apply();

  // 右输送，C610 ID 6。
  driver_.M2006Motor(6).ConfigADRC()
      .AsSpeedC()
      .ADRC_Womega(42.0f, 9.6f)
      .ADRC_Physic(5.0e-5f, 0.18f, 0.0868f)
      .ADRC_Limit(3.0f)
      .SpdLimit(10000.0f)
      .ADRC_MaxPlannedVel(6000.0f)
      .ADRC_SOTF(0.3f)
      .Apply();

  driver_.StartObservation();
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
