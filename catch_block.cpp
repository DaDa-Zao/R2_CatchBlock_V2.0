#include "catch_block.hpp"

static constexpr float default_pitch_speed_rad_s = 20.0f;

volatile CatchBlockDebug CatchBlock::debug{
    false, // 全部失能标志。
    {{}, {}, {}, {default_pitch_speed_rad_s}}, // 双轴目标。
    {}, // 双轴使能指令初始为 -1。
    {{-1}}, {{+1}}, // 左右升降
    {{-1}}, {{+1}}, // 左右开合
    {{-1}}, {{+1}}, // 左右输送
    {{+1}, {0.0f, default_pitch_speed_rad_s}},
    {{-1}, {0.0f, default_pitch_speed_rad_s}},
};

void CatchBlock::Start()
{
  constexpr float pitch_acceleration_rad_s2 = 3.0f;
  constexpr float pitch_speed_gain = 8.0f; // 单位 (rad/s)/A。
  driver_.Init(debug, pitch_acceleration_rad_s2, pitch_speed_gain);

  // 左升降，C610 ID 1。
  driver_.M2006Motor(1).ConfigADRC()
      .AsPosC()
      .ADRC_Womega(42.0f, 9.6f)
      .ADRC_Physic(3.75e-5f, 0.18f, 0.0868f)
      .ADRC_Limit(3.0f)
      .ADRC_MaxPlannedVel(6000.0f)
      .ADRC_SOTF(0.75f)
      .Apply();

  // 右升降，C610 ID 4。
  driver_.M2006Motor(4).ConfigADRC()
      .AsPosC()
      .ADRC_Womega(42.0f, 9.6f)
      .ADRC_Physic(5.0e-8f, 0.18f, 0.0868f)
      .ADRC_Limit(3.0f)
      .ADRC_MaxPlannedVel(6000.0f)
      .ADRC_SOTF(0.85f)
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

  // 左俯仰，J4310 ID 7。Init 参数依次为阶次、wo、wc、J、B、Kt、dt、输出电流尺度、规划转速。
  auto &left_pitch = driver_.PitchAdrc(7);
  left_pitch.SetSotfCoeff(0.1f);
  left_pitch.Init(ADRC::Thr_Ord, 42.0f, 9.6f, 2.0e-5f, 8.0e-5f, 0.899f, 0.005f, 2.5f, 2000.0f);

  // 右俯仰，J4310 ID 8。
  auto &right_pitch = driver_.PitchAdrc(8);
  right_pitch.SetSotfCoeff(0.1f);
  right_pitch.Init(ADRC::Thr_Ord, 42.0f, 9.6f, 2.0e-5f, 8.0e-5f, 0.899f, 0.005f, 2.5f, 2000.0f);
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
