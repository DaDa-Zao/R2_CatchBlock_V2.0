#pragma once
#include "System.hpp"
#include "catch_block_driver.hpp"
class CatchBlock final : public Application
{
  SINGLETON(CatchBlock) : Application("CatchBlock") {}
  APPLICATION_OVERRIDE
public:
  static volatile CatchBlockDebug debug; // Keil Watch 的八轴目标、使能与反馈。
private:
  CatchBlockDriver driver_;
};
/** @brief 注册取块机构应用。 @note 主框架在启动调度前调用。 */
bool CatchBlock_Register();
