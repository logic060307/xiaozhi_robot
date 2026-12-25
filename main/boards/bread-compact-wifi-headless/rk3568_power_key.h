#pragma once

#include <esp_err.h>

// 初始化 RK3568 电源按键，仅在板级启动时调用一次
esp_err_t InitRk3568PowerKey();
