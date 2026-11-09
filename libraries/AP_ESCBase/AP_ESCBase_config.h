#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

#ifndef AP_ESCBASE_ENABLED
#define AP_ESCBASE_ENABLED (CONFIG_HAL_BOARD == HAL_BOARD_INFINEON)
#endif
