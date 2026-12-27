#pragma once

#include <string>

namespace lwip_sntp
{
#if defined (CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
    bool lwip_conn_init();
    std::string timezone_string();
#endif
}
