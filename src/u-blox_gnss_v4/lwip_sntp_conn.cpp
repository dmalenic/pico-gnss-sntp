#include "lwip_sntp_conn.hpp"
#include "lwip_dhcp_timezone.hpp"

#include "pico/cyw43_arch.h"
#include "pico/critical_section.h"

namespace lwip_sntp
{
#if defined (CURRENT_TARGET_PICO2_W) || defined(CURRENT_TARGET_PICO_W)
    namespace
    {
        bool wifi_init_all(int n_attempts);
    }

    bool lwip_conn_init()
    {
        lwip_dhcp_timezone::reset();
        const bool rv = wifi_init_all(5);
        return rv;
    }

    std::string timezone_string()
    {
        cyw43_arch_lwip_begin();
        const std::string timezone = lwip_dhcp_timezone::get();
        cyw43_arch_lwip_end();
        return timezone;
    }

    namespace
    {
        bool wifi_init_all(const int n_attempts)
        {
            // Initialise the Wi-Fi chip
            if (cyw43_arch_init())
            {
                panic("Wi-Fi init failed\n");
            }

            // on Pico W the on-board LED is wired to the CYW43 chip, not to an RP2040 GPIO,
            // so it can only be driven after cyw43_arch_init() (called in wifi_init_all())
            cyw43_arch_gpio_put(CYW43_WL_GPIO_LED_PIN, false);

            // Enable Wi-Fi station mode
            cyw43_arch_enable_sta_mode();
            if (strlen(reinterpret_cast<const char*>(WIFI_SSID)) == 0)
            {
                panic("Wi-Fi SSID is not defined");
            }
            if (strlen(reinterpret_cast<const char*>(WIFI_PASSWORD)) == 0)
            {
                panic("Wi-Fi Password is not defined");
            }
            for (int i = 0; i < n_attempts; ++i)
            {
                printf("Connecting to Wi-Fi... SSID=%s\n", WIFI_SSID);
                if (cyw43_arch_wifi_connect_timeout_ms(WIFI_SSID, WIFI_PASSWORD, CYW43_AUTH_WPA2_AES_PSK, 30000))
                {
                    printf("failed to connect\n");
                }
                else
                {
                    // display the ip address in a human-readable form
                    const auto* ip_address = reinterpret_cast<uint8_t*>(&(netif_default->ip_addr.addr));
                    printf("IP address %d.%d.%d.%d\n", ip_address[0], ip_address[1], ip_address[2], ip_address[3]);
                    return true;
                }
            }

            return false;
        }
    }
#endif
}
