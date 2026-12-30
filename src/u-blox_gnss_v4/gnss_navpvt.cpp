/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#include "gnss_navpvt.hpp"
#include "gnss_pps.hpp"

#include "SparkFun_u-blox_GNSS_v4.h"
#include "hardware/timer.h"
#include "pico/multicore.h"
#include "pico/printf.h"

#define GNSS_NAV_FREQUENCY 1   // The navigation rate (Hz). (The value used in issue #4 is not known)

namespace gnss_navpvt
{
    static SFE_UBLOX_GNSS gnss;

    namespace
    {
        // Read back and print the NAV-PVT output rate for one port
        void printPVTRate(const char* portName, const uint32_t key)
        {
            uint8_t rate;
            if (gnss.extractVal8(key, &rate, VAL_LAYER_RAM))
                printf("%s: %" PRIu8 ", ", portName, rate);
            else
                printf("%s: \"N/A\", ", portName);
        }
    }

    bool gnss_init()
    {
        // gnss.enableDebugging(); // Uncomment this line to enable helpful debug messages on stdout

        // Pico uart0 TX=GP0 and RX=GP1 on RP2040 Pico boards.
        // Pico uart1 TX=GP8 and RX=GP9 on RP2040 Pico boards - needed if stdio is configured over uart0.
        bool rv = false;
        for (int i = 0; !rv && i < 5; ++i)
        {
            rv = gnss.begin(uart0, 38400, 0, 1);
            if (!rv)
            {
                printf("{ info: \"u-blox GNSS module not detected. Retrying...\" }\n");
                sleep_ms(1000);
            }
        }

        if (!rv)
        {
            printf("{ info: \"u-blox GNSS module detection failed.\" }\n");
            printf("{ info: \"Operationg as SNTP client.\" }\n");
            return false;
        }

        // Enable UBX output (OUTPROT) on UART1 - needed for the periodic NAV-PVT. This also turns off NMEA and RTCM3 output
        rv &= gnss.setUART1Output(COM_TYPE_UBX, VAL_LAYER_RAM);
        //Set the UART1 port to output UBX only (turn off NMEA noise)

        // Make sure UBX input (INPROT) is enabled on UART1. Keep NMEA, RTCM3 and SPARTN input enabled (the X20 defaults)
        rv &= gnss.setUART1Input(COM_TYPE_UBX | COM_TYPE_NMEA | COM_TYPE_RTCM3 | COM_TYPE_SPARTN, VAL_LAYER_RAM);

        rv &= gnss.setNavigationFrequency(GNSS_NAV_FREQUENCY, VAL_LAYER_RAM); // Set the navigation rate

        // Enable periodic ("automatic") NAV-PVT messages on UART1: every navigation epoch, with implicit update
        rv &= gnss.setAutoUBXrate("NAV", "PVT", 1, true, VAL_LAYER_RAM);
        if (rv == true)
            printf("{ info: \"setAutoUBXrate(\"NAV\", \"PVT\") succeeded\" }\n");
        else
            panic("{ fatal: \"setAutoUBXrate(\"NAV\", \"PVT\") failed!\" }\n");

        // Read back the NAV-PVT output rate for each port. We expect UART1: 1
        printf("{ info: { NAV-PVT_output_rate: {");
        printPVTRate("I2C", UBLOX_CFG_MSGOUT_UBX_NAV_PVT_I2C);
        printPVTRate("SPI", UBLOX_CFG_MSGOUT_UBX_NAV_PVT_SPI);
        printPVTRate("UART1", UBLOX_CFG_MSGOUT_UBX_NAV_PVT_UART1);
        printPVTRate("UART2", UBLOX_CFG_MSGOUT_UBX_NAV_PVT_UART2);
        printf(" } }\n");

        // rv &= gnss.saveConfigSelective(VAL_CFG_SUBSEC_IOPORT); //Optional: save (only) the communications port settings to flash and BBR

        return rv;
    }

    bool process_gnss_navpvt(Timestamp* timestamp, Position* position, uint32_t* pps_record_idx,
                             uint64_t* navpvt_received_us)
    {
        if (gnss.getNAVPVT())
        {
            const uint32_t gnss_read_cpu_ticks = gnss_pps::cycle_counter_read(); // uint32_t is and atomic read
            const uint64_t last_navpvt_us = time_us_64();
            if (navpvt_received_us != nullptr)
                *navpvt_received_us = last_navpvt_us;

            if (multicore_fifo_rvalid())
            {
                *pps_record_idx = multicore_fifo_pop_blocking_inline();
            }
            critical_section_enter_blocking(&gnss_pps::critical_section_pps_record);
            gnss_pps::pps_record[*pps_record_idx].last_navpvt_cycle_count = gnss_read_cpu_ticks;
            gnss_pps::pps_record[*pps_record_idx].last_navpvt_us = last_navpvt_us;
            critical_section_exit(&gnss_pps::critical_section_pps_record);

            position->latitude = gnss.getLatitude();
            position->longitude = gnss.getLongitude();
            position->altitude = gnss.getAltitudeMSL(); // Altitude above Mean Sea Level
            position->accuracy = gnss.getPositionAccuracy();
            position->valid = true;

            timestamp->year = gnss.getYear();
            timestamp->month = gnss.getMonth();
            timestamp->day = gnss.getDay();
            timestamp->hour = gnss.getHour();
            timestamp->minute = gnss.getMinute();
            timestamp->second = gnss.getSecond();
            timestamp->nanosecond = gnss.getNanosecond();
            timestamp->valid = 0;
            if (gnss.getDateValid()) timestamp->valid |= VALID_DATE;
            if (gnss.getTimeValid()) timestamp->valid |= VALID_TIME;
            if (gnss.getTimeFullyResolved()) timestamp->valid |= VALID_FULLY_RESOLVED;
            // timestamp->valid = gnss.getTimeValid();
            timestamp->fixType = gnss.getFixType();

            return true;
        }

        return false;
    }
}