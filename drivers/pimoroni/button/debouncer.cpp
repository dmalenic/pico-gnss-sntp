/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

/**
 * @file
 *
 * @author (c) Damir Maleničić
 *
 * @date 2024-01-06
 *
 * @brief Implementation of the PIO-backed `Debouncer` class.
 *
 */


#include "debouncer.hpp"
#include "hardware/pio.h"
#include "hardware/irq.h"
#include "hardware/gpio.h"
#include "pico/printf.h"

#define INVALID_PINS_STATE  0xFFFFFFFFU

namespace pimoroni
{
    static void invoke_callbacks(uint32_t state);

    PIO Debouncer::pio = nullptr;
    int Debouncer::pio_sm = INVALID_SM;
    uint8_t Debouncer::pio_offset = INVALID_MEMORY_OFFSET;
    pio_interrupt_source Debouncer::source;


    static volatile uint32_t button_pins_state = INVALID_PINS_STATE;
    static debouncer_global_callback_t registered_global_callback_;
    static debouncer_callback_t registered_callbacks_[RP2040_MAX_NO_PINS];


    void on_pioN_irq0()
    {
        uint32_t curr_pins_state = pio_sm_get_blocking(Debouncer::pio, Debouncer::pio_sm) >> (debouncer_SHIFT_OUT -
            debouncer.from_pin());
        curr_pins_state &= (1 << (debouncer_NO_PINS + debouncer.from_pin())) - 1;

        if (curr_pins_state != button_pins_state)
        {
            button_pins_state = curr_pins_state;
        }

        invoke_callbacks(button_pins_state);

        // Clear the pending IRQ flag associated with this state machine.
        if (pio_interrupt_get(Debouncer::pio, 0))
        {
            pio_interrupt_clear(Debouncer::pio, 0);
        }
        else if (pio_interrupt_get(Debouncer::pio, 1))
        {
            pio_interrupt_clear(Debouncer::pio, 1);
        }
        else if (pio_interrupt_get(Debouncer::pio, 2))
        {
            pio_interrupt_clear(Debouncer::pio, 2);
        }
        else if (pio_interrupt_get(Debouncer::pio, 3))
        {
            pio_interrupt_clear(Debouncer::pio, 3);
        }
    }


    void init_pio_debouncer_program(const uint8_t initial_pin, const uint32_t debounce_us)
    {
        printf("Initializing PIO debouncer program with debounce = %lu[us] \n", debounce_us);

        // Claim a state machine and load the program, trying PIO0 before PIO1.
        Debouncer::pio_sm = pio_claim_unused_sm(pio0, false);
        if (Debouncer::pio_sm >= 0 && pio_can_add_program(pio0, &debouncer_program))
        {
            Debouncer::pio_offset = pio_add_program(pio0, &debouncer_program);
            Debouncer::pio = pio0;
        }
        else
        {
            if (Debouncer::pio_sm >= 0)
            {
                pio_sm_unclaim(pio0, Debouncer::pio_sm);
            }
            Debouncer::pio_sm = pio_claim_unused_sm(pio1, false);
            if (Debouncer::pio_sm >= 0 && pio_can_add_program(pio1, &debouncer_program))
            {
                Debouncer::pio_offset = pio_add_program(pio1, &debouncer_program);
                Debouncer::pio = pio1;
            }
            else
            {
                panic("Cannot add debouncer.pio program");
            }
        }

        // Enable the interrupt source matching the claimed state machine.
        switch (Debouncer::pio_sm)
        {
        case 0: Debouncer::source = pis_interrupt0;
            break;
        case 1: Debouncer::source = pis_interrupt1;
            break;
        case 2: Debouncer::source = pis_interrupt2;
            break;
        case 3: Debouncer::source = pis_interrupt3;
            break;
        default:
            panic("Invalid PIO state machine number");
        }
        pio_set_irq0_source_enabled(Debouncer::pio, Debouncer::source, true);

        const uint irq_num = Debouncer::pio == pio0 ? PIO0_IRQ_0 : PIO1_IRQ_0;
        // Install and enable the handler for this PIO instance.
        irq_set_exclusive_handler(irq_num, on_pioN_irq0);
        irq_set_enabled(irq_num, true);

        // Configure each monitored GPIO as an input with a default pull-down.
        for (uint in_pin = initial_pin; in_pin < initial_pin + static_cast<uint>(debouncer_NO_PINS); ++in_pin)
        {
            gpio_init(in_pin);
            gpio_set_dir(in_pin, GPIO_IN);
            gpio_pull_down(in_pin);
            gpio_set_input_hysteresis_enabled(in_pin, true);
        }

        // Map the debouncer pins to the PIO state machine
        pio_sm_config c = debouncer_program_get_default_config(Debouncer::pio_offset);
        sm_config_set_in_pins(&c, initial_pin);

        // Calculate the PIO clock divider for a debounce interval as close as possible to `debounce_us`.
        // This calculation assumes a 125 MHz system clock and 224 PIO cycles for the stable-sample loop.
        // Keep the intermediate arithmetic in 32-bit unsigned integers; convert to divider types at the end.
        // +-------------------------------------------------------------+
        // | divider = (125 * debounce_us) / 224                          |
        // | int_div = trunc(divider)                                     |
        // | frac_div = 256 * (divider - int_div)                         |
        // +-------------------------------------------------------------+
        // For the supported 500-30000 microsecond interval, the intermediate values fit in uint32_t.
        const uint32_t int_div = static_cast<uint32_t>(125) * debounce_us / static_cast<uint32_t>(224L);
        const uint32_t frac_div = static_cast<uint32_t>(256 * 125) * debounce_us / static_cast<uint32_t>(224) -
            static_cast<uint32_t>(256) * int_div;
        sm_config_set_clkdiv_int_frac(&c, static_cast<uint16_t>(int_div), static_cast<uint8_t>(frac_div));

        // set ISR and OSR shift directions to the left, disable auto-push/auto-pull and set shift threshold to 32 bits
        sm_config_set_in_shift(&c, false, false, 32);
        sm_config_set_out_shift(&c, false, false, 32);

        // Apply the configuration and start at the beginning of the PIO program.
        pio_sm_init(Debouncer::pio, Debouncer::pio_sm, Debouncer::pio_offset, &c);

        // Start the state machine.
        pio_sm_set_enabled(Debouncer::pio, Debouncer::pio_sm, true);

        printf("PIO %d state machine %u on offset %u initialized with debounce.pio configured to debounce %u buttons"
               " starting with pin %u and debounce duration %lu[us]\n",
               Debouncer::pio == pio0 ? 0 : 1,
               Debouncer::pio_sm,
               Debouncer::pio_offset,
               debouncer_NO_PINS,
               initial_pin,
               debounce_us);
    }


    void remove_pio_debouncer_program()
    {
        printf("PIO %d state machine %u on offset %u stopping...", Debouncer::pio == pio0 ? 0 : 1, Debouncer::pio_sm,
               Debouncer::pio_offset);

        // Stop the PIO SM machine
        pio_sm_set_enabled(Debouncer::pio, Debouncer::pio_sm, false);
        irq_remove_handler(Debouncer::pio == pio0 ? PIO0_IRQ_0 : PIO1_IRQ_0, on_pioN_irq0);
        pio_sm_unclaim(Debouncer::pio, Debouncer::pio_sm);
        Debouncer::pio_sm = -1;

        // Remove the program from the PIO
        pio_remove_program(Debouncer::pio, &debouncer_program, Debouncer::pio_offset);

        Debouncer::pio = nullptr;
        Debouncer::pio_offset = Debouncer::INVALID_MEMORY_OFFSET;

        printf("stopped\n");
    }


    Debouncer& instance()
    {
        static Debouncer instance_;
        return instance_;
    }


    Debouncer& debouncer = instance();


    bool Debouncer::begin(const uint8_t initial_pin, const uint32_t debounce_time_us)
    {
        if (is_active())
        {
            error_ = E_DEBOUNCER_ALREADY_ACTIVE;
            return false;
        }
        if (initial_pin + debouncer_NO_PINS > RP2040_MAX_NO_PINS)
        {
            error_ = E_DEBOUNCER_PINS_WRAPPING;
            return false;
        }
        if (debounce_time_us < 500)
        {
            error_ = E_DEBOUNCER_DEBOUNCE_TIME_TOO_SHORT;
            return false;
        }
        if (debounce_time_us > 30000)
        {
            error_ = E_DEBOUNCER_DEBOUNCE_TIME_TOO_LONG;
            return false;
        }
        from_pin_ = initial_pin;
        to_pin_ = initial_pin + debouncer_NO_PINS;
        init_pio_debouncer_program(initial_pin, debounce_time_us);
        error_ = E_DEBOUNCER_OK;
        return true;
    }


    bool Debouncer::begin(const std::vector<Button*>& buttons, const uint32_t debounce_time_us)
    {
        uint8_t initial_pin = INVALID_PIN;
        // deduce initial pin from buttons
        for (const Button* button : buttons)
        {
            if (button->pin > RP2040_MAX_NO_PINS)
            {
                error_ = E_DEBOUNCER_INVALID_PIN;
                return false;
            }
            if (initial_pin > button->pin)
            {
                initial_pin = button->pin;
            }
        }
        // sanity check if initial pin is valid
        if (initial_pin == INVALID_PIN || initial_pin > RP2040_MAX_NO_PINS)
        {
            error_ = E_DEBOUNCER_INVALID_INITIAL_PIN;
            return false;
        }
        // initialise debouncer
        if (begin(initial_pin, debounce_time_us))
        {
            // mark Buttons as debouncer driven and fix pull up/down if needed
            for (Button* button : buttons)
            {
                if (is_pin_valid(button->pin))
                {
                    // mark button as debouncer driven
                    button->debounced = true;
                    // the PIO initialisation sets pull down by default, ACTIVE_LOW requires pull up
                    if (button->polarity == ACTIVE_LOW)
                    {
                        gpio_pull_up(button->pin);
                    }
                }
            }
            return true;
        }
        return false;
    }


    bool Debouncer::end()
    {
        if (!is_active())
        {
            error_ = E_DEBOUNCER_NOT_ACTIVE;
            return false;
        }
        for (uint8_t pin = from_pin_; pin < to_pin_; ++pin)
        {
            auto _ = unregister_callback(pin);
        }
        unregister_global_callback();

        remove_pio_debouncer_program();

        from_pin_ = INVALID_PIN;
        to_pin_ = INVALID_PIN;
        error_ = E_DEBOUNCER_OK;
        return true;
    }


    bool Debouncer::get_pin(const uint8_t pin) const
    {
        if (!is_pin_valid(pin)) return false;
        return button_pins_state & (1 << pin);
    }

    bool Debouncer::register_callback(const uint8_t pin, const debouncer_callback_t callback) const
    {
        if (!is_pin_valid(pin)) return false;
        registered_callbacks_[pin] = callback;
        return true;
    }


    bool Debouncer::unregister_callback(const uint8_t pin) const
    {
        if (!is_pin_valid(pin)) return false;
        registered_callbacks_[pin] = nullptr;
        return true;
    }


    void Debouncer::register_global_callback(const debouncer_global_callback_t callback)
    {
        registered_global_callback_ = callback;
    }


    void Debouncer::unregister_global_callback()
    {
        registered_global_callback_ = nullptr;
    }


    static void invoke_callbacks(volatile uint32_t state)
    {
        for (uint8_t pin = debouncer.from_pin(); pin < debouncer.to_pin(); ++pin)
        {
            if (registered_callbacks_[pin])
            {
                registered_callbacks_[pin](pin, state & (1 << pin));
            }
        }
        if (registered_global_callback_)
        {
            registered_global_callback_(state);
        }
    }
}
