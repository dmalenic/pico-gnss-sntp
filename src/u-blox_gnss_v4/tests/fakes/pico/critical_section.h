/*
 * SPDX-License-Identifier: MIT
 * Copyright (c) 2026 Damir Maleničić
 */

#pragma once

struct critical_section_t
{
    bool initialized = false;
};

void critical_section_init(critical_section_t* section);
void critical_section_enter_blocking(critical_section_t* section);
void critical_section_exit(critical_section_t* section);