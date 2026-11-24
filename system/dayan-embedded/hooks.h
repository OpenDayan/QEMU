// SPDX-License-Identifier: GPL-2.0-or-later
#ifndef QEMU_DAYAN_EMBEDDED_HOOKS_H
#define QEMU_DAYAN_EMBEDDED_HOOKS_H
#include "qemu/compiler.h"

bool dayan_embedded_start(void) __attribute__((weak));
void dayan_embedded_finish(void) __attribute__((weak));
bool dayan_tensor_clear_resources(uint32_t mask) __attribute__((weak));
void dayan_tensor_mmu_write(uint16_t offset, uint32_t value) __attribute__((weak));
void dayan_tensor_mmu_flush(bool selective, uint8_t asid) __attribute__((weak));
#endif
