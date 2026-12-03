/* SPDX-License-Identifier: GPL-2.0-or-later */
#ifndef DAYAN_PERF_H
#define DAYAN_PERF_H

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define DAYAN_PERF_PCU_BASE 0x30000u
#define DAYAN_PERF_PCU_CORE_STRIDE 0x2000u

/* Call in QEMU's instruction order. The return value is the issue cycle. */
uint64_t dayan_perf_submit(unsigned hart, uint64_t instruction_count,
                           uint64_t inst, uint64_t rd, uint64_t rs1, uint64_t rs2);
uint64_t dayan_perf_guest_cycle(uint64_t instruction_count);
/* Pace the next TCG slice against outstanding functional retirements. */
uint64_t dayan_perf_instruction_budget(uint64_t instruction_count);
void dayan_perf_cancel(void);
uint64_t dayan_perf_before_read(unsigned hart, uint64_t inst,
                                uint64_t instruction_count);
void dayan_perf_idle(uint64_t instruction_count);

/* Offsets are relative to the PCU aperture, not guest physical addresses. */
bool dayan_perf_pcu_read(uint64_t offset, unsigned size, uint64_t *value);
bool dayan_perf_pcu_write(uint64_t offset, unsigned size, uint64_t value,
                         uint64_t instruction_count);

#ifdef __cplusplus
}
#endif
#endif
