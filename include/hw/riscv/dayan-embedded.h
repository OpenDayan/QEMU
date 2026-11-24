// SPDX-License-Identifier: MulanPSL-2.0
#ifndef DAYAN_EMBEDDED_H
#define DAYAN_EMBEDDED_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Include the local Dayan instruction types before this header.
#ifdef __cplusplus
extern "C" {
#endif

struct dayan_tensor_callbacks {
    bool (*wait_instruction)(unsigned core, dayan_pack_t *packet);
    void (*commit)(unsigned core, const dayan_commit_t *result);
    void (*interrupt)(unsigned core, bool level);
};

struct dayan_embedded_memory {
    uint8_t *dram;
    size_t dram_size;
    uint8_t **uram;
    unsigned cores;
};

bool dayan_tensor_start(const struct dayan_embedded_memory *memory,
                        const struct dayan_tensor_callbacks *callbacks);
void dayan_tensor_stop(void);
bool dayan_tensor_clear_resources(uint32_t mask);
void dayan_tensor_mmu_write(uint16_t offset, uint32_t value);
void dayan_tensor_mmu_flush(bool selective, uint8_t asid);

#ifdef __cplusplus
}
#endif
#endif
