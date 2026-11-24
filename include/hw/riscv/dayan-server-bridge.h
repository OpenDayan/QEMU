// SPDX-License-Identifier: MulanPSL-2.0
#ifndef DAYAN_SERVER_BRIDGE_H
#define DAYAN_SERVER_BRIDGE_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

struct dayan_server_bridge {
    void *context;
    int (*read)(void *context, uint64_t address, void *data, size_t size);
    int (*write)(void *context, uint64_t address, const void *data, size_t size);
    void (*finished)(int status);
};

bool dayan_embedded_server_start(const struct dayan_server_bridge *bridge,
                                 int dram_fd, size_t dram_size, unsigned cores);
void dayan_embedded_server_stop(void);
bool dayan_embedded_server_finished(void);
void dayan_embedded_server_join(void);

#endif
