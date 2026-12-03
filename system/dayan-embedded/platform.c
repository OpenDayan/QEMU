// SPDX-License-Identifier: GPL-2.0-or-later
#include "qemu/osdep.h"
#include "qemu/bswap.h"
#include "qemu/main-loop.h"
#include "qemu/timer.h"
#include "hw/riscv/dayan-intf.h"
#include "hw/riscv/dayan-embedded.h"
#include "hw/riscv/dayan-perf.h"
#include "exec/icount.h"
#include "hw/riscv/dayan-server-bridge.h"
#include "hw/riscv/dayan_v0.h"
#include "system/address-spaces.h"
#include "system/cpus.h"
#include "system/runstate.h"
#include "qapi/qapi-types-run-state.h"

extern DayanPackQ_t dayanPackQ[DAYAN_MAX_CALC_CORES];
extern DayanCommitQ_t dayanCommitQ[DAYAN_MAX_CALC_CORES];

struct tensor_irq {
    QEMUBH *bh;
    qemu_irq line;
    int level;
};
static struct tensor_irq irqs[DAYAN_MAX_CALC_CORES];
static unsigned core_count;
static bool server_started;
static uint8_t *cluster_uram[DAYAN_MAX_CALC_CORES];
static QEMUTimer *test_timer;
static uint64_t console_pos;
static MemoryRegion pcu_mmio;
static bool pcu_registered;

/* The embedded simulator only provides these hooks in its perf build. */
#pragma weak dayan_perf_guest_cycle
#pragma weak dayan_perf_pcu_read
#pragma weak dayan_perf_pcu_write
#pragma weak dayan_perf_cancel

static MemTxResult pcu_read(void *opaque, hwaddr offset, uint64_t *value,
                           unsigned size, MemTxAttrs attrs)
{
    return dayan_perf_pcu_read(offset, size, value) ? MEMTX_OK : MEMTX_ERROR;
}

static MemTxResult pcu_write(void *opaque, hwaddr offset, uint64_t value,
                            unsigned size, MemTxAttrs attrs)
{
    return dayan_perf_pcu_write(offset, size, value, icount_get_raw())
        ? MEMTX_OK : MEMTX_ERROR;
}

static const MemoryRegionOps pcu_ops = {
    .read_with_attrs = pcu_read,
    .write_with_attrs = pcu_write,
    .endianness = DEVICE_LITTLE_ENDIAN,
    .valid = { .min_access_size = 1, .max_access_size = 8 },
    .impl = { .min_access_size = 1, .max_access_size = 8 },
};

/* Dayan-base dayan_test.h mailbox and console offsets from 0x80000000. */
#define TEST_MAILBOX_OFFSET 0x03ffffc0
#define TEST_CONSOLE_CAPACITY 4096
#define TEST_CONSOLE_OFFSET (TEST_MAILBOX_OFFSET - TEST_CONSOLE_CAPACITY)
#define TEST_CONSOLE_HEADER (TEST_CONSOLE_OFFSET - 64)

bool dayan_embedded_start(void);
void dayan_embedded_finish(void);

static bool wait_instruction(unsigned core, dayan_pack_t *packet)
{
    return DayanPackQ_wait_take(&dayanPackQ[core], packet);
}

static void commit(unsigned core, const dayan_commit_t *result)
{
    DayanCommitQ_put(&dayanCommitQ[core], *result);
}

static void apply_interrupt(void *opaque)
{
    struct tensor_irq *irq = opaque;
    qemu_set_irq(irq->line, qatomic_read(&irq->level));
}

static void interrupt(unsigned core, bool level)
{
    qatomic_set(&irqs[core].level, level);
    qemu_bh_schedule(irqs[core].bh);
}

static int read_address(void *context, uint64_t address, void *data, size_t size)
{
    BQL_LOCK_GUARD();
    return address_space_read(context, address, MEMTXATTRS_UNSPECIFIED, data, size)
        == MEMTX_OK ? 0 : -EIO;
}

static int write_address(void *context, uint64_t address, const void *data, size_t size)
{
    BQL_LOCK_GUARD();
    return address_space_write(context, address, MEMTXATTRS_UNSPECIFIED, data, size)
        == MEMTX_OK ? 0 : -EIO;
}

static void server_finished(int status)
{
    if (status < 0) {
        qemu_system_shutdown_request_with_code(SHUTDOWN_CAUSE_HOST_QMP_QUIT, EXIT_FAILURE);
    }
    qemu_notify_event();
}

static void poll_device_test(void *opaque)
{
    const uint8_t *dram = opaque;
    const uint64_t *mailbox = (const uint64_t *)(dram + TEST_MAILBOX_OFFSET);
    const uint64_t *header = (const uint64_t *)(dram + TEST_CONSOLE_HEADER);
    bool done = le64_to_cpu(qatomic_load_acquire(&mailbox[2])) == 0xdead0001 &&
                le64_to_cpu(qatomic_load_acquire(&mailbox[0])) == 0xcafe0001;

    if (le64_to_cpu(qatomic_load_acquire(&header[1])) == UINT64_C(0x44594c4f47303031)) {
        uint64_t written = le64_to_cpu(qatomic_load_acquire(&header[0]));
        uint64_t oldest = written - MIN(written, TEST_CONSOLE_CAPACITY);
        uint64_t begin = MAX(written < console_pos ? 0 : console_pos, oldest);

        while (begin < written) {
            size_t offset = begin % TEST_CONSOLE_CAPACITY;
            size_t count = MIN(written - begin, TEST_CONSOLE_CAPACITY - offset);
            fwrite(dram + TEST_CONSOLE_OFFSET + offset, 1, count, stderr);
            begin += count;
        }
        console_pos = written;
        fflush(stderr);
    }

    if (done) {
        int64_t result = le64_to_cpu(qatomic_read(&mailbox[1]));
        fprintf(stderr, "\nDAYAN_BAREMETAL_RESULT %" PRId64 "\n", result);
        fflush(stderr);
    } else {
        timer_mod(test_timer, qemu_clock_get_ms(QEMU_CLOCK_REALTIME) + 50);
    }
}

bool dayan_embedded_start(void)
{
    MachineState *machine = MACHINE(qdev_get_machine());
    if (!object_dynamic_cast(OBJECT(machine), TYPE_DAYAN_V0_MACHINE) ||
        machine->smp.cpus > 4) {
        fputs("Embedded mode requires dayan-v0 with up to four cores\n", stderr);
        return false;
    }
    const bool perf_enabled = dayan_perf_guest_cycle &&
        dayan_perf_pcu_read && dayan_perf_pcu_write;
    if (perf_enabled && !icount_enabled()) {
        fputs("Dayan perf build requires -accel tcg,thread=single "
              "-icount shift=0,sleep=off\n", stderr);
        return false;
    }
    DayanV0State *state = DAYAN_V0_MACHINE(machine);
    core_count = machine->smp.cpus;
    for (unsigned i = 0; i < core_count; ++i) {
        cluster_uram[i] = memory_region_get_ram_ptr(&state->soc.uram[i]);
        irqs[i].line = state->soc.tensor_irqs[i];
        irqs[i].bh = qemu_bh_new(apply_interrupt, &irqs[i]);
    }
    const struct dayan_embedded_memory memory = {
        .dram = memory_region_get_ram_ptr(&state->dram),
        .dram_size = machine->ram_size, .uram = cluster_uram, .cores = core_count,
    };
    const struct dayan_tensor_callbacks callbacks = {
        .wait_instruction = wait_instruction, .commit = commit, .interrupt = interrupt,
    };
    if (!dayan_tensor_start(&memory, &callbacks)) {
        return false;
    }
    if (perf_enabled) {
        memory_region_init_io(&pcu_mmio, OBJECT(machine), &pcu_ops, NULL,
                              "dayan-pcu",
                              core_count * DAYAN_PERF_PCU_CORE_STRIDE);
        memory_region_add_subregion(get_system_memory(), DAYAN_PERF_PCU_BASE,
                                    &pcu_mmio);
        pcu_registered = true;
    }
    if (g_strcmp0(getenv("DAYAN_EMBEDDED_BAREMETAL"), "1") == 0) {
        if (memory.dram_size >= TEST_MAILBOX_OFFSET + 3 * sizeof(uint64_t)) {
            test_timer = timer_new_ms(QEMU_CLOCK_REALTIME, poll_device_test, memory.dram);
            timer_mod(test_timer, qemu_clock_get_ms(QEMU_CLOCK_REALTIME));
        }
        fputs("DAYAN_BAREMETAL_READY\n", stderr);
        fflush(stderr);
        return true;
    }
    const struct dayan_server_bridge bridge = {
        .context = &address_space_memory, .read = read_address, .write = write_address,
        .finished = server_finished,
    };
    server_started = dayan_embedded_server_start(
        &bridge, memory_region_get_fd(&state->dram), machine->ram_size, core_count);
    return server_started;
}

void dayan_embedded_finish(void)
{
    timer_free(test_timer);
    if (server_started) {
        dayan_embedded_server_stop();
        while (!dayan_embedded_server_finished()) {
            main_loop_wait(false);
        }
        dayan_embedded_server_join();
    }
    if (dayan_perf_cancel) {
        dayan_perf_cancel();
    }
    for (unsigned i = 0; i < core_count; ++i) {
        DayanPackQ_close(&dayanPackQ[i]);
        DayanCommitQ_close(&dayanCommitQ[i]);
    }
    pause_all_vcpus();
    if (pcu_registered) {
        memory_region_del_subregion(get_system_memory(), &pcu_mmio);
        pcu_registered = false;
        dayan_perf_guest_cycle(icount_get_raw());
    }
    dayan_tensor_stop();
    for (unsigned i = 0; i < core_count; ++i) {
        qemu_bh_delete(irqs[i].bh);
    }
}
