// Host stand-ins for the MCU headers that the OTA sources include.
// scripts/test-anycubic-ota.sh creates each of those headers as an include
// of this file.
#ifndef ANYCUBIC_OTA_SIM_H
#define ANYCUBIC_OTA_SIM_H
#include <stddef.h>
#include <stdint.h>

// command.h
#define DECL_COMMAND(func, msg)
#define DECL_COMMAND_FLAGS(func, flags, msg)
#define sendf(...) sim_sendf(__VA_ARGS__)
void sim_sendf(const char *fmt, ...);
extern uint8_t *sim_data;
#define command_decode_ptr(v) (sim_data)

// sched.h
#define DECL_TASK(func)
#define DECL_INIT(func)
#define SF_DONE 0
struct timer { uint_fast8_t (*func)(struct timer *); };
struct task_wake { int wake; };
static inline void sched_wake_task(struct task_wake *w) { w->wake = 1; }
static inline int sched_check_wake(struct task_wake *w) {
    int woken = w->wake;
    w->wake = 0;
    return woken;
}

// basecmd.h: one OTA object
extern void *sim_oid;
void *oid_alloc(uint8_t oid, void *type, uint16_t size);
#define oid_lookup(oid, type) (sim_oid)
#define foreach_oid(pos, data, type) \
    for (pos = 0, data = sim_oid; data; data = NULL)

// board
typedef uint32_t irqstatus_t;
static inline void irq_disable(void) {}
static inline void irq_enable(void) {}
static inline irqstatus_t irq_save(void) { return 0; }
static inline void irq_restore(irqstatus_t flag) { (void)flag; }
static inline void udelay(uint32_t usecs) { (void)usecs; }
void NVIC_SystemReset(void);
#define Debug_sendf(...) do {} while (0)

// hc32f460_efm.h
typedef enum { Ok = 0, Error = 1 } en_result_t;
void EFM_Unlock(void);
void EFM_Lock(void);
en_result_t EFM_SingleProgramRB(uint32_t addr, uint32_t data);
en_result_t EFM_SectorErase(uint32_t addr);

#endif
