/* PC tests (host/test_twister.c): the engine's CSRs as a clock the test sets (fw/engine.h) */
#include <stdint.h>
extern uint32_t g_test_samples; /* what eng_status() reads: the sample count */
static inline int sampler_cmd_ready_read(void) { return 1; }
static inline void sampler_cmd_data_write(uint32_t v) { (void)v; }
static inline void sampler_cmd_addr_write(uint32_t v) { (void)v; }
static inline void sampler_stat_addr_write(uint32_t v) { (void)v; }
static inline uint32_t sampler_stat_addr_read(void) { return 0; }
static inline uint32_t sampler_stat_data_read(void) { return g_test_samples; }
