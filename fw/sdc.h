/* The SD card on litesdcard (native 4-bit mode): fw/sdc.c. */
#ifndef SDC_H
#define SDC_H

#include <stdint.h>

enum {
    SDC_OK = 0,
    SDC_CMD_TIMEOUT, /* no response to a command */
    SDC_CMD_ERROR,   /* the core's command error */
    SDC_DATA_CRC,    /* read data with a bad CRC, or the card's CRC token on a write */
    SDC_DATA_ERROR,  /* a write the card didn't accept, or another data error */
    SDC_DATA_TIMEOUT,
    SDC_DMA,         /* the DMA didn't finish: no data phase (a response the core dropped) */
    SDC_STATE,       /* the card in the wrong state after a transfer */
    SDC_STUCK,       /* the core never finished: only an FPGA reset frees it */
    SDC_DEAD,        /* the card is left alone until a reboot (after SDC_STUCK or a misaligned DMA) */
    SDC_NOINIT,
};

int sdc_init(void);                                     /* 1 ok */
int sdc_read(uint32_t block, uint32_t count, void* buf);  /* SDC_*; recovers and retries inside */
int sdc_write(uint32_t block, uint32_t count, const void* buf);
void sdc_set_clk(unsigned long hz);
int sdc_dead(void);
uint32_t sdc_faults(void);                            /* read and write faults so far */
void sdc_report(void);  /* console: counters, the card's state, the error log */
/* the recovery of a write whose data phase the core dropped, on the board (writes the block
   twice: through the injected fault, then a normal write); 0 ok */
int sdc_selftest(uint32_t block, void* a, void* b, void* chk);
const char* sdc_err_name(int e);

#endif
