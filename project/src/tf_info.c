#include "tf_info.h"
#include "at32f435_437_wk_config.h"
#include "wk_system.h"
#include <stdio.h>
#include <string.h>
#include "ff.h"
#include "diskio.h"

#define CMD_FLAGS (SDIO_CMDTIMEOUT_FLAG | SDIO_CMDFAIL_FLAG | SDIO_CMDRSPCMPL_FLAG | SDIO_CMDCMPL_FLAG)

static void tf_bus_init(void)
{
    gpio_init_type pins;
    crm_periph_clock_enable(CRM_GPIOC_PERIPH_CLOCK, TRUE);
    crm_periph_clock_enable(CRM_SDIO2_PERIPH_CLOCK, TRUE);
    gpio_pin_mux_config(GPIOC, GPIO_PINS_SOURCE0, GPIO_MUX_10);
    gpio_pin_mux_config(GPIOC, GPIO_PINS_SOURCE1, GPIO_MUX_10);
    gpio_pin_mux_config(GPIOC, GPIO_PINS_SOURCE2, GPIO_MUX_10);
    gpio_pin_mux_config(GPIOC, GPIO_PINS_SOURCE3, GPIO_MUX_10);
    gpio_pin_mux_config(GPIOC, GPIO_PINS_SOURCE4, GPIO_MUX_13);
    gpio_pin_mux_config(GPIOC, GPIO_PINS_SOURCE5, GPIO_MUX_13);
    gpio_default_para_init(&pins);
    pins.gpio_mode = GPIO_MODE_MUX;
    pins.gpio_out_type = GPIO_OUTPUT_PUSH_PULL;
    pins.gpio_pull = GPIO_PULL_NONE; /* CMD and DAT have external pull-ups. */
    pins.gpio_drive_strength = GPIO_DRIVE_STRENGTH_MODERATE;
    pins.gpio_pins = GPIO_PINS_0 | GPIO_PINS_1 | GPIO_PINS_2 |
                     GPIO_PINS_3 | GPIO_PINS_4 | GPIO_PINS_5;
    gpio_init(GPIOC, &pins);

    sdio_reset(SDIO2);
    /* Even at 288 MHz this divider keeps identification below 400 kHz. */
    sdio_clock_config(SDIO2, 718U, SDIO_CLOCK_EDGE_FALLING);
    sdio_bus_width_config(SDIO2, SDIO_BUS_WIDTH_D1);
    sdio_power_set(SDIO2, SDIO_POWER_ON);
    sdio_clock_enable(SDIO2, TRUE);
    wk_delay_ms(10);
}

static uint32_t tf_command(uint8_t index, uint32_t arg, sdio_reponse_type response)
{
    sdio_command_struct_type cmd;
    uint32_t flags;
    uint32_t start = wk_timebase_get();
    cmd.argument = arg;
    cmd.cmd_index = index;
    cmd.rsp_type = response;
    cmd.wait_type = SDIO_WAIT_FOR_NO;
    sdio_flag_clear(SDIO2, CMD_FLAGS);
    sdio_command_config(SDIO2, &cmd);
    sdio_command_state_machine_enable(SDIO2, TRUE);
    do {
        flags = SDIO2->sts & CMD_FLAGS;
    } while (!flags && wk_timebase_get() - start < 100U);
    if (!flags || (flags & SDIO_CMDTIMEOUT_FLAG)) {
        return SDIO_CMDTIMEOUT_FLAG;
    }
    /* ACMD41 returns R3, which has no valid CRC. */
    if (index != 41U && (flags & SDIO_CMDFAIL_FLAG)) {
        return SDIO_CMDFAIL_FLAG;
    }
    return 0;
}

static uint32_t card_rca;
static uint64_t sector_count;
static int block_addressed;
static DSTATUS card_status = STA_NOINIT;
static int tf_probe(void)
{
    uint32_t cid[4], csd[4], ocr, rca, start, capacity_mib, size;
    uint32_t status;
    uint8_t cmd = 0;
    char name[6];
    uint32_t hcs = 0;
    const char *type;

    status = tf_command(cmd, 0, SDIO_RESPONSE_NO);
    if (status) goto failed;
    cmd = 8;
    status = tf_command(cmd, 0x1AA, SDIO_RESPONSE_SHORT);
    if (!status) {
        if ((SDIO2->rsp1 & 0xFFFU) != 0x1AAU) {
            printf("TF: CMD8 unexpected response %08lX\r\n", (unsigned long)SDIO2->rsp1);
            return 0;
        }
        hcs = 1UL << 30;
    } else if (status != SDIO_CMDTIMEOUT_FLAG) goto failed;

    start = wk_timebase_get();
    do {
        cmd = 55;
        status = tf_command(cmd, 0, SDIO_RESPONSE_SHORT);
        if (status) goto failed;
        if (!(SDIO2->rsp1 & (1U << 5))) {
            printf("TF: CMD55 rejected %08lX\r\n", (unsigned long)SDIO2->rsp1);
            return 0;
        }
        cmd = 41;
        status = tf_command(cmd, hcs | 0x00FF8000U, SDIO_RESPONSE_SHORT);
        if (status) goto failed;
        ocr = SDIO2->rsp1;
        if (ocr & (1UL << 31)) break;
        wk_delay_ms(10);
    } while (wk_timebase_get() - start < 1500U);
    if (!(ocr & (1UL << 31))) {
        printf("TF: ACMD41 card not ready\r\n");
        return 0;
    }
    cmd = 2;
    status = tf_command(cmd, 0, SDIO_RESPONSE_LONG);
    if (status) goto failed;
    cid[0] = SDIO2->rsp1; cid[1] = SDIO2->rsp2;
    cid[2] = SDIO2->rsp3; cid[3] = SDIO2->rsp4;
    cmd = 3;
    status = tf_command(cmd, 0, SDIO_RESPONSE_SHORT);
    if (status) goto failed;
    rca = SDIO2->rsp1 & 0xFFFF0000U;
    if (!rca || (SDIO2->rsp1 & 0xE000U)) {
        printf("TF: CMD3 invalid RCA/status %08lX\r\n", (unsigned long)SDIO2->rsp1);
        return 0;
    }
    cmd = 9;
    status = tf_command(cmd, rca, SDIO_RESPONSE_LONG);
    if (status) goto failed;
    csd[0] = SDIO2->rsp1; csd[1] = SDIO2->rsp2;
    csd[2] = SDIO2->rsp3; csd[3] = SDIO2->rsp4;
    switch (csd[0] >> 30) {
    case 0:
        size = ((csd[1] & 0x3FFU) << 2) | (csd[2] >> 30);
        sector_count = ((uint64_t)(size + 1U) <<
            (((csd[2] >> 15) & 7U) + 2U + ((csd[1] >> 16) & 15U))) >> 9;
        capacity_mib = (uint32_t)(sector_count >> 11);
        type = "SDSC";
        break;
    case 1:
        size = ((csd[1] & 0x3FU) << 16) | (csd[2] >> 16);
        sector_count = (uint64_t)(size + 1U) * 1024U;
        capacity_mib = (uint32_t)(sector_count >> 11);
        type = size < 65536U ? "SDHC" : "SDXC";
        break;
    default:
        printf("TF: unsupported CSD version %lu\r\n", (unsigned long)(csd[0] >> 30));
        return 0;
    }
    name[0] = (char)cid[0];
    name[1] = (char)(cid[1] >> 24);
    name[2] = (char)(cid[1] >> 16);
    name[3] = (char)(cid[1] >> 8);
    name[4] = (char)cid[1];
    name[5] = 0;
    printf("TF: %s, %lu MiB, product=%.5s, MID=%02lX, serial=%08lX\r\n",
           type, (unsigned long)capacity_mib, name, (unsigned long)(cid[0] >> 24),
           (unsigned long)((cid[2] << 8) | (cid[3] >> 24)));
    card_rca = rca;
    block_addressed = (ocr & (1UL << 30)) != 0;
    return 1;
failed:
    printf("TF: CMD%u %s (check card, CLK/CMD and 3V3)\r\n", (unsigned)cmd,
           status == SDIO_CMDTIMEOUT_FLAG ? "timeout" : "CRC error");
    return 0;
}

#define R1_ERRORS 0xFDFFE008UL
#define DATA_ERRORS (SDIO_DTFAIL_FLAG | SDIO_DTTIMEOUT_FLAG | SDIO_RXERRO_FLAG | SDIO_TXERRU_FLAG | SDIO_SBITERR_FLAG)
#define DATA_FLAGS (DATA_ERRORS | SDIO_DTCMPL_FLAG | SDIO_DTBLKCMPL_FLAG)

static int command_r1(uint8_t cmd, uint32_t arg)
{
    return tf_command(cmd, arg, SDIO_RESPONSE_SHORT) == 0 &&
           !(SDIO2->rsp1 & R1_ERRORS);
}

static int card_ready(void)
{
    uint32_t start = wk_timebase_get();
    do {
        if (!command_r1(13, card_rca)) return 0;
        /* READY_FOR_DATA and CURRENT_STATE == TRAN. */
        if ((SDIO2->rsp1 & 0x1F00U) == 0x0900U) return 1;
    } while (wk_timebase_get() - start < 1000U);
    return 0;
}

static unsigned active_width;
static unsigned last_read_bytes;

static int check_sd_status_width(void)
{
    sdio_data_struct_type data;
    uint32_t flags, start, word, first_word = 0;
    unsigned bytes = 0;
    unsigned expected = active_width == 4 ? 2U : 0U;
    if (!command_r1(55, card_rca) || !(SDIO2->rsp1 & (1U << 5))) {
        printf("TF: %u-bit ACMD13 prefix failed\r\n", active_width);
        return 0;
    }
    data.timeout = 0xFFFFFFFFU;
    data.data_length = 64;
    data.block_size = SDIO_DATA_BLOCK_SIZE_64B;
    data.transfer_mode = SDIO_DATA_BLOCK_TRANSFER;
    data.transfer_direction = SDIO_DATA_TRANSFER_TO_CONTROLLER;
    sdio_flag_clear(SDIO2, DATA_FLAGS);
    sdio_data_config(SDIO2, &data);
    sdio_data_state_machine_enable(SDIO2, TRUE);
    if (!command_r1(13, 0)) {
        sdio_data_state_machine_enable(SDIO2, FALSE);
        printf("TF: %u-bit ACMD13 command failed, STS=%08lX\r\n",
               active_width, (unsigned long)SDIO2->sts);
        return 0;
    }
    start = wk_timebase_get();
    do {
        flags = SDIO2->sts;
        if (flags & DATA_ERRORS) break;
        if ((flags & SDIO_RXBUF_FLAG) && bytes < 64U) {
            word = sdio_data_read(SDIO2);
            if (bytes == 0) first_word = word;
            bytes += sizeof(word);
        }
        if ((flags & SDIO_DTCMPL_FLAG) && bytes == 64U) {
            unsigned width = (first_word >> 6) & 3U;
            sdio_data_state_machine_enable(SDIO2, FALSE);
            printf("TF: %u-bit ACMD13 CRC OK, DAT_BUS_WIDTH=%u\r\n",
                   active_width, width);
            return width == expected;
        }
    } while (wk_timebase_get() - start < 1000U);
    sdio_data_state_machine_enable(SDIO2, FALSE);
    printf("TF: %u-bit ACMD13 data failed, bytes=%u STS=%08lX, width unknown\r\n",
           active_width, bytes, (unsigned long)flags);
    return 0;
}

static unsigned sample_nibble(const BYTE *data, unsigned index)
{
    return (index & 1U) ? data[index / 2U] & 15U : data[index / 2U] >> 4;
}

/* Use the same interior samples for all three alignment hypotheses. */
static void report_sample_alignment(const BYTE *reference, const BYTE *wide, unsigned bytes)
{
    unsigned i, lane, src, received, aligned;
    unsigned samples = bytes * 2U;
    unsigned differences[3] = {0};
    unsigned candidates[4] = {15, 15, 15, 15};
    if (samples < 4U) return;
    for (i = 1; i + 1U < samples; ++i) {
        received = sample_nibble(wide, i);
        aligned = sample_nibble(reference, i);
        differences[0] += received != sample_nibble(reference, i - 1U);
        differences[1] += received != aligned;
        differences[2] += received != sample_nibble(reference, i + 1U);
        for (lane = 0; lane < 4; ++lane) {
            for (src = 0; src < 4; ++src) {
                if (((received >> lane) ^ (aligned >> src)) & 1U) {
                    candidates[lane] &= ~(1U << src);
                }
            }
        }
    }
    printf("TF: nibble errors prev/same/next=%u/%u/%u of %u\r\n",
           differences[0], differences[1], differences[2], samples - 2U);
    printf("TF: exact source masks for RX D0/D1/D2/D3=%X/%X/%X/%X\r\n",
           candidates[0], candidates[1], candidates[2], candidates[3]);
}

/* Compare only bytes actually received; the SDIO CRC flag has no lane index. */
static void report_read_difference(const BYTE *reference, const BYTE *wide, unsigned length)
{
    unsigned i, delta, lane_mask = 0, mismatches = 0;
    for (i = 0; i < length; ++i) {
        delta = reference[i] ^ wide[i];
        if (delta) {
            if (!mismatches) {
                printf("TF: first mismatch byte %u: 1-bit=%02X 4-bit=%02X\r\n",
                       i, (unsigned)reference[i], (unsigned)wide[i]);
            }
            ++mismatches;
            lane_mask |= (delta | (delta >> 4)) & 15U;
        }
    }
    printf("TF: compared %u bytes, different=%u, DAT XOR mask=0x%X\r\n",
           length, mismatches, lane_mask);
    report_sample_alignment(reference, wide, length);
    /* Print after the transfer so UART latency cannot affect FIFO service. */
    for (i = 0; i < length; i += 16U) {
        unsigned j, end = i + 16U;
        if (end > length) end = length;
        printf("TF: off=%03u REF", i);
        for (j = i; j < end; ++j) printf(" %02X", (unsigned)reference[j]);
        printf(" RX");
        for (j = i; j < end; ++j) printf(" %02X", (unsigned)wide[j]);
        printf("\r\n");
    }
}
static DRESULT transfer_sector(LBA_t sector, BYTE *dst, const BYTE *src);

static int switch_to_four_bit(void)
{
    uint32_t status, response, index, width;
    if (!command_r1(55, card_rca) || SDIO2->rspcmd_bit.rspcmd != 55U ||
        !(SDIO2->rsp1 & (1U << 5))) {
        printf("TF: CMD55 before ACMD6 failed\r\n");
        return 0;
    }
    status = tf_command(6, 2, SDIO_RESPONSE_SHORT);
    if (status) {
        printf("TF: ACMD6 response failed, flags=%08lX\r\n", (unsigned long)status);
        return 0;
    }
    response = SDIO2->rsp1;
    index = SDIO2->rspcmd_bit.rspcmd;
    printf("TF: ACMD6 response index=%lu R1=%08lX\r\n",
           (unsigned long)index, (unsigned long)response);
    if (index != 6U || (response & R1_ERRORS)) return 0;

    sdio_clock_enable(SDIO2, FALSE);
    sdio_clock_config(SDIO2, 1023U, SDIO_CLOCK_EDGE_FALLING);
    sdio_bus_width_config(SDIO2, SDIO_BUS_WIDTH_D4);
    sdio_clock_enable(SDIO2, TRUE);
    width = SDIO2->clkctrl_bit.busws;
    printf("TF: SDIO2 BUSWS=%lu DMAEN=%lu\r\n", (unsigned long)width,
           (unsigned long)SDIO2->dtctrl_bit.dmaen);
    if (width != SDIO_BUS_WIDTH_D4) return 0;
    active_width = 4;
    return check_sd_status_width();
}

DSTATUS disk_initialize(BYTE drive)
{
    static const LBA_t probe_sectors[] = {0, 32};
    static BYTE reference[2][512], wide[512];
    unsigned i;
    DRESULT result;
    unsigned retry = 0;
    if (drive != 0) return STA_NOINIT;
initialize_card:
    active_width = 1;
    card_status = STA_NOINIT;
    printf("TF: probe order: 1-bit 0,32 (div=718); 4-bit 32,0 (div=1023)\r\n");
    tf_bus_init();
    if (!tf_probe()) return card_status;
    if (!command_r1(7, card_rca) || !card_ready() ||
        (!block_addressed && !command_r1(16, 512))) {
        printf("TF: card selection or block length setup failed\r\n");
        return card_status;
    }
    for (i = 0; i < sizeof(probe_sectors) / sizeof(probe_sectors[0]); ++i) {
        if (transfer_sector(probe_sectors[i], reference[i], NULL) != RES_OK) return card_status;
        printf("TF: 1-bit sector %lu read OK\r\n", (unsigned long)probe_sectors[i]);
    }
    if (transfer_sector(32, wide, NULL) != RES_OK) return card_status;
    if (memcmp(reference[1], wide, sizeof(wide)) != 0) {
        printf("TF: 1-bit sector 32 repeat differs\r\n");
        return card_status;
    }
    printf("TF: 1-bit sector 32 repeat identical (512 bytes)\r\n");
    if (!check_sd_status_width()) return card_status;
    if (!switch_to_four_bit()) {
        if (retry) return card_status;
        retry = 1;
        printf("TF: 4-bit switch unconfirmed, restarting from CMD0 once\r\n");
        goto initialize_card;
    }
    for (i = sizeof(probe_sectors) / sizeof(probe_sectors[0]); i > 0; ) {
        --i;
        result = transfer_sector(probe_sectors[i], wide, NULL);
        if (result != RES_OK || memcmp(reference[i], wide, sizeof(wide)) != 0) {
            printf("TF: 4-bit comparison failed at sector %lu\r\n", (unsigned long)probe_sectors[i]);
            report_read_difference(reference[i], wide, last_read_bytes);
            return card_status;
        }
        printf("TF: 4-bit sector %lu matches 1-bit reference\r\n", (unsigned long)probe_sectors[i]);
    }
    /* Keep the four-bit test clock for subsequent transfers. */
    card_status = 0;
    return card_status;
}

DSTATUS disk_status(BYTE drive)
{
    return drive == 0 ? card_status : STA_NOINIT;
}

static DRESULT transfer_sector(LBA_t sector, BYTE *dst, const BYTE *src)
{
    const int writing = src != NULL;
    uint32_t addr = block_addressed ? (uint32_t)sector : (uint32_t)sector * 512U;
    uint32_t start, flags, word;
    unsigned bytes = 0;
    sdio_data_struct_type data;

    last_read_bytes = 0;
    data.timeout = 0xFFFFFFFFU;
    data.data_length = 512;
    data.block_size = SDIO_DATA_BLOCK_SIZE_512B;
    data.transfer_mode = SDIO_DATA_BLOCK_TRANSFER;
    data.transfer_direction = writing ? SDIO_DATA_TRANSFER_TO_CARD : SDIO_DATA_TRANSFER_TO_CONTROLLER;
    sdio_flag_clear(SDIO2, DATA_FLAGS);
    sdio_data_config(SDIO2, &data);
    if (!writing) sdio_data_state_machine_enable(SDIO2, TRUE);
    if (!command_r1(writing ? 24 : 17, addr)) goto failed;
    if (writing) sdio_data_state_machine_enable(SDIO2, TRUE);

    start = wk_timebase_get();
    do {
        flags = SDIO2->sts;
        if (flags & DATA_ERRORS) goto failed;
        if (!writing && bytes < 512 && (flags & SDIO_RXBUF_FLAG)) {
            word = sdio_data_read(SDIO2);
            memcpy(dst + bytes, &word, sizeof(word));
            bytes += sizeof(word);
        } else if (writing && bytes < 512 && (flags & SDIO_TXBUFH_FLAG)) {
            unsigned i;
            for (i = 0; i < 8; ++i) {
                memcpy(&word, src + bytes, sizeof(word));
                sdio_data_write(SDIO2, word);
                bytes += sizeof(word);
            }
        }
        if ((flags & SDIO_DTCMPL_FLAG) && bytes == 512) {
            sdio_data_state_machine_enable(SDIO2, FALSE);
            if (!writing) last_read_bytes = bytes;
            if (writing && !card_ready()) goto failed;
            return RES_OK;
        }
    } while (wk_timebase_get() - start < 1000U);
failed:
    flags = SDIO2->sts;
    if (!writing) last_read_bytes = bytes;
    printf("TF: %u-bit CMD%u sector %lu failed, SDIO status %08lX\r\n",
           active_width, writing ? 24U : 17U, (unsigned long)sector, (unsigned long)flags);
    sdio_data_state_machine_enable(SDIO2, FALSE);
    card_status = STA_NOINIT;
    return RES_ERROR;
}

static DRESULT transfer(BYTE drive, LBA_t sector, UINT count, BYTE *dst, const BYTE *src)
{
    if (drive != 0 || count == 0 || (!src && !dst)) return RES_PARERR;
    if (card_status) return RES_NOTRDY;
    if ((uint64_t)sector + count > sector_count) return RES_PARERR;
    while (count--) {
        DRESULT result = transfer_sector(sector++, dst, src);
        if (result != RES_OK) return result;
        if (dst) dst += 512;
        if (src) src += 512;
    }
    return RES_OK;
}

DRESULT disk_read(BYTE drive, BYTE *buf, LBA_t sector, UINT count)
{
    return transfer(drive, sector, count, buf, NULL);
}

DRESULT disk_write(BYTE drive, const BYTE *buf, LBA_t sector, UINT count)
{
    return transfer(drive, sector, count, NULL, buf);
}

DRESULT disk_ioctl(BYTE drive, BYTE cmd, void *buf)
{
    if (drive != 0) return RES_PARERR;
    if (card_status) return RES_NOTRDY;
    if (cmd == CTRL_SYNC) return card_ready() ? RES_OK : RES_ERROR;
    if (!buf) return RES_PARERR;
    switch (cmd) {
    case GET_SECTOR_SIZE: *(WORD *)buf = 512; return RES_OK;
    case GET_SECTOR_COUNT:
        if (sector_count > (LBA_t)-1) return RES_PARERR;
        *(LBA_t *)buf = (LBA_t)sector_count;
        return RES_OK;
    default: return RES_PARERR;
    }
}
