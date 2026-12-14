#include "tf_info.h"
#include "wk_usart.h"
#include "ff.h"
#include "diskio.h"
#include <stdio.h>
#include <string.h>

static FATFS volume;

static void write_yolo_note(void)
{
    static FIL file;
    static char text[100 * 12];
    static char actual[sizeof(text)];
    const char line[] = "hello yolo\r\n";
    char *cursor = text;
    unsigned i;
    UINT written = 0, received = 0;
    FRESULT result, closed;

    result = f_mkdir("0:/temp");
    if (result != FR_OK && result != FR_EXIST) {
        printf("TF: mkdir 0:/temp failed (%u)\r\n", (unsigned)result);
        return;
    }
    for (i = 0; i < 100U; ++i) {
        memcpy(cursor, line, sizeof(line) - 1U);
        cursor += sizeof(line) - 1U;
    }
    result = f_open(&file, "0:/temp/yolo.md", FA_WRITE | FA_CREATE_ALWAYS);
    if (result != FR_OK) {
        printf("TF: create 0:/temp/yolo.md failed (%u)\r\n", (unsigned)result);
        return;
    }
    result = f_write(&file, text, sizeof(text), &written);
    closed = f_close(&file);
    if (result != FR_OK || written != sizeof(text) || closed != FR_OK) {
        printf("TF: write 0:/temp/yolo.md failed, write=%u bytes=%u/%u close=%u\r\n",
               (unsigned)result, written, (unsigned)sizeof(text), (unsigned)closed);
        return;
    }
    result = f_open(&file, "0:/temp/yolo.md", FA_READ);
    if (result != FR_OK) {
        printf("TF: reopen 0:/temp/yolo.md failed (%u)\r\n", (unsigned)result);
        return;
    }
    result = f_read(&file, actual, sizeof(actual), &received);
    closed = f_close(&file);
    if (result != FR_OK || received != sizeof(text) || closed != FR_OK ||
        memcmp(text, actual, sizeof(text)) != 0) {
        printf("TF: verify 0:/temp/yolo.md failed, read=%u bytes=%u/%u close=%u\r\n",
               (unsigned)result, received, (unsigned)sizeof(text), (unsigned)closed);
        return;
    }
    printf("TF: wrote 0:/temp/yolo.md, hello yolo x100\r\n");
}

static int write_exact(FIL *file, const void *data, UINT size)
{
    UINT written = 0;
    return f_write(file, data, size, &written) == FR_OK && written == size;
}

static int read_exact(FIL *file, const void *data, UINT size)
{
    static BYTE chunk[128];
    const BYTE *cursor = data;

    while (size) {
        UINT step = size > sizeof(chunk) ? (UINT)sizeof(chunk) : size;
        UINT got = 0;
        if (f_read(file, chunk, step, &got) != FR_OK || got != step ||
            memcmp(chunk, cursor, step) != 0) {
            return 0;
        }
        cursor += step;
        size -= step;
    }
    return 1;
}

static int debug_index_of(const char *name, unsigned *index)
{
    unsigned value = 0;
    unsigned i;

    if ((name[0] != 'l' && name[0] != 'L') ||
        (name[1] != 'o' && name[1] != 'O') ||
        (name[2] != 'g' && name[2] != 'G')) return 0;
    for (i = 3; i <= 7; ++i) {
        if (name[i] < '0' || name[i] > '9') return 0;
        value = value * 10U + (unsigned)(name[i] - '0');
    }
    if (name[8] != '.' || name[12] != '\0' || !value) return 0;
    if ((name[9] != 't' && name[9] != 'T') ||
        (name[10] != 'x' && name[10] != 'X') ||
        (name[11] != 't' && name[11] != 'T')) return 0;
    *index = value;
    return 1;
}

static unsigned next_debug_index(void)
{
    DIR dir;
    static FILINFO entry;
    unsigned max_index = 0;
    FRESULT result = f_opendir(&dir, "0:/temp");

    if (result != FR_OK) return 0;
    for (;;) {
        unsigned index = 0;
        result = f_readdir(&dir, &entry);
        if (result != FR_OK || !entry.fname[0]) break;
        if (entry.fattrib & AM_DIR) continue;
        if (debug_index_of(entry.fname, &index) && index > max_index) max_index = index;
    }
    f_closedir(&dir);
    if (result != FR_OK || max_index >= 99999U) return 0;
    return max_index + 1U;
}

static void write_debug_log(void)
{
    static FIL file;
    const char *log_data = wk_usart_log_data();
    unsigned log_len = wk_usart_log_length();
    unsigned index;
    char path[24];
    char header[32];
    char trailer[80];
    int header_len, trailer_len;
    int truncated = wk_usart_log_truncated();
    FRESULT result, closed;
    DWORD expected;

    result = f_mkdir("0:/temp");
    if (result != FR_OK && result != FR_EXIST) {
        printf("TF: mkdir 0:/temp failed (%u)\r\n", (unsigned)result);
        return;
    }
    index = next_debug_index();
    if (!index) {
        printf("TF: no free 0:/temp/lognnnnn.txt name\r\n");
        return;
    }
    header_len = snprintf(header, sizeof(header), "0:/temp/log%05u.txt\r\n", index);
    trailer_len = snprintf(trailer, sizeof(trailer),
                           "TF: saved 0:/temp/log%05u.txt, %u bytes%s\r\n",
                           index, log_len, truncated ? ", serial log truncated" : "");
    snprintf(path, sizeof(path), "0:/temp/log%05u.txt", index);
    if (header_len < 0 || trailer_len < 0 ||
        (unsigned)header_len >= sizeof(header) || (unsigned)trailer_len >= sizeof(trailer)) {
        printf("TF: name for debug log does not fit\r\n");
        return;
    }
    result = f_open(&file, path, FA_WRITE | FA_CREATE_NEW);
    if (result != FR_OK) {
        printf("TF: create %s failed (%u)\r\n", path, (unsigned)result);
        return;
    }
    if (!write_exact(&file, header, (UINT)header_len) ||
        (log_len && !write_exact(&file, log_data, (UINT)log_len)) ||
        !write_exact(&file, trailer, (UINT)trailer_len)) {
        closed = f_close(&file);
        printf("TF: write %s failed, close=%u\r\n", path, (unsigned)closed);
        return;
    }
    closed = f_close(&file);
    if (closed != FR_OK) {
        printf("TF: close %s failed (%u)\r\n", path, (unsigned)closed);
        return;
    }
    result = f_open(&file, path, FA_READ);
    expected = (DWORD)header_len + log_len + (DWORD)trailer_len;
    if (result != FR_OK || f_size(&file) != expected ||
        !read_exact(&file, header, (UINT)header_len) ||
        (log_len && !read_exact(&file, log_data, (UINT)log_len)) ||
        !read_exact(&file, trailer, (UINT)trailer_len)) {
        closed = f_close(&file);
        printf("TF: verify %s failed, open=%u close=%u\r\n",
               path, (unsigned)result, (unsigned)closed);
        return;
    }
    f_close(&file);
    printf("%s", trailer);
}

static void test_file_round_trip(void)
{
    static FIL file;
    static BYTE expected[1025], actual[1026];
    const UINT length = sizeof(expected);
    char path[24];
    unsigned index;
    UINT written = 0, received = 0;
    FRESULT result, closed;

    for (index = 0; index < length; ++index) {
        expected[index] = (BYTE)(index * 37U + (index >> 8));
    }
    for (index = 0; index < 10000U; ++index) {
        snprintf(path, sizeof(path), "0:/WIDE%04u.BIN", index);
        result = f_open(&file, path, FA_WRITE | FA_CREATE_NEW);
        if (result != FR_EXIST) break;
    }
    if (index == 10000U) {
        printf("TF RW FAIL: no free WIDEnnnn.BIN filename\r\n");
        return;
    }
    if (result != FR_OK) {
        printf("TF RW FAIL: create %s (%u)\r\n", path, (unsigned)result);
        return;
    }

    printf("TF RW: created %s\r\n", path);
    result = f_write(&file, expected, length, &written);
    closed = f_close(&file);
    if (result != FR_OK || written != length || closed != FR_OK) {
        printf("TF RW FAIL: write=%u bytes=%u/%u close=%u\r\n",
               (unsigned)result, written, length, (unsigned)closed);
        return;
    }
    result = f_open(&file, path, FA_READ);
    if (result != FR_OK) {
        printf("TF RW FAIL: reopen %s (%u)\r\n", path, (unsigned)result);
        return;
    }
    /* Ask for one extra byte so a longer-than-expected file also fails. */
    result = f_read(&file, actual, sizeof(actual), &received);
    closed = f_close(&file);
    if (result != FR_OK || received != length || closed != FR_OK) {
        printf("TF RW FAIL: read=%u bytes=%u/%u close=%u\r\n",
               (unsigned)result, received, length, (unsigned)closed);
        return;
    }
    if (memcmp(expected, actual, length) != 0) {
        printf("TF RW FAIL: %s content mismatch\r\n", path);
        return;
    }
    printf("TF 4-bit RW PASS: %s, wrote %u, read %u, identical\r\n", path, written, received);
}

void Tf_MountAndList(void)
{
    static const char *const types[] = {"unknown", "FAT12", "FAT16", "FAT32", "exFAT"};
    static FILINFO entry;
    DIR root;
    unsigned count = 0;
    FRESULT result = f_mount(&volume, "0:", 1);
    if (result != FR_OK) {
        printf("FatFs: mount failed (%u)%s\r\n", (unsigned)result,
               disk_status(0) & STA_NOINIT ? ", card I/O failed; filesystem undetermined" :
               result == FR_NO_FILESYSTEM ? ", no supported filesystem found" : "");
        return;
    }
    printf("FatFs: mounted %s, cluster %lu bytes, SDIO 4-bit\r\n", types[volume.fs_type],
           (unsigned long)volume.csize * 512U);
    write_yolo_note();
    result = f_opendir(&root, "0:/");
    if (result == FR_OK) {
        for (;;) {
            result = f_readdir(&root, &entry);
            if (result != FR_OK || !entry.fname[0]) break;
            if (count == 16U) {
                printf("FatFs: more entries omitted\r\n");
                break;
            }
            printf("  [%s] %s\r\n", (entry.fattrib & AM_DIR) ? "DIR" : "FILE", entry.fname);
            ++count;
        }
        f_closedir(&root);
        if (result == FR_OK && !count) printf("FatFs: root empty\r\n");
    }
    if (result != FR_OK) {
        printf("FatFs: root read failed (%u)\r\n", (unsigned)result);
        write_debug_log();
        return;
    }
    test_file_round_trip();
    write_debug_log();
}
