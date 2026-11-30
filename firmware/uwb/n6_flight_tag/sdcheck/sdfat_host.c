/* sdfat.c 를 PC 에서 디스크 이미지로 시험하는 작은 프로그램 (sdcheck/test_sdfat.py 가 쓴다). */
#include <stdio.h>
#include <string.h>
#include "sdfat.h"

static FILE *image;
static unsigned long reads;

static int read_block(uint32_t block, uint8_t *buffer)
{
    ++reads;
    if (fseek(image, (long)block * 512L, SEEK_SET) != 0) {
        return 1;
    }
    return fread(buffer, 1, 512, image) == 512 ? 0 : 1;
}

int main(int argc, char **argv)
{
    struct sdfat_file file;
    if (argc != 3 || strlen(argv[2]) != 11 || (image = fopen(argv[1], "rb")) == NULL) {
        fprintf(stderr, "usage: sdfat_host <image> <11-char 8.3 name>\n");
        return 2;
    }
    const enum sdfat_result result = sdfat_locate(read_block, argv[2], &file);
    const unsigned long locate_reads = reads;
    uint32_t end = 0;
    if (result == SDFAT_OK) {
        end = sdfat_find_end(read_block, &file);
    }
    printf("%s first_block=%lu blocks=%lu cluster_blocks=%lu partition=%lu root_entries=%lu end=%lu reads=%lu/%lu\n",
           sdfat_result_name(result), (unsigned long)file.first_block, (unsigned long)file.blocks,
           (unsigned long)file.cluster_blocks, (unsigned long)file.partition_start, (unsigned long)file.root_entries,
           (unsigned long)end, locate_reads, reads - locate_reads);
    fclose(image);
    return 0;
}
