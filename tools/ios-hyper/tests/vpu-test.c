/*
 * The video coder's start (drivers/board/video_sm8735.inc), its parts that touch no register: the firmware's file, the queues,
 * the first message and the page tables, the last walked as the SMMU walks them.
 * cc -fsanitize=address,undefined -Wall -I drivers/board tools/ios-hyper/tests/vpu-test.c && ./a.out firmware/onyx/fw/vpu30_2v.mbn
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define VPU_HOST_TEST 1
#include "video_sm8735.inc"

static int failed;
#define CHECK(x) do { if (!(x)) { printf("FAIL %s:%d: %s\n", __FILE__, __LINE__, #x); failed++; } } while (0)

static uint64_t tables[VPU_TABLES * 512];
static uint64_t table_at(uint32_t n) { return 0x880000000ull + n * 4096; }
static uint64_t page_at(uint32_t off) { return 0x900000000ull + (uint64_t)(off / 16384) * 0x10000 + off % 16384; }   /* 16 KB pages apart */

static uint64_t
walk(uint32_t va)
{
	uint64_t *t = tables;

	for (int shift = 30; shift > 12; shift -= 9) {
		const uint64_t e = t[va >> shift & 511];

		if ((e & 3) != 3) return 0;
		t = tables + ((e & 0xfffffffff000ull) - table_at(0)) / 8;
		if (t < tables || t >= tables + VPU_TABLES * 512) return 0;
	}
	return t[va >> 12 & 511];
}

int
main(int argc, char **argv)
{
	static uint32_t ring[VPU_Q_WORDS], words[1024], got[1024];
	struct vpu_queue q = { 0 };
	struct vpu_image im;
	uint32_t count, mapped = 0;
	FILE *f = argc > 1 ? fopen(argv[1], "rb") : NULL;

	/* the firmware, whole, then broken in every way its headers can be */
	CHECK(f != NULL);
	if (f != NULL) {
		static uint8_t file[4 << 20];
		struct vpu_image whole;
		const size_t size = fread(file, 1, sizeof(file), f);
		uint32_t good = 0;

		fclose(f);
		CHECK(vpu_image_read(file, size, VPU_MEMORY_SIZE, &im));
		whole = im;
		CHECK(im.headers == 0x2f4 && im.hashes == 0x12c8 && im.hashes_at == 0x238000 && im.base == 0x0f500000);
		CHECK(im.span <= VPU_MEMORY_SIZE && im.pieces > 3);
		for (uint32_t i = 0; i < im.pieces; i++) {
			CHECK(im.piece[i].to + (uint64_t)im.piece[i].whole <= im.span);
			CHECK(im.piece[i].from + (uint64_t)im.piece[i].bytes <= size);
		}
		CHECK(!vpu_image_read(file, size, im.span - 4096, &im));
		CHECK(!vpu_image_read(file, 51, VPU_MEMORY_SIZE, &im) && !vpu_image_read(NULL, 0, VPU_MEMORY_SIZE, &im));
		srand(1);
		for (int n = 0; n < 200000; n++) {
			uint8_t head[0x2f4];
			struct vpu_image x;

			memcpy(head, file, sizeof(head));
			for (int k = 0; k < 3; k++) file[rand() % sizeof(head)] = rand();
			if (vpu_image_read(file, size, VPU_MEMORY_SIZE, &x)) {
				good++;
				for (uint32_t i = 0; i < x.pieces; i++) {
					if (x.piece[i].to + (uint64_t)x.piece[i].bytes > VPU_MEMORY_SIZE ||
					    x.piece[i].from + (uint64_t)x.piece[i].bytes > size) { CHECK(!"outside"); n = 200000; break; }
				}
			}
			memcpy(file, head, sizeof(head));
		}
		printf("firmware: %u pieces, %#x bytes; %u of 200000 broken headers still read, none outside\n", whole.pieces, whole.span, good);
	}

	/* the first message: whole, and each part found */
	count = vpu_first_message(words);
	CHECK(count * 4 == words[0] && count < 1024);
	CHECK(vpu_find(words, count, VPU_HFI_INIT) != NULL && vpu_find(words, count, VPU_HFI_VERSION) != NULL);
	CHECK(vpu_find(words, count, VPU_HFI_SETTING(6)) != NULL && vpu_find(words, count, 0x1234) == NULL);
	CHECK(((const uint32_t *)(vpu_find(words, count, VPU_HFI_SETTING(2)) + 1))[0] == 16);
	CHECK(vpu_find(words, count - 1, VPU_HFI_INIT) == NULL);
	CHECK(VPU_Q_AT(0) + count * 4 < 16384);
	for (int n = 0; n < 100000; n++) {                      /* (a message of nonsense is read nowhere outside) */
		uint32_t *m = malloc(count * 4);

		memcpy(m, words, count * 4);
		m[8 + rand() % (count - 8)] = rand() % 5 ? rand() % 64 : rand();
		m[7] = rand();
		(void)vpu_find(m, count, 0x99);
		free(m);
	}

	/* the queues, round and round */
	for (int n = 0; n < 20000; n++) {
		CHECK(vpu_ring_put(&q, ring, words, count));
		CHECK(vpu_ring_take(&q, ring, got, 1024) == count && memcmp(words, got, count * 4) == 0);
	}
	CHECK(vpu_ring_take(&q, ring, got, 1024) == 0);
	for (count = 0; vpu_ring_put(&q, ring, words, words[0] / 4); count++) { }
	CHECK(count == (VPU_Q_WORDS - 1) / (words[0] / 4) && q.write != q.read);
	ring[q.read] = 3;
	CHECK(vpu_ring_take(&q, ring, got, 1024) == 0 && q.read == q.write);
	q.write = VPU_Q_WORDS;
	CHECK(vpu_ring_take(&q, ring, got, 1024) == 0 && !vpu_ring_put(&q, ring, words, 4));

	/* the tables: every page the coder may see, and no other */
	vpu_tables_fill(tables, table_at, page_at);
	for (uint64_t va = 0; va < 1ull << 32; va += 4096) {
		const uint64_t e = walk((uint32_t)va), phys = e & 0xfffffffff000ull;

		if ((e & 3) != 3) continue;
		mapped++;
		if (va >= VPU_IO_DEVICES) {
			CHECK((e >> 2 & 7) == 2 && phys == (va == 0xffade000u ? 0x17421000u : va == 0xffadf000u ? 0x00508000u : 0x0aae0000u));
		} else {
			CHECK((e >> 2 & 7) == 0 && va >= VPU_IO_QUEUES && phys == page_at((uint32_t)va - VPU_IO_QUEUES));
		}
	}
	CHECK(mapped == (VPU_QUEUES_SIZE + VPU_FAIL_SIZE) / 4096 + 3);
	CHECK(VPU_IO_FAIL == VPU_IO_QUEUES + VPU_QUEUES_SIZE && VPU_Q_AT(VPU_QUEUES) <= VPU_QUEUES_SIZE);
	printf("vpu: %u pages mapped, %d failed\n", mapped, failed);
	return failed != 0;
}
