/*
 * Host tests of the cameras' picture processor (components/camera/src/camera_isp.c), as libhakios-media builds it: the
 * frames it takes and the photograph's rendering, which the capture device runs in pieces on dispatch's worker
 * threads. Its allocations are counted (malloc, calloc and free are this file's for it), and one of them can be
 * refused.
 *
 *   camera_isp_test                 the scenarios' names
 *   camera_isp_test SCENARIO        one scenario a process
 */
#define _POSIX_C_SOURCE 200809L
#include <fcntl.h>
#include <math.h>
#include <pthread.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include <sys/stat.h>

static pthread_mutex_t counted_lock = PTHREAD_MUTEX_INITIALIZER;
static long outstanding;        /* the processor's allocations not given back */
static int allocations;         /* made (or refused) since the scenario began */
static int refuse;              /* the allocation (from 1) to refuse; 0: none */

static void *
counted(void *p, bool asked)
{
	pthread_mutex_lock(&counted_lock);
	allocations += asked;
	if (asked && allocations == refuse) {
		free(p);
		p = NULL;
	}
	outstanding += p != NULL;
	pthread_mutex_unlock(&counted_lock);
	return p;
}

static void *
counted_malloc(size_t n)
{
	return counted(malloc(n), true);
}

static void *
counted_calloc(size_t n, size_t size)
{
	return counted(calloc(n, size), true);
}

static void
counted_free(void *p)
{
	if (p != NULL) {
		pthread_mutex_lock(&counted_lock);
		outstanding--;
		pthread_mutex_unlock(&counted_lock);
	}
	free(p);
}

#define malloc(n)       counted_malloc(n)
#define calloc(n, s)    counted_calloc(n, s)
#define free(p)         counted_free(p)
#include "../components/camera/src/camera_isp.c"
#undef malloc
#undef calloc
#undef free

static int failures, checks;

#define CHECK(cond, ...) do { \
	checks++; \
	if (!(cond)) { \
		failures++; \
		printf("FAIL %s:%d: %s: ", __FILE__, __LINE__, #cond); \
		printf(__VA_ARGS__); \
		printf("\n"); \
	} \
} while (0)

/* a frame as the kernel's header describes one, its RAW10 lines a grey ramp, in a buffer of exactly its size */
struct frame {
	struct hakios_camera_frame f;
	uint8_t *raw;
};

static void
frame_make(struct frame *fr, uint32_t width, uint32_t height, uint32_t stride)
{
	memset(fr, 0, sizeof(*fr));
	fr->f.header_bytes = sizeof(fr->f);
	fr->f.format = 1;
	fr->f.width = width;
	fr->f.height = height;
	fr->f.stride = stride;
	fr->f.black = 64;
	fr->f.gain = fr->f.gain_unity = 256;
	fr->raw = malloc((size_t)stride * height);
	for (size_t i = 0; i < (size_t)stride * height; i++) {
		fr->raw[i] = (uint8_t)(40 + i % 151);
	}
}

/* a picture's planes, each in a buffer of exactly its size, filled with a mark nothing renders over by chance */
struct picture {
	uint32_t width, height;
	size_t y_stride, uv_stride;
	uint8_t *y, *uv;
};

static void
picture_make(struct picture *p, uint32_t width, uint32_t height)
{
	p->width = width;
	p->height = height;
	p->y_stride = width;
	p->uv_stride = ((size_t)width + 1) / 2 * 2;
	p->y = malloc(p->y_stride * height);
	p->uv = malloc(p->uv_stride * ((height + 1) / 2));
	memset(p->y, 0xa5, p->y_stride * height);
	memset(p->uv, 0xa5, p->uv_stride * ((height + 1) / 2));
}

static bool
picture_untouched(const struct picture *p)
{
	for (size_t i = 0; i < p->y_stride * p->height; i++) {
		if (p->y[i] != 0xa5) {
			return false;
		}
	}
	for (size_t i = 0; i < p->uv_stride * ((p->height + 1) / 2); i++) {
		if (p->uv[i] != 0xa5) {
			return false;
		}
	}
	return true;
}

static void
picture_free(struct picture *p)
{
	free(p->y);
	free(p->uv);
}

static struct isp isp;

static void
still(const struct frame *fr, struct picture *p, uint32_t first, uint32_t end)
{
	isp_render_still_nv12(&isp, &fr->f, fr->raw, p->y, p->y_stride, p->uv, p->uv_stride, p->width, p->height, first, end, false);
}

/* ---- scenarios ---------------------------------------------------------------------------------- */

/*
 * The frames the processor takes: RAW10 only, at least 4x4, and lines of at least five bytes for every four pixels,
 * the last group's whole. Everything a stride one byte shorter would have read past is refused, the widths one
 * more than a multiple of 4 among them, which need a group more than half the width's cells do.
 */
static void
scenario_frames_taken(void)
{
	struct hakios_camera_frame f = { .format = 1, .width = 4000, .height = 3000, .stride = 5008 };

	CHECK(isp_frame_readable(&f), "the kernel's 4000x3000 frame, 16-byte lines");
	f.format = 0;
	CHECK(!isp_frame_readable(&f), "format 0");
	f.format = 2;
	CHECK(!isp_frame_readable(&f), "format 2");
	f.format = 1;
	for (uint32_t width = 1; width <= 4003; width += width < 40 ? 1 : 997) {
		uint32_t least = (width + 3) / 4 * 5;

		f.width = width;
		f.stride = least;
		CHECK(isp_frame_readable(&f) == (width >= 4), "width %u, stride %u", width, least);
		f.stride = least - 1;
		CHECK(!isp_frame_readable(&f), "width %u, stride %u (one short)", width, least - 1);
	}
	f.width = 4001;
	f.stride = ((4001 / 2 - 1) / 2) * 5 + 5;    /* (what cell() alone reads: unpack_line() reads one group further) */
	CHECK(!isp_frame_readable(&f), "width 4001, stride %u", f.stride);
	f.width = 4000;
	f.stride = 5000;
	for (uint32_t height = 0; height < 6; height++) {
		f.height = height;
		CHECK(isp_frame_readable(&f) == (height >= 4), "height %u", height);
	}
	f.height = 3000;
	f.width = 0;
	CHECK(!isp_frame_readable(&f), "no width");
	f.width = 0xffffffffu;
	f.stride = 0xffffffffu;
	CHECK(!isp_frame_readable(&f), "a width whose lines would not fit 32 bits");
}

/*
 * A refused frame is not read and nothing is drawn of it (the buffers are exactly the frame's and the picture's:
 * under the sanitizers a read past them fails the scenario); the smallest of every shape the processor takes,
 * odd widths and heights among them, at the least stride, is drawn whole, still and full, and every allocation
 * is given back.
 */
static void
scenario_odd_frames(void)
{
	static const uint32_t refused[][3] = {
		{ 4000, 3000, 4000 }, { 4001, 3000, 5000 }, { 4000, 1, 5008 }, { 4000, 3, 5008 }, { 3, 8, 5 }, { 64, 64, 79 },
	};
	struct frame fr;
	struct picture p;

	isp_init(&isp);
	for (size_t i = 0; i < sizeof(refused) / sizeof(refused[0]); i++) {
		frame_make(&fr, refused[i][0], refused[i][1], refused[i][2]);
		picture_make(&p, 64, 48);
		still(&fr, &p, 0, p.height);
		CHECK(picture_untouched(&p), "%ux%u, stride %u: drawn", refused[i][0], refused[i][1], refused[i][2]);
		picture_free(&p);
		picture_make(&p, refused[i][0] < 64 ? refused[i][0] : 64, refused[i][1] < 48 ? refused[i][1] : 48);
		isp_render_full_nv12(&isp, &fr.f, fr.raw, p.y, p.y_stride, p.uv, p.uv_stride, 0, p.height, false);
		CHECK(picture_untouched(&p), "%ux%u, stride %u: drawn in full", refused[i][0], refused[i][1], refused[i][2]);
		picture_free(&p);
		free(fr.raw);
	}
	for (uint32_t width = 4; width <= 13; width++) {
		for (uint32_t height = 4; height <= 7; height++) {
			frame_make(&fr, width, height, (width + 3) / 4 * 5);
			picture_make(&p, 2 * width + 1, 2 * height + 1);
			still(&fr, &p, 0, p.height);
			CHECK(!picture_untouched(&p), "%ux%u: not drawn", width, height);
			picture_free(&p);
			picture_make(&p, width, height);
			isp_render_full_nv12(&isp, &fr.f, fr.raw, p.y, p.y_stride, p.uv, p.uv_stride, 0, height, false);
			CHECK(!picture_untouched(&p), "%ux%u: not drawn in full", width, height);
			picture_free(&p);
			free(fr.raw);
		}
	}
	CHECK(outstanding == 0, "%ld allocations not given back", outstanding);
}

struct piece {
	const struct frame *fr;
	struct picture *p;
	uint32_t first, end;
};

static void *
piece(void *context)
{
	struct piece *pc = context;

	still(pc->fr, pc->p, pc->first, pc->end);
	return NULL;
}

/*
 * A photograph drawn in eight pieces, each on a thread of its own that then ends, as dispatch's workers come and
 * go: the same picture as drawn in one piece, and nothing of the processor's left allocated once each piece is
 * done -- the lines it works in were the thread's, kept when the thread ended, some 96 KB a thread at 4032.
 */
static void
scenario_still_in_pieces(void)
{
	struct frame fr;
	struct picture whole, pieces;
	pthread_t threads[8];
	struct piece pc[8];

	isp_init(&isp);
	isp.zoom = 1.5f;
	isp.turned = true;
	frame_make(&fr, 4032, 64, 5040);
	picture_make(&whole, 4032, 48);
	picture_make(&pieces, 4032, 48);
	still(&fr, &whole, 0, whole.height);
	CHECK(outstanding == 0, "%ld allocations not given back by a picture drawn whole", outstanding);
	for (int i = 0; i < 8; i++) {
		pc[i] = (struct piece){ &fr, &pieces, (uint32_t)i * 6, (uint32_t)i * 6 + 6 };
		CHECK(pthread_create(&threads[i], NULL, piece, &pc[i]) == 0, "thread %d", i);
	}
	for (int i = 0; i < 8; i++) {
		pthread_join(threads[i], NULL);
	}
	CHECK(outstanding == 0, "%ld allocations not given back once the pieces' threads ended", outstanding);
	CHECK(memcmp(whole.y, pieces.y, whole.y_stride * whole.height) == 0, "the pieces' luma is not the whole's");
	CHECK(memcmp(whole.uv, pieces.uv, whole.uv_stride * (whole.height / 2)) == 0, "the pieces' chroma is not the whole's");
	picture_free(&whole);
	picture_free(&pieces);
	free(fr.raw);
}

/* each of a render's allocations refused in turn: nothing drawn, nothing written through a null, nothing left allocated */
static void
scenario_no_memory(void)
{
	struct frame fr;
	struct picture p;
	int made;

	isp_init(&isp);
	frame_make(&fr, 64, 32, 80);
	picture_make(&p, 48, 32);
	allocations = 0;
	still(&fr, &p, 0, p.height);
	made = allocations;
	CHECK(made >= 1 && outstanding == 0, "a still: %d allocations, %ld not given back", made, outstanding);
	picture_free(&p);
	for (refuse = 1; refuse <= made; refuse++) {
		picture_make(&p, 48, 32);
		allocations = 0;
		still(&fr, &p, 0, p.height);
		CHECK(picture_untouched(&p), "a still, its allocation %d refused: drawn", refuse);
		CHECK(outstanding == 0, "a still, its allocation %d refused: %ld not given back", refuse, outstanding);
		picture_free(&p);
	}
	refuse = 0;
	picture_make(&p, 64, 32);
	allocations = 0;
	isp_render_full_nv12(&isp, &fr.f, fr.raw, p.y, p.y_stride, p.uv, p.uv_stride, 0, p.height, false);
	made = allocations;
	CHECK(made >= 1 && outstanding == 0, "in full: %d allocations, %ld not given back", made, outstanding);
	picture_free(&p);
	for (refuse = 1; refuse <= made; refuse++) {
		picture_make(&p, 64, 32);
		allocations = 0;
		isp_render_full_nv12(&isp, &fr.f, fr.raw, p.y, p.y_stride, p.uv, p.uv_stride, 0, p.height, false);
		CHECK(picture_untouched(&p), "in full, its allocation %d refused: drawn", refuse);
		CHECK(outstanding == 0, "in full, its allocation %d refused: %ld not given back", refuse, outstanding);
		picture_free(&p);
	}
	refuse = 0;
	free(fr.raw);
}

/*
 * The exposure against a made-up scene and a sensor that shows a write two frames later and says so (isp->steady): from dark to
 * the sun, then four times as bright at once. It gets there, and does not go up and down on the way or once there.
 */
static void
scenario_steady_exposure(void)
{
	static const struct { uint32_t min, max, margin, unity, most, ns; } of[] = {
		{ 3900, 7800, 56, 256, 4096, 8547 }, { 3168, 6336, 56, 256, 4096, 5261 }, { 3333, 6666, 4, 256, 4088, 10000 },
		{ 2504, 5008, 20, 16, 248, 13279 },
	};

	for (unsigned c = 0; c < sizeof(of) / sizeof(of[0]); c++) {
		for (double light = 0.05; light < 200; light *= 5) {
			uint32_t lines[4], gain[4];
			double before = 0;
			int way = 0, turns = 0, wrong = 0;

			isp_init(&isp);
			isp.steady = true;
			isp.hz = 50;
			for (int i = 0; i < 4; i++) {
				lines[i] = of[c].min - of[c].margin;
				gain[i] = of[c].unity * 4;
			}
			for (int t = 0; t < 160; t++) {
				struct hakios_camera_frame f = { .exposure_lines = lines[0], .gain = gain[0], .gain_unity = of[c].unity,
					.gain_max = of[c].most, .frame_lines_min = of[c].min, .frame_lines_max = of[c].max,
					.margin = of[c].margin, .line_ns = of[c].ns };
				struct isp_stats s = { .cells = 1000 };
				struct hakios_camera_command cmd = { 0 };
				double level = 30 * light * (t < 80 ? 1 : 4) * lines[0] * of[c].ns / 33e6 * gain[0] / of[c].unity;
				int d;

				level = level > 959 ? 959 : level;
				s.mean[1] = level;
				s.bright = level * 3 > 943 ? 952 : level * 3;
				bool asked = isp_ae(&isp, &f, &s, &cmd);

				level *= isp.digital;
				d = t == 80 || before == 0 ? 0 : level > before * 1.06 ? 1 : level < before * 0.94 ? -1 : 0;
				way = t == 80 ? 0 : way;
				turns += d != 0 && way != 0 && d != way;
				way = d != 0 ? d : way;
				before = level;
				wrong += (t > 60 && t < 80) || t > 140 ? level < 0.8 * 0.11 * 959 || level > 1.25 * 0.11 * 959 : 0;
				memmove(lines, lines + 1, 3 * sizeof(lines[0]));
				memmove(gain, gain + 1, 3 * sizeof(gain[0]));
				if (asked) {
					CHECK(cmd.a >= 8 && cmd.a <= of[c].max - of[c].margin && cmd.b >= of[c].unity && cmd.b <= of[c].most,
					    "sensor %u, light %.2f: %u lines, gain %u asked", c, light, cmd.a, cmd.b);
					lines[3] = cmd.a;
					gain[3] = cmd.b;
				}
			}
			CHECK(turns == 0 && wrong == 0, "sensor %u, light %.2f: turned back %d times, %d frames too bright or dark", c, light,
			    turns, wrong);
		}
	}
}

/* a picture finished in pieces is the picture finished at once; a flat field keeps its level and loses its grain; an edge stays */
static void
scenario_finished(void)
{
	static const uint32_t sizes[][4] = { { 200, 150, 160, 120 }, { 64, 48, 64, 48 }, { 9, 7, 5, 5 }, { 4, 4, 4, 4 }, { 128, 96, 64, 48 },
		{ 201, 151, 161, 121 } };

	for (unsigned k = 0; k < sizeof(sizes) / sizeof(sizes[0]); k++) {
		const uint32_t sw = sizes[k][0], sh = sizes[k][1], w = sizes[k][2], h = sizes[k][3];
		const size_t ss = (sw + 3) & ~3u, ds = (w + 1) & ~1u, dc = (h + 1) / 2;
		uint8_t *from = malloc(ss * sh + ss * ((sh + 1) / 2)), *a = malloc(ds * (h + dc)), *b = malloc(ds * (h + dc));
		struct isp_finish j = { from, from + ss * sh, ss, ss, sw, sh, w, h, 4, 0.5f, false };
		double sum = 0, square = 0;
		int n = 0;

		for (size_t i = 0; i < ss * sh; i++) {
			from[i] = (uint8_t)((i % ss < sw / 2 ? 80 : 180) + (int)(i * 7919 % 9) - 4);
		}
		memset(from + ss * sh, 128, ss * ((sh + 1) / 2));
		memset(a, 0, ds * (h + dc));
		memset(b, 0, ds * (h + dc));
		isp_finish_nv12(&j, a, ds, a + ds * h, ds, 0, h);
		for (uint32_t row = 0; row < h; row += 6) {
			isp_finish_nv12(&j, b, ds, b + ds * h, ds, row, row + 6 < h ? row + 6 : h);
		}
		CHECK(memcmp(a, b, ds * (h + dc)) == 0, "%ux%u: in pieces another picture", w, h);
		CHECK(a[ds * h] == 128 && a[ds * h + 1] == 128, "%ux%u: grey has got a colour", w, h);
		for (uint32_t y = 0; w > 40 && y < h; y++) {
			for (uint32_t x = 0; x < w / 2 - 4; x++, n++) {
				sum += a[y * ds + x];
				square += (double)a[y * ds + x] * a[y * ds + x];
			}
		}
		if (n > 0) {
			double mean = sum / n, grain = sqrt(square / n - mean * mean);

			CHECK(fabs(mean - 80) < 1.5 && grain < 2.0, "%ux%u: level %.1f of 80, grain %.2f of 2.58", w, h, mean, grain);
			CHECK(a[(h / 2) * ds + w / 2 + 3] - a[(h / 2) * ds + w / 2 - 4] > 80, "%ux%u: the edge is gone", w, h);
		}
		free(from);
		free(a);
		free(b);
	}
}

/* isp_render_cells() makes what isp_render_nv12() makes at the cells' size, whole or in pieces, and refuses what is not there */
static void
scenario_cells(void)
{
	static const struct { uint32_t w, h, turned, bayer; float zoom; bool video, shade; } of[] = {
		{ 256, 192, 0, 3, 1, false, true }, { 256, 192, 1, 0, 1, true, true }, { 648, 486, 1, 1, 1, false, false },
		{ 408, 306, 0, 2, 2.5f, false, true }, { 1024, 640, 0, 3, 1.3f, true, true } };

	for (unsigned k = 0; k < sizeof(of) / sizeof(of[0]); k++) {
		const uint32_t w = of[k].w & ~7u, h = of[k].h & ~3u, stride = w / 4 * 5;
		struct hakios_camera_frame f = { .header_bytes = sizeof(f), .width = w, .height = h, .stride = stride, .format = 1,
			.bayer = of[k].bayer, .black = 64, .gain = 256, .gain_unity = 256 };
		uint8_t *raw = malloc((size_t)stride * h);
		struct isp_cells c;
		int worst = 0;

		for (size_t i = 0; i < (size_t)stride * h; i++) {
			raw[i] = (uint8_t)(i * 2654435761u >> 24);
		}
		isp_init(&isp);
		isp.wb[0] = 1.9f;
		isp.wb[2] = 1.6f;
		isp.turned = of[k].turned;
		isp.zoom = of[k].zoom;
		isp_set_ccm(&isp, (const float[9]){ 1.6f, -0.5f, -0.1f, -0.2f, 1.4f, -0.2f, 0, -0.6f, 1.6f });
		isp.lsc.on = of[k].shade;
		for (int i = 0; i < 3 * LSC_H * LSC_W; i++) {
			(&isp.lsc.gain[0][0][0])[i] = 1 + (float)(i % 29) / 20;
		}
		isp_cells_for(&isp, &f, w / 2, h / 2, &c);
		CHECK(c.skip == 1 && c.x0 + c.width <= w / 2 && c.y0 + c.height <= h / 2, "%u: %ux%u at %u,%u", k, c.width, c.height, c.x0, c.y0);

		const size_t len = (size_t)c.width * c.height * 3 / 2;
		uint8_t *a = calloc(1, len), *b = calloc(1, len), *p = calloc(1, len);

		CHECK(isp_render_cells(&isp, &f, raw, &c, a, c.width, a + (size_t)c.width * c.height, c.width, 0, c.height, of[k].video), "made");
		for (uint32_t row = 0; row < c.height; row += 10) {
			isp_render_cells(&isp, &f, raw, &c, p, c.width, p + (size_t)c.width * c.height, c.width, row, row + 10, of[k].video);
		}
		CHECK(memcmp(a, p, len) == 0, "%u: in pieces another picture", k);
		if (of[k].zoom == 1) {
			isp_render_nv12(&isp, &f, raw, b, c.width, b + (size_t)c.width * c.height, c.width, c.width, c.height, 0, c.height,
			    of[k].video);
			for (size_t i = 0; i < len; i++) {
				worst = abs(a[i] - b[i]) > worst ? abs(a[i] - b[i]) : worst;
			}
			CHECK(worst <= 1, "%u: %d steps off isp_render_nv12()", k, worst);
		}
		isp_cells_for(&isp, &f, 32, 24, &c);
		CHECK(c.x0 + c.width * c.skip <= w / 2 && c.y0 + c.height * c.skip <= h / 2 && c.width >= 32, "%u: small: %ux%u by %u", k,
		    c.width, c.height, c.skip);
		c.x0 = w / 2;
		CHECK(!isp_render_cells(&isp, &f, raw, &c, a, c.width, a, c.width, 0, 2, false), "%u: past the sensor", k);
		free(raw);
		free(a);
		free(b);
		free(p);
	}
}

/* (2026-12-23) a camera started in the dark: the tuning's light, not the sensor's green; the colours fade there and come back */
static void
scenario_dark(void)
{
	struct isp_tuning tuning = { .refs = 3, .ref = { { 0.5f, 0.7f }, { 0.6f, 0.5f }, { 0.8f, 0.4f } } };
	struct hakios_camera_frame f = { .sequence = 1 };
	struct isp_stats dim = { .cells = 1000, .mean = { 2.2, 3, 2.1 } }, lit = { .cells = 1000, .grey_cells = 900, .grey = { 0.6, 0.5 }, .mean = { 60, 100, 50 } };
	static struct isp isp;

	isp_init(&isp);
	isp.dark = true;
	isp.tuning = &tuning;
	for (int i = 0; i < 40; i++, f.sequence++) {
		isp_awb(&isp, &f, &dim);
	}
	CHECK(fabsf(isp.wb[0] - 1 / 0.6f) < 0.01f && fabsf(isp.wb[2] - 2) < 0.01f, "gains %f %f in the dark\n", isp.wb[0], isp.wb[2]);
	CHECK(isp.light > 2.9f && isp.light < 3.1f, "light %f\n", isp.light);
	for (int i = 0; i < 60; i++, f.sequence++) {
		isp_awb(&isp, &f, &lit);
	}
	CHECK(fabsf(isp.wb[0] - 1 / 0.6f) < 0.05f && fabsf(isp.wb[2] - 2) < 0.05f && isp.light > 90, "gains %f %f, light %f\n", isp.wb[0], isp.wb[2], isp.light);
	/* a bright and coloured half beside a dark and greenish one: the first stays, the second fades */
	{
		static uint8_t y[64 * 64], uv[64 * 32], oy[64 * 64], ouv[64 * 32];

		for (int i = 0; i < 64 * 64; i++) {
			y[i] = i % 64 < 32 ? 150 : 14;
		}
		for (int i = 0; i < 64 * 32; i++) {
			uv[i] = i % 64 < 32 ? (i & 1 ? 180 : 90) : 112;
		}
		for (int dark = 0; dark < 2; dark++) {
			struct isp_finish j = { y, uv, 64, 64, 64, 64, 64, 64, 3, 0.3f, dark };
			const uint8_t *l = ouv + 64 * 16;

			isp_finish_nv12(&j, oy, 64, ouv, 64, 0, 64);
			CHECK(l[16] == 90 && l[17] == 180, "bright colours %u %u\n", l[16], l[17]);
			CHECK(dark ? l[48] >= 123 && l[49] >= 123 : l[48] == 112 && l[49] == 112, "dark colours %u %u\n", l[48], l[49]);
		}
	}
	/* as before without it */
	isp_init(&isp);
	isp.tuning = &tuning;
	f.sequence = 1;
	dim.mean[0] = dim.mean[2] = 1.5;
	for (int i = 0; i < 40; i++, f.sequence++) {
		isp_awb(&isp, &f, &dim);
	}
	CHECK(isp.wb[0] == 1 && isp.wb[2] == 1, "gains %f %f as before\n", isp.wb[0], isp.wb[2]);
}

int
main(int argc, char **argv)
{
	static const struct { const char *name; void (*run)(void); } scenarios[] = {
		{ "frames_taken", scenario_frames_taken },
		{ "odd_frames", scenario_odd_frames },
		{ "still_in_pieces", scenario_still_in_pieces },
		{ "no_memory", scenario_no_memory },
		{ "steady_exposure", scenario_steady_exposure },
		{ "finished", scenario_finished },
		{ "cells", scenario_cells },
		{ "dark", scenario_dark },
	};

	if (argc < 2) {
		for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
			printf("%s\n", scenarios[i].name);
		}
		return 0;
	}
	for (unsigned i = 0; i < sizeof(scenarios) / sizeof(scenarios[0]); i++) {
		if (strcmp(argv[1], scenarios[i].name) == 0) {
			scenarios[i].run();
			printf("camera_isp_test %s: %d checks, %d failed\n", argv[1], checks, failures);
			return failures ? 1 : 0;
		}
	}
	fprintf(stderr, "no scenario %s\n", argv[1]);
	return 2;
}
