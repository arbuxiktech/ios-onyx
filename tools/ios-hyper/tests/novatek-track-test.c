/*
 * The touch screen's finger tracking (drivers/board/novatek_onyx.inc, the whole file) fed with made-up frames, 240 a second.
 * d=$(mktemp -d); mkdir -p $d/kern $d/sys/board; touch $d/kern/clock.h $d/kern/thread.h; cp include/board/input.h $d/sys/board/
 * cc -fsanitize=address,undefined -w -I $d -I drivers/board tools/ios-hyper/tests/novatek-track-test.c -lm && ./a.out
 * SEED=n: other random numbers; NOISE=n: the glass's (6); PART=1: only the columns around the fingers, as the software reads. MAP=0: touch_map=0.
 * With an argument, it only says what it saw (for the code before the change).
 */
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
typedef uintptr_t vm_offset_t; typedef size_t vm_size_t; typedef uint64_t addr64_t;
typedef int lck_mtx_t, wait_result_t, kern_return_t, integer_t; typedef int *thread_t;
typedef void (*thread_continue_t)(void *, wait_result_t);
#define NG_HOST_TEST
#define __unused __attribute__((unused))
#define __builtin_arm_dsb(x) ((void)0)
#define NG_DSB() ((void)0)
#undef PAGE_SIZE
#define PAGE_SIZE 0x4000u
#define KERN_SUCCESS 0
#define KMA_KOBJECT 0
#define KMA_ZERO 0
#define KMA_DATA 0
#define VM_KERN_MEMORY_IOKIT 0
#define NSEC_PER_MSEC 1000000u
#define NSEC_PER_USEC 1000u
#define FALSE 0
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#include "smmu.h"
static uint64_t now_ns = 1;
#define hakios_say(...) ((void)0)
static uint64_t mach_absolute_time(void) { return now_ns; }
static void absolutetime_to_nanoseconds(uint64_t t, uint64_t *ns) { *ns = t; }
static void clock_interval_to_deadline(uint32_t n, uint32_t s, uint64_t *d) { *d = now_ns + (uint64_t)n * s; }
static void delay_for_interval(uint32_t n, uint32_t s) { now_ns += (uint64_t)n * s; }
static bool PE_parse_boot_argn(const char *n, void *v, int s) { return false; }
static int kernel_map; lck_mtx_t hakios_smmu_lock;
static int kmem_alloc(int m, vm_offset_t *p, uint32_t n, int f, int t) { return 1; }
static uint64_t kvtophys(vm_offset_t v) { return v; }
static void flush_dcache64(addr64_t a, unsigned n, int p) { }
static vm_offset_t ml_io_map_wcomb(vm_offset_t p, vm_size_t n) { return 0; }
static void lck_mtx_lock(lck_mtx_t *l) { }
static void lck_mtx_unlock(lck_mtx_t *l) { }
static const char *hakios_rpmh_bcm_vote(const char *n, uint32_t u) { return "none"; }
static uint32_t ng_rd(vm_offset_t b, uint32_t o) { return 0; }
static void ng_wr(vm_offset_t b, uint32_t o, uint32_t v) { }
void hakios_touch_post(uint32_t type, uint32_t id, uint32_t x, uint32_t y);
kern_return_t kernel_thread_start(thread_continue_t c, void *p, thread_t *t);
void thread_set_thread_name(thread_t t, const char *n);
void thread_deallocate(thread_t t);
static void ng_show_thread(void *p, wait_result_t w);
#include "novatek_onyx.inc"
static void ng_show_thread(void *p, wait_result_t w) { }
vm_offset_t ml_io_map(vm_offset_t p, vm_size_t n) { return 0; }
const uint8_t *hakios_image_file(const char *d, const char *n, uint64_t *s, int *k) { return NULL; }
kern_return_t kernel_thread_start_priority(thread_continue_t c, void *p, integer_t r, thread_t *t) { return 1; }
kern_return_t kernel_thread_start(thread_continue_t c, void *p, thread_t *t) { return 1; }
void thread_set_thread_name(thread_t t, const char *n) { }
void thread_deallocate(thread_t t) { }
void hakios_cnoc_raise(void) { }

/* what was posted */
static struct { uint32_t type, id; int x, y; uint64_t at; } post[200000];
static unsigned posts;
void hakios_touch_post(uint32_t type, uint32_t id, uint32_t x, uint32_t y)
{ post[posts].type = type; post[posts].id = id; post[posts].x = (int)lround(x * 1279.0 / 65535); post[posts].y = (int)lround(y * 2771.0 / 65535); post[posts++].at = now_ns; }

/* fingers: where (pixels) and how strong; left: what a lifted one leaves on the glass */
struct finger { double x, y, v; };
static double left[18][39], noise = 6;
static int bad, seed = 1, part, glass = 6;
static uint16_t seq = 1, last;
static bool have;
static void frame(const struct finger *f, int n)
{
	static uint8_t b[NVT_THP_READ];
	uint32_t sum = 0;

	memset(b, 0, sizeof(b));
	for (int x = 0; x < 18; x++) for (int y = 0; y < 39; y++) {
		double v = left[x][y] + noise * (2.0 * rand() / RAND_MAX - 1);
		for (int i = 0; i < n; i++) {
			double cx = f[i].x * 18 / 1280 - 0.5 - x, cy = f[i].y * 39 / 2772 - 0.5 - y;      /* (the glass itself: square cells) */
			v += f[i].v * exp(-(cx * cx + cy * cy) / 1.1);
		}
		int16_t c = (int16_t)lround(v);
		b[64 + 2 * (x * 39 + y)] = (uint8_t)c; b[65 + 2 * (x * 39 + y)] = (uint8_t)((uint16_t)c >> 8);
	}
	b[0] = 0xa5; b[1] = 0x5c; seq++; b[2] = (uint8_t)seq; b[3] = (uint8_t)(seq >> 8);
	*(uint32_t *)(b + 8) = 0x1fb; *(uint32_t *)(b + 16) = ~0x1fbu;
	for (int i = 0; i < 2 * 0x1fb; i++) sum += (uint32_t)b[20 + 2 * i] | (uint32_t)b[21 + 2 * i] << 8;
	*(uint16_t *)(b + 4) = (uint16_t)(0u - sum); *(uint16_t *)(b + 12) = (uint16_t)~*(uint16_t *)(b + 4);
	now_ns += 4166667;
	int lo = 17, hi = 0;
	for (int i = 0; i < NVT_MAX_TOUCHES && part; i++) if (nvt_contact[i].down) { int c = nvt_contact[i].x * 17 / 65535; lo = c - 3 < lo ? c - 3 : lo; hi = c + 3 > hi ? c + 3 : hi; }
	lo = lo < 0 ? 0 : lo; hi = hi > 17 ? 17 : hi;
	if (lo < hi && hi - lo <= 11) {
		static uint8_t c[NVT_THP_READ];
		memcpy(c, b, sizeof(c));
		for (int x = 0; x < 18; x++) if (x < lo || x > hi) memset(c + 64 + 78 * x, 0, 78);
		if (nvt_thp_frame(c, 130, &last, &have, lo, hi) == NVT_FRAME_DONE) return;
	}
	(void)nvt_thp_frame(b, 130, &last, &have, 0, 17);
}
static void idle(int n) { while (n-- > 0) frame(NULL, 0); }
static void fresh(void)
{
	memset(nvt_contact, 0, sizeof(nvt_contact)); nvt_cal = 0; memset(nvt_zero16, 0, sizeof(nvt_zero16)); memset(nvt_spread16, 0, sizeof(nvt_spread16));
	memset(left, 0, sizeof(left)); noise = glass; have = false; nvt_nweak = 0; posts = 0; srand(seed);
#ifdef NVT_GHOSTS
	memset(nvt_ghost, 0, sizeof(nvt_ghost));
#endif
	idle(300); posts = 0;
}
static int count(uint32_t type) { int n = 0; for (unsigned i = 0; i < posts; i++) n += post[i].type == type; return n; }
static bool is_down(void) { for (int i = 0; i < NVT_MAX_TOUCHES; i++) if (nvt_contact[i].down) return true; return false; }
/* a tap: up in 3 frames, held, gone in 3 frames */
static const double up[3] = { 0.35, 0.75, 1 }, down[3] = { 0.6, 0.25, 0.08 };
static void result(const char *what, bool ok, const char *detail) { printf("%-46s %s  %s\n", what, ok ? "ok " : "BAD", detail); bad += !ok; }

int main(int argc, char **argv)
{
	char d[200];
	seed = getenv("SEED") ? atoi(getenv("SEED")) : 1; glass = getenv("NOISE") ? atoi(getenv("NOISE")) : 6; part = getenv("PART") != NULL; nvt_map = getenv("MAP") ? atoi(getenv("MAP")) : 1;

	/* 1: keys, one after another, the next landing D frames after the last starts to go: each tap down AND up on its own key */
	for (int near = 0; near < 2; near++) for (int gap = 0; gap <= 6; gap += 1) {
		int wrong = 0, keys = 60, k = 0; double px[60], py[60];
		fresh();
		for (int i = 0; i < keys; i++) { do { px[i] = 64 + 128 * (rand() % 10); py[i] = 1900 + 160 * (rand() % 4); } while (i && hypot(px[i] - px[i - 1], py[i] - py[i - 1]) < (near ? 100 : 250)); }
		int step = 14 + gap;                    /* key i lands at i * step, holds, starts to go at i * step + 14 */
		for (int t = 0; t < keys * step + 30; t++) {
			struct finger f[4]; int n = 0;
			for (int i = 0; i < keys; i++) { int a = t - i * step; if (a < 0 || a >= 17) continue; f[n++] = (struct finger){ px[i], py[i], 700 * (a < 3 ? up[a] : a < 14 ? 1 : down[a - 14]) }; }
			frame(f, n);
		}
		for (int i = 0; i < keys; i++) {
			bool good = false; int id = -1;
			for (unsigned p = 0; p < posts; p++) {
				if (post[p].type == HAKIOS_TOUCH_DOWN && hypot(post[p].x - px[i], post[p].y - py[i]) < 40) {
					for (unsigned q = p + 1; q < posts; q++) if (post[q].id == post[p].id && post[q].type == HAKIOS_TOUCH_UP) { good |= hypot(post[q].x - px[i], post[q].y - py[i]) < 40; break; }
				}
			}
			wrong += !good;
		}
		snprintf(d, sizeof(d), "%d of %d keys wrong, %d presses", wrong, keys, count(HAKIOS_TOUCH_DOWN));
		char w[64]; snprintf(w, sizeof(w), "typing%s, next key %d ms after", near ? " (next keys too)" : "", gap * 4);
		result(w, wrong <= (near && gap < 2 ? 3 : 0) && abs(count(HAKIOS_TOUCH_DOWN) - keys) <= (near && gap < 2 ? 3 : 0) && !is_down(), d);
	}
	/* 2: held, let go, something left on the glass that fades slowly (or in a second try does not) */
	for (int slow = 0; slow < 2; slow++) for (int r = 40; r <= 160; r += 30) {
		fresh();
		for (int t = 0; t < 480; t++) frame(&(struct finger){ 640, 1400, 800 }, 1);
		for (int t = 0; t < 3; t++) frame(&(struct finger){ 640, 1400, 800 * down[t] }, 1);
		uint64_t gone = now_ns; int before = posts;
		for (int t = 0; t < 720; t++) frame(&(struct finger){ 640, 1400, slow ? r : r * exp(-t / 120.0) }, 1);
		uint64_t at = 0; int again = 0;
		for (unsigned p = 0; p < posts; p++) { if (post[p].type == HAKIOS_TOUCH_UP) at = post[p].at; again += post[p].type == HAKIOS_TOUCH_DOWN; }
		snprintf(d, sizeof(d), "let go %s%.0f ms after, %d presses", is_down() ? "NEVER; " : "", at ? ((double)at - gone) / 1e6 : -1, again);
		char w[64]; snprintf(w, sizeof(w), "held then let go, %s %d left", slow ? "steady" : "fading", r);
		result(w, !is_down() && at && at < gone + 30000000 && again == 1, d);
		/* ... and the same place still takes a tap */
		int n = count(HAKIOS_TOUCH_DOWN);
		for (int t = 0; t < 17; t++) frame((struct finger[]){ { 640, 1400, slow ? r : 0 }, { 650, 1405, 600 * (t < 3 ? up[t] : t < 14 ? 1 : down[t - 14]) } }, 2);
		for (int t = 0; t < 12; t++) frame(&(struct finger){ 640, 1400, slow ? r : 0 }, 1);
		if (count(HAKIOS_TOUCH_DOWN) != n + 1 || is_down()) result("   a tap on that place", false, "");
	}
	/* 3: the glass reads low for a second after much touching, then recovers: no finger comes of it */
	for (int dip = 30; dip <= 90; dip += 30) {
		fresh();
		for (int t = 0; t < 1200; t++) {
			for (int x = 6; x < 12; x++) for (int y = 20; y < 28; y++) left[x][y] = t < 480 ? -dip : 0;
			frame(NULL, 0);
		}
		int ghosts = count(HAKIOS_TOUCH_DOWN), z = 0;
		for (int i = 0; i < NVT_CELLS; i++) z = abs(nvt_zero16[i] / 16) > z ? abs(nvt_zero16[i] / 16) : z;
		snprintf(d, sizeof(d), "%d presses of nothing; zeros moved by up to %d", ghosts, z);
		char w[64]; snprintf(w, sizeof(w), "glass %d low for 2 s, then not", dip); result(w, ghosts == 0 && z < 15, d);
	}
	/* 4: one finger stays one finger: fast flicks, frames lost on the way, a light hold after a firm one */
	for (int speed = 2000; speed <= 14000; speed += 4000) for (int lose = 0; lose < 2; lose++) {
		fresh(); double y = 2600;
		for (int t = 0; t < 4; t++) frame(&(struct finger){ 640, y, 600 }, 1);
		for (int t = 0; y > 200; t++) { y -= speed / 240.0 * (t < 4 ? (t + 1) / 5.0 : 1); if (lose && t % 5 == 3) { seq++; now_ns += 4166667; continue; } frame(&(struct finger){ 640, y, 450 }, 1); }
		idle(12);
		snprintf(d, sizeof(d), "%d presses", count(HAKIOS_TOUCH_DOWN));
		char w[64]; snprintf(w, sizeof(w), "flick at %d px/s%s", speed, lose ? ", every 5th frame lost" : ""); result(w, count(HAKIOS_TOUCH_DOWN) == 1 && !is_down(), d);
	}
	fresh();
	for (int t = 0; t < 1400; t++) frame(&(struct finger){ 640 + (t > 700 ? (t - 700) * 0.5 : 0), 1400, t < 240 ? 900 : t < 480 ? 900 - (t - 240) * 2.4 : 324 }, 1);
	idle(12); snprintf(d, sizeof(d), "%d presses, ended at x %d", count(HAKIOS_TOUCH_DOWN), post[posts - 1].x);
	result("a firm hold that gets light, then a slow drag", count(HAKIOS_TOUCH_DOWN) == 1 && abs(post[posts - 1].x - 990) < 15, d);
	/* 5: light taps, everywhere */
	int missed = 0, n = 0; fresh();
	for (int x = 10; x < 1280; x += 90) for (int y = 10; y < 2772; y += 140, n++) {
		int c = count(HAKIOS_TOUCH_DOWN);
		for (int t = 0; t < 12; t++) frame(&(struct finger){ x, y, 190 * (t < 3 ? up[t] : t < 9 ? 1 : down[t - 9]) }, 1);
		idle(10); if (count(HAKIOS_TOUCH_DOWN) != c + 1) { missed++; if (argc > 1) printf("  light tap at %d,%d: %d presses\n", x, y, count(HAKIOS_TOUCH_DOWN) - c); }
	}
	snprintf(d, sizeof(d), "%d of %d wrong", missed, n); result("light taps all over", missed == 0, d);
	/* 6: two thumbs held, one lifted and put elsewhere: the other never moves */
	fresh(); int moved = 0;
	for (int t = 0; t < 400; t++) { struct finger f[2] = { { 300, 2000, 700 }, { t / 20 % 2 ? 900 : 600, 2100, t % 20 < 16 ? 700 : 0 } }; frame(f, 2); }
	uint32_t still = 99;                    /* (both land in one frame: either may be finger 0) */
	for (unsigned p = 0; p < posts && still == 99; p++) if (post[p].type == HAKIOS_TOUCH_DOWN && hypot(post[p].x - 300, post[p].y - 2000) < 40) still = post[p].id;
	for (unsigned p = 0; p < posts; p++) moved += post[p].id == still && (post[p].type == HAKIOS_TOUCH_UP || hypot(post[p].x - 300, post[p].y - 2000) > 25);
	moved += still == 99;
	snprintf(d, sizeof(d), "%d events of the still thumb", moved); result("one thumb still, the other tapping", moved == 0, d);
	/* 7: a flat thumb: two strong places whose strengths take turns, then a slow drag: one press */
	for (int apart = 110; apart <= 230; apart += 60) {
		fresh();
		for (int t = 0; t < 700; t++) {
			double s = 150 * sin(t / 25.0), y = 2000 - (t > 400 ? (t - 400) * 1.5 : 0), k = t < 3 ? up[t] : 1;
			frame((struct finger[]){ { 1000, y, k * (600 + s) }, { 1000 - apart * 0.6, y - apart * 0.8, k * (600 - s) }, { 1000 - apart * 0.3, y - apart * 0.4, k * 350 } }, 3);
		}
		idle(12); snprintf(d, sizeof(d), "%d presses, ended at y %d", count(HAKIOS_TOUCH_DOWN), post[posts - 1].y);
		char w[64]; snprintf(w, sizeof(w), "a flat thumb %d px long", apart);
		result(w, count(HAKIOS_TOUCH_DOWN) == 1 && !is_down() && abs(post[posts - 1].y - 1500) < 130, d);
	}
	/* 8: a tap is where the finger is, and the edges can be reached */
	double worst = 0, wx = 0, wy = 0; int keys = 0, off = 0, reach = 0;
#define TAP(X, Y) do { fresh(); for (int t = 0; t < 14; t++) frame(&(struct finger){ (X), (Y), 600 * (t < 3 ? up[t] : t < 11 ? 1 : down[t - 11]) }, 1); } while (0)
	for (int x = 40; x <= 1240; x += 80) for (int y = 60; y < 2740; y += 190) {
		TAP(x, y);
		double e = posts ? hypot(post[0].x - x, post[0].y - y) : 999;
		if (e > worst) { worst = e; wx = x; wy = y; }
	}
	snprintf(d, sizeof(d), "at most %.0f px off (at %.0f,%.0f)", worst, wx, wy); result("a tap is where the finger is", worst < 30, d);      /* (the corners: the outermost cells are drawn out) */
	for (int k = 0; k < 40; k++) for (int j = 0; j < 9; j++, keys++) {      /* keys 128 x 160: the middle, and well towards each side */
		double kx = 64 + 128 * (k % 10), ky = 1980 + 160 * (k / 10);
		TAP(kx + (j % 3 - 1) * 42, ky + (j / 3 - 1) * 52);
		off += posts == 0 || fabs(post[posts - 1].x - kx) > 64 || fabs(post[posts - 1].y - ky) > 80;
	}
	snprintf(d, sizeof(d), "%d of %d on another key", off, keys); result("keys tapped off their middle", off == 0, d);
	for (int e = 0; e < 4; e++) {
		TAP(e == 0 ? 0 : e == 1 ? 1279 : 640, e == 2 ? 0 : e == 3 ? 2771 : 1400);
		reach += posts && (e == 0 ? post[0].x < 12 : e == 1 ? post[0].x > 1267 : e == 2 ? post[0].y < 12 : post[0].y > 2759);
	}
	snprintf(d, sizeof(d), "%d of 4", reach); result("the edges reached", reach == 4, d);
	puts(bad ? "FAULTS" : "novatek track ok");
	return argc > 1 ? 0 : bad != 0;
}
