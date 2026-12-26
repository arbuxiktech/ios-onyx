/* cc -fsanitize=address,undefined -Wall -I drivers/iokit tools/ios-hyper/tests/late-frame-test.c && ./a.out
 * LateFrame.h's decisions, and (a model of MiniIOMobileFramebuffer.cpp's drawLayer) fb_same with two pictures in turn while the
 * GPU writes into the surface at any moment: the panel must end as the surface is. */
#include "LateFrame.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* work for the surface comes WORK_AT ms after the swap (done DONE ms later), a newer swap at NEXT: when is it shown again? */
static int run(int work_at, int took, int next, bool late, bool missed, int *shows)
{
	struct late_frame f = { 0 };
	uint32_t drawn[4] = { 7 }, n;
	int last = -1;
	uint64_t t = 0;

	*shows = 0;
	late_shown(&f, 0, drawn, late, missed, false);
	while ((n = late_sleep(&f, t)) != 0) {
		t += n;
		if (next >= 0 && t >= (uint64_t)next) return last;
		if (work_at >= 0 && t >= (uint64_t)work_at) drawn[0] = 8;
		if (late_look(&f, drawn, work_at < 0 ? !missed : t >= (uint64_t)(work_at + took))) {
			last = (int)t; ++*shows;
			late_shown(&f, t, drawn, false, false, true);
		}
	}
	assert(t < 20000);      /* it ends */
	return last;
}

#define W 16
#define B 12            /* blocks, a row each */
static unsigned surf[B * W], kept[B * W], panel[2][B * W], seq[B], had[2], now_seq;
static void gpu(void) { if (rand() % 3 == 0) surf[rand() % (B * W)] = (unsigned)rand(); }
static void frame(int turn, bool fixed)
{
	now_seq++;
	for (int b = 0; b < B; b++) {
		gpu();
		if (memcmp(kept + b * W, surf + b * W, sizeof(unsigned) * W)) {
			memcpy(kept + b * W, surf + b * W, sizeof(unsigned) * W);
			seq[b] = now_seq;
		}
	}
	for (int b = 0; b < B; b++) {
		gpu();
		if (seq[b] > had[turn]) memcpy(panel[turn] + b * W, (fixed ? kept : surf) + b * W, sizeof(unsigned) * W);
	}
	had[turn] = now_seq;
}
static int wrong(bool fixed)
{
	int bad = 0;
	for (int s = 0; s < 2000; s++) {
		int turn = 0, f;
		srand((unsigned)s);
		memset(kept, 0, sizeof kept); memset(panel, 0, sizeof panel); memset(seq, 0, sizeof seq); memset(had, 0, sizeof had); now_seq = 0;
		for (int i = 0; i < B * W; i++) surf[i] = (unsigned)rand() | 1;
		for (f = 0; f < 20; f++, turn ^= 1) frame(turn, fixed);
		/* the GPU has stopped: the late frame is shown again, and some more still ones */
		unsigned still[B * W]; memcpy(still, surf, sizeof still);
		for (f = 0; f < 4; f++, turn ^= 1) { frame(turn, fixed); memcpy(surf, still, sizeof still); }
		frame(turn, fixed); memcpy(surf, still, sizeof still);
		/* settle with no writes at all */
		for (f = 0; f < 2; f++, turn ^= 1) {
			now_seq++;
			for (int b = 0; b < B; b++) if (memcmp(kept + b * W, surf + b * W, sizeof(unsigned) * W)) { memcpy(kept + b * W, surf + b * W, sizeof(unsigned) * W); seq[b] = now_seq; }
			for (int b = 0; b < B; b++) if (seq[b] > had[turn]) memcpy(panel[turn] + b * W, (fixed ? kept : surf) + b * W, sizeof(unsigned) * W);
			had[turn] = now_seq;
		}
		bad += memcmp(panel[0], surf, sizeof surf) != 0 || memcmp(panel[1], surf, sizeof surf) != 0;
	}
	return bad;
}

int main(void)
{
	int n, t;

	t = run(700, 5, -1, true, false, &n); assert(n == 1 && t >= 705 && t < 730);          /* late work */
	t = run(3000, 900, -1, true, false, &n); assert(n == 1 && t >= 3900 && t < 3930);     /* as late as a slow shader */
	t = run(0, 800, -1, true, true, &n); assert(n == 1 && t >= 800 && t < 830);           /* not shown at all */
	t = run(700, 5, 300, true, false, &n); assert(n == 0);                               /* the next swap first */
	t = run(-1, 0, -1, true, false, &n); assert(n == 0);                                 /* never any work */
	t = run(-1, 0, -1, false, false, &n); assert(n == 0);                                /* a whole frame */
	t = run(20, 5, -1, false, false, &n); assert(n == 1 && t < 80);                       /* a second submission of it */
	{       /* a surface drawn into without end is not shown without end */
		struct late_frame f = { 0 }; uint32_t d[4] = { 1 }, s; uint64_t at = 0; int shows = 0;
		late_shown(&f, 0, d, true, false, false);
		while ((s = late_sleep(&f, at)) != 0) { at += s; d[0]++; if (late_look(&f, d, true)) { shows++; late_shown(&f, at, d, false, false, true); } }
		assert(shows == LATE_AGAIN_MOST);
	}
	int before = wrong(false), after = wrong(true);
	printf("late frames ok; of 2000 runs wrong pixels stayed in %d before, %d now\n", before, after);
	assert(before > 0 && after == 0);
	return 0;
}
