/* cc -fsanitize=address,undefined -Wall -I drivers/iokit tools/ios-hyper/tests/surface-marks-test.c && ./a.out
 * SurfaceMarks.h in a model of the window server, the GPU and the display's driver: command buffers committed, then submitted on
 * another thread some time later, swapped in between, done later still; other submissions that name every surface all the while; a
 * program that draws into surfaces of its own and dies. What goes on the panel must be what its command buffer drew. */
#include "SurfaceMarks.h"
#include <assert.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define S 3                     /* the window server's surfaces, in turn */
#define SERVER 70
#define APP 400
struct work { int frame, surface; uint32_t seen, fence; int submit_at, done_at; };
struct totals { long shown, old, waited, dropped, copies; };

static int below(int n) { return rand() % n; }

/* one run of FRAMES frames; NEW: the marks are told */
static void run(bool new, int frames, struct totals *t)
{
	struct surface_marks m[S + 1] = { 0 };          /* [S]: the app's */
	uint32_t shown_mark[S] = { 0 }, fence = 0, app_seen = 0, done_fence = 0;
	int content[S], now = 0, app_open = 0;
	struct work w = { .submit_at = -1 };

	memset(content, -1, sizeof content);
	for (int f = 0; f < frames; f++) {
		const int s = f % S;
		const int swap_at = now + below(3);
		int waited = 0, sent = 0, others = below(4);

		/* commit */
		w = (struct work){ .frame = f, .surface = s, .submit_at = now + below(6) };
		w.seen = m[s].drawn;
		if (new) assert(marks_open(&m[s], SERVER));
		if (new && !app_open && below(3) == 0) { app_seen = m[S].drawn; app_open = marks_open(&m[S], APP); }
		for (;; now++) {
			/* (other work of the server's: names all, draws into none) */
			if (others > 0 && below(2)) { others--; fence++; for (int i = 0; i < S; i++) marks_submit(&m[i], SERVER, fence); if (!w.fence) done_fence = fence; }
			/* the app's: names its own */
			if (below(4) == 0) { fence++; marks_submit(&m[S], APP, fence); if (!w.fence) done_fence = fence; }
			if (app_open && below(6) == 0) { marks_close(&m[S], m[S].drawn != app_seen); app_open = 0; }    /* done, or it died */
			if (!sent && now >= w.submit_at) {
				sent = 1; w.fence = ++fence; w.done_at = now + 1 + below(8);
				for (int i = 0; i < S; i++) marks_submit(&m[i], SERVER, fence);
				if (new) { marks_close(&m[s], m[s].drawn != w.seen); assert(m[s].open == 0); }
			}
			if (sent && now >= w.done_at) { content[s] = f; done_fence = fence; }
			if (now < swap_at) continue;
			/* the display's: show() */
			assert(waited < 500);
			const int wait = marks_wait(&m[s], shown_mark[s]);
			if (wait == MARKS_COMING) { waited++; continue; }
			if (wait == MARKS_PERHAPS && waited < (m[s].told ? 4 : 33)) { waited++; continue; }
			if ((int32_t)(m[s].drawn - done_fence) > 0) { waited++; continue; }     /* the GPU's not done */
			break;
		}
		shown_mark[s] = m[s].drawn;
		t->shown++; t->old += content[s] != f; t->waited += waited;
		/* (the rest of this frame, so that the next starts clean) */
		if (!sent) { w.fence = ++fence; for (int i = 0; i < S; i++) marks_submit(&m[i], SERVER, fence); if (new) marks_close(&m[s], m[s].drawn != w.seen); }
		content[s] = f; done_fence = fence;
		/* a copy of S being read: must the next submission, which draws into the next one, wait for it? */
		if (new) assert(marks_open(&m[(s + 1) % S], SERVER));
		t->copies += marks_draws(&m[s], SERVER);
		if (new) marks_close(&m[(s + 1) % S], true);
	}
}

int main(void)
{
	struct totals old = { 0 }, new = { 0 };
	struct surface_marks m = { 0 };

	for (unsigned s = 0; s < 4000; s++) { srand(s); run(false, 60, &old); srand(s); run(true, 60, &new); }
	printf("old rules: %ld shown, %ld old pictures, %.2f ms waited each, copies waited for %ld\n", old.shown, old.old, (double)old.waited / old.shown, old.copies);
	printf("new rules: %ld shown, %ld old pictures, %.2f ms waited each, copies waited for %ld\n", new.shown, new.old, (double)new.waited / new.shown, new.copies);
	assert(old.old > 0 && new.old == 0 && new.copies == 0);

	/* nobody tells: as before */
	marks_submit(&m, 1, 5); assert(m.drawn == 5 && marks_wait(&m, 5) == MARKS_PERHAPS && marks_wait(&m, 4) == MARKS_READY);
	/* two at once: never exact again, never waited for */
	assert(marks_open(&m, 1) && !marks_open(&m, 2) && !marks_open(&m, 1) && marks_wait(&m, 0) == MARKS_READY);
	marks_submit(&m, 3, 6); assert(m.drawn == 6); marks_close(&m, true); assert(m.open == 0);
	/* one after the other: exact for both; another's submission is not a drawing */
	memset(&m, 0, sizeof m);
	assert(marks_open(&m, 1)); marks_submit(&m, 2, 7); assert(m.drawn == 0 && m.named == 7); marks_submit(&m, 1, 8); marks_close(&m, true);
	marks_submit(&m, 1, 9); assert(m.drawn == 8 && m.named == 9);
	assert(marks_open(&m, 2)); marks_close(&m, false); assert(m.drawn == 9);       /* its submission was not seen */
	/* more than it counts */
	memset(&m, 0, sizeof m);
	for (int i = 0; i < MARKS_OPEN_MOST; i++) assert(marks_open(&m, 1));
	assert(!marks_open(&m, 1) && m.shared);
	for (int i = 0; i < MARKS_OPEN_MOST + 5; i++) marks_close(&m, true);
	assert(m.open == 0);
	puts("surface marks ok");
	return 0;
}
