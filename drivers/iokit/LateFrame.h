/*
 * LateFrame.h: whether a frame on the panel has to go there again (MiniIOMobileFramebuffer.cpp, the presenter; onyx, 2026-12-17).
 *
 * The window server swaps once its command buffer is scheduled; what draws the frame may reach the GPU later, by as long as a
 * shader takes to be made. show() waits SWAP_NEW_MS for it, then shows the surface as it is, with the frame of two or three swaps
 * ago in it; and a frame the GPU is not done with after SWAP_GPU_MS is not shown at all. With nothing moving after it, no swap
 * brought the finished picture: old pixels stayed on the panel until something was drawn there again.
 *
 * So the last swap is kept until the next one comes. Its surfaces are looked at for a while (often when the frame is known to be
 * late, ever more seldom when it seemed whole): one that the GPU was given since it was shown, and is done with, is shown again.
 * No kernel calls in here: tools/ios-hyper/tests/late-frame-test.c runs it on the PC.
 */
#ifndef HAKIOS_LATE_FRAME_H
#define HAKIOS_LATE_FRAME_H

#include <stdint.h>
#include <stdbool.h>

#define LATE_LAYERS             4
#define LATE_WHOLE_MS           1200            /* a frame that seemed whole: looked at for so long */
#define LATE_KNOWN_MS           5000            /* one known to be late */
#define LATE_LOOK_MS            8               /* the first look, and every one of a frame known to be late */
#define LATE_AGAIN_MOST         8               /* the same swap again so many times at most */

struct late_frame {
	bool     watching;
	bool     known;                         /* shown without its GPU work, or not shown at all */
	bool     missed;                        /* not shown at all: what its surfaces hold once the GPU is done is new */
	uint32_t again;
	uint32_t step_ms;
	uint64_t since_ms;
	uint32_t drawn[LATE_LAYERS];            /* each surface's last submission when it was shown; 0: none */
};

/* A swap was shown (or MISSED) with its surfaces at DRAWN; LATE: without the work that draws them. */
static inline void
late_shown(struct late_frame *f, uint64_t now_ms, const uint32_t *drawn, bool late, bool missed, bool again)
{
	f->watching = true;
	f->known = late || missed;
	f->missed = missed;
	f->again = again ? f->again + 1 : 0;
	if (f->again >= LATE_AGAIN_MOST) {
		f->watching = false;
	}
	f->step_ms = LATE_LOOK_MS;
	f->since_ms = now_ms;
	for (unsigned i = 0; i < LATE_LAYERS; i++) {
		f->drawn[i] = drawn[i];
	}
}

/* No newer swap has come: how long to sleep until the next look; 0: nothing to look for any more. */
static inline uint32_t
late_sleep(struct late_frame *f, uint64_t now_ms)
{
	uint32_t step;

	if (!f->watching) {
		return 0;
	}
	if (now_ms - f->since_ms >= (f->known ? LATE_KNOWN_MS : LATE_WHOLE_MS)) {
		f->watching = false;
		return 0;
	}
	step = f->step_ms;
	if (!f->known) {
		f->step_ms = f->step_ms < 256 ? f->step_ms * 2 : 256;
	}
	return step;
}

/* Its surfaces stand at DRAWN now, and the GPU is done with all of it (DONE): is it to be shown again? */
static inline bool
late_look(const struct late_frame *f, const uint32_t *drawn, bool done)
{
	if (!f->watching || !done) {
		return false;
	}
	if (f->missed) {
		return true;
	}
	for (unsigned i = 0; i < LATE_LAYERS; i++) {
		if (drawn[i] != f->drawn[i]) {
			return true;
		}
	}
	return false;
}

#endif
