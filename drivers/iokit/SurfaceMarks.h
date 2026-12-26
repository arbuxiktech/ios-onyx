/*
 * SurfaceMarks.h: which GPU submission drew a surface last (BoardGPU.cpp, MiniIOMobileFramebuffer.cpp; onyx, 2026-12-17).
 *
 * Turnip names every surface a program has in every submission, whatever it draws into, so "the last submission that names it" moved
 * on with each of the program's submissions. The display's driver asks whether the surface it is to show has been drawn since it was
 * shown last; the answer was always yes, and a swap that came before its frame's submission showed the picture of two or three frames
 * ago: what moves jumped back and forth. And a submission waits while a surface it draws into is being copied to the panel: every one
 * of the window server's waited for every copy.
 *
 * So the Metal front end says which surfaces a command buffer draws into, at its commit (marks_open) and once all of it has been
 * submitted (marks_close). For a surface told of so, only a submission of the same program between the two counts as drawing it. A
 * surface nobody tells of, or one that two programs draw into at once, is marked by whatever names it, as before.
 *
 * `named` is the old mark, for who must not read too early and does not mind waiting longer (a processor's lock).
 *
 * No kernel calls in here, the caller holds a lock: tools/ios-hyper/tests/surface-marks-test.c runs it on the PC.
 */
#ifndef HAKIOS_SURFACE_MARKS_H
#define HAKIOS_SURFACE_MARKS_H

#include <stdint.h>
#include <stdbool.h>

#define MARKS_OPEN_MOST         1023

struct surface_marks {
	uint32_t drawn;                 /* the last submission that draws into it (0: none) */
	uint32_t named;                 /* ... that names it at all */
	uint32_t who    : 20;           /* the process that told of it last */
	uint32_t open   : 10;           /* its command buffers committed and not submitted whole yet that draw into it */
	uint32_t told   : 1;            /* drawn is exact: somebody tells */
	uint32_t shared : 1;            /* ... and somebody else did at the same time: never exact again */
};

_Static_assert(sizeof(struct surface_marks) == 12, "MiniIOSurface is to stay as large as it was (its kalloc type)");

/* A command buffer of WHO's that draws into it is committed. False: it is not kept track of (no marks_close() then). */
static inline bool
marks_open(struct surface_marks *m, uint32_t who)
{
	who &= 0xfffff;
	if (m->shared) {
		return false;
	}
	if (m->open != 0 && (m->who != who || m->open == MARKS_OPEN_MOST)) {
		m->shared = 1;
		m->told = 0;
		return false;
	}
	m->told = 1;
	m->who = who;
	m->open++;
	return true;
}

/*
 * ... and all of it has been submitted. SUBMITTED: whether a submission of its was seen meanwhile; if not, it went before the commit
 * (or there was none), and the last one that names the surface stands for it.
 */
static inline void
marks_close(struct surface_marks *m, bool submitted)
{
	if (m->open != 0) {
		m->open--;
	}
	if (!submitted) {
		m->drawn = m->named;
	}
}

/* Does a submission of WHO's that names the surface (for writing, or as Turnip names them all) draw into it? */
static inline bool
marks_draws(const struct surface_marks *m, uint32_t who)
{
	return !m->told || (m->open != 0 && m->who == (who & 0xfffff));
}

/* Submission FENCE of WHO's names it. */
static inline void
marks_submit(struct surface_marks *m, uint32_t who, uint32_t fence)
{
	m->named = fence;
	if (marks_draws(m, who)) {
		m->drawn = fence;
	}
}

/*
 * The display's driver has a swap of it: is there more to come before it can be shown? SHOWN: its `drawn` when it was shown last, 0
 * if it was not. MARKS_COMING: yes, surely. MARKS_PERHAPS: nothing new is in it, and nothing is said to come.
 */
enum { MARKS_READY, MARKS_PERHAPS, MARKS_COMING };
static inline int
marks_wait(const struct surface_marks *m, uint32_t shown)
{
	if (m->told && m->open != 0) {
		return MARKS_COMING;
	}
	return shown != 0 && m->drawn == shown ? MARKS_PERHAPS : MARKS_READY;
}

#endif
