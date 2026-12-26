/*
 * Which core a thread gets (kernel/patches/0004-mach.patch) and the cores' floor for late frames (drivers/board/cpufreq.c).
 * d=$(mktemp -d); sed -n '/^+.*hakios-core-pick begin \*\//,/^+.*hakios-core-pick end/s/^+//p' kernel/patches/0004-mach.patch > $d/pick.h
 * { grep '^#define GOV_BOOST' drivers/board/cpufreq.c; sed -n '/gov-boost begin/,/gov-boost end/p' drivers/board/cpufreq.c; } > $d/boost.h
 * cc -fsanitize=address,undefined -Wall -I $d tools/ios-hyper/tests/core-pick-test.c && ./a.out
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#include "pick.h"
#include "boost.h"
static int bad;
#define CHECK(c) do { if (!(c)) { printf("line %d: %s\n", __LINE__, #c); bad++; } } while (0)
int main(void)
{
	/* the kernel's seven: cpu 0 is core 1 (slow), 1..3 the 3 GHz ones, 4..5 the 2.8, 6 the prime */
	const struct hakios_core_tiers t = { .prime = 0x40, .middle = 0x3e, .slow = 0x01 };
	uint32_t most = 0, b;

	CHECK(hakios_core_pick(&t, 0x7f, 0, true, false) == 6);         /* the busiest: prime, even off its last core */
	CHECK(hakios_core_pick(&t, 0x3f, 0, true, false) == 1);         /* prime taken: a middle one, not the slow */
	CHECK(hakios_core_pick(&t, 0x3f, 4, true, false) == 4);
	CHECK(hakios_core_pick(&t, 0x7f, -1, false, false) == 1);
	CHECK(hakios_core_pick(&t, 0x7f, 5, false, false) == 5);        /* its last core kept */
	CHECK(hakios_core_pick(&t, 0x7f, 6, false, false) == 1);        /* others leave the prime core alone */
	CHECK(hakios_core_pick(&t, 0x41, -1, false, false) == 6);       /* unless only the slow one is left */
	CHECK(hakios_core_pick(&t, 0x01, -1, false, false) == 0);
	CHECK(hakios_core_pick(&t, 0x7f, 6, false, true) == 0);         /* background: the slow one */
	CHECK(hakios_core_pick(&t, 0x7e, 3, false, true) == 3);
	CHECK(hakios_core_pick(&t, 0x40, -1, false, true) == 6);        /* never left waiting while a core is idle */
	CHECK(hakios_core_pick(&t, 0, 3, true, false) == -1);
	/* render 69 %, main 42 %, streaming 20 %, of 333 ms at 19.2 MHz; least 83 ms */
	const uint32_t all = 6393600, least = 1593600, render = all / 100 * 69, mainth = all / 100 * 42, stream = all / 5;
	for (int i = 0; i < 20; i++) {
		bool r = hakios_core_busiest(render, least, &most, 1), m = hakios_core_busiest(mainth, least, &most, 0);
		CHECK(r && !m && !hakios_core_busiest(stream, least, &most, 0));
	}
	/* the render thread gone, the next one takes its place soon */
	int ticks = 0; while (!hakios_core_busiest(mainth, least, &most, 1) && ticks < 50) ticks++;
	CHECK(ticks < 8);                                               /* under a second (125 ms each) */
	most = 0; CHECK(!hakios_core_busiest(least / 2, least, &most, 1)); /* an idle phone: nothing is */
	most = UINT32_MAX; CHECK(!hakios_core_busiest(1, 0, &most, UINT32_MAX) || most < 100);
	/* the floor: late with the GPU idle goes to the top in under a second; heat takes it down; it goes by itself */
	b = 0; for (int i = 0; i < 5; i++) b = gov_boost_next(b, 5, 55, 0);
	CHECK(b == 100);
	CHECK(gov_boost_next(0, 5, 95, 0) == 0);                        /* the GPU is the limit: no more CPU */
	CHECK(gov_boost_next(60, 1, 55, 0) == 60);
	for (int i = 0; i < 7; i++) b = gov_boost_next(b, 5, 55, 1);
	CHECK(b == 0);
	b = 100; int n = 0; while (b && n < 100) { b = gov_boost_next(b, 0, 55, 0); n++; }
	CHECK(n > 20 && n < 50);
	puts(bad ? "FAULTS" : "core pick ok");
	return bad != 0;
}
