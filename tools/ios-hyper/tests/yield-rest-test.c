/* yield-rest-test.c: the rest between a waiting program's sched_yield()s (osfmk/kern/syscall_subr.c, lines between the marks).
 * sed -n '/hakios-yield begin/,/hakios-yield end/p' ../xnu-12377-speed/osfmk/kern/syscall_subr.c > $d/yield.inc
 * cc -fsanitize=address,undefined -Wall -I $d tools/ios-hyper/tests/yield-rest-test.c && ./a.out */
#include <stdint.h>
#include <stdio.h>
#include "yield.inc"
static int bad;
#define CHECK(c) do { if (!(c)) { printf("FAIL line %d: %s\n", __LINE__, #c); bad++; } } while (0)
/* n yields by who, `between` apart after each rest (1 event = 19 ticks at 19.2 MHz); the most rest, and the time all took */
static uint32_t run(struct yield_row *r, const void *who, uint64_t *t, unsigned n, uint64_t between, unsigned *first)
{
	uint32_t most = 0; *first = 0;
	for (unsigned i = 1; i <= n; i++) {
		uint32_t k; *t += between; k = yield_row_next(r, who, *t, 384); *t += 19 * k; r->last = *t;
		if (k && !*first) *first = i;
		most = k > most ? k : most;
	}
	return most;
}
int main(void)
{
	struct yield_row r = { 0 }; int a = 0, b = 0; uint64_t t = 1000000; unsigned first;
	CHECK(run(&r, &a, &t, 60, 8, &first) == 0);             /* a lock's few yields: as before */
	CHECK(run(&r, &a, &t, 5000, 8, &first) == 8 && first <= 8);
	CHECK(run(&r, &a, &t, 5000, 380, &first) == 8);         /* (its own rests do not break the row) */
	t += 100000; CHECK(run(&r, &a, &t, 60, 8, &first) == 0); /* did some work: from the start */
	CHECK(run(&r, &b, &t, 60, 8, &first) == 0);             /* another thread */
	for (int i = 0; i < 1000; i++) { r.last = t; t += 8; CHECK(yield_row_next(&r, i & 1 ? &a : &b, t, 384) == 0); }
	t += 100000; CHECK(run(&r, &a, &t, 5000, 400, &first) == 0); /* 21 us of work between: not a waiting loop */
	r.who = &a; r.count = 63; r.last = t; CHECK(yield_row_next(&r, &a, t, 384) == 1);
	r.count = 0xffffffffu; r.last = t; CHECK(yield_row_next(&r, &a, t, 384) == 8);
	/* a whole wait of 5 ms: how many calls, now and before */
	{ struct yield_row q = { 0 }; uint64_t s = 500000, e = s + 96000; unsigned n = 0;
	  while (s < e) { uint32_t k; s += 8; k = yield_row_next(&q, &a, s, 384); s += 19 * k; q.last = s; n++; }
	  printf("a wait of 5 ms: %u calls, before %u; the end seen %llu us late at most\n", n, 96000 / 8, (unsigned long long)8 * 19 * 10 / 192); CHECK(n < 1500); }
	printf(bad ? "%d FAILED\n" : "all ok\n", bad); return bad != 0;
}
