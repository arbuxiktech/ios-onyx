/*
 * The steps counted from the accelerometer (components/sensors/pedometer.inc, own_step).
 * d=$(mktemp -d); sed -n '/^static struct {  /,/^static int hub_steps/p' components/sensors/pedometer.inc | sed '$d' > $d/own.h
 * cc -fsanitize=address,undefined -Wall -I $d tools/ios-hyper/tests/pedometer-test.c -lm && ./a.out
 */
#include <math.h>
#include <stdbool.h>
#include <stdlib.h>
#include <stdio.h>
#include "own.h"
static double t = 100;
static void walk(double seconds, double hertz, double g)
{
	for (double end = t + seconds; t < end; t += 0.02) own_step(1 + g * sin(2 * M_PI * hertz * t), t);
}
int main(void)
{
	int bad = 0;
	walk(10, 1, 0);
	if (own.steps != 0 || own.last_t - own.still_since < 9) bad++, puts("still");
	unsigned was = own.steps; walk(20, 2, 0.35);
	printf("walk 40: %u\n", own.steps - was); if (abs((int)(own.steps - was) - 40) > 3) bad++;
	was = own.steps; walk(10, 2.8, 0.8);
	printf("run 28: %u\n", own.steps - was); if (abs((int)(own.steps - was) - 28) > 3) bad++;
	walk(5, 1, 0); was = own.steps; walk(1, 2, 0.5); walk(5, 1, 0);
	printf("two shakes: %u\n", own.steps - was); if (own.steps != was) bad++;
	was = own.steps; walk(20, 12, 0.5);
	printf("trembling: %u\n", own.steps - was); if (own.steps - was > 4) bad++;
	printf(bad ? "BAD %d\n" : "all good\n", bad);
	return bad;
}
