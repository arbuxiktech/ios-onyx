/*
 * thermal=3's arithmetic (drivers/board/thermal.c between "xm-core begin" and "xm-core end"), from the ios-hyper folder:
 *   sed -n '/xm-core begin/,/xm-core end/p' drivers/board/thermal.c > /tmp/xm-core.inc
 *   cc -fsanitize=address,undefined -Wall -I/tmp tools/ios-hyper/tests/thermal-skin-test.c && ./a.out
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#define MIN(a, b) ((a) < (b) ? (a) : (b))
#define TH_NONE (-2730)
#define XM_LEAD_MOST 50
#include "xm-core.inc"
int main(void)
{
	static const uint32_t d8[] = { 0, 264, 362, 510, 644, 688, 763, 873, 937, 1025 };
	static const uint32_t full[] = { 0, 264, 362, 510, 644, 688, 763, 873, 937, 1050, 1100, 1150 };
	int32_t a = TH_NONE;

	assert(xm_average(TH_NONE, TH_NONE, 1000) == TH_NONE && xm_average(TH_NONE, 500, 1000) == 500 && xm_average(500, TH_NONE, 1000) == 500);
	a = 400;
	for (int i = 0; i < 60; i++) a = xm_average(a, 800, 1000);
	assert(a > 600 && a < 700);                     /* a minute: about two thirds of the way */
	for (int i = 0; i < 300; i++) a = xm_average(a, 800, 1000);
	assert(a == 800);                               /* and it arrives */
	for (int i = 0; i < 600; i++) a = xm_average(a, 300, 1000);
	assert(a == 300 && xm_average(300, 900, 0) != 0 && xm_average(300, 900, 100000) == 900);
	assert(xm_skin_of(380, 780, 8) == 430 && xm_skin_of(380, 460, 8) == 390 && xm_skin_of(380, 1100, 8) == 430);
	assert(xm_skin_of(380, 300, 8) == 380 && xm_skin_of(380, 780, 0) == 380 && xm_skin_of(380, TH_NONE, 8) == 380);
	assert(xm_warm_of(0, 369) == 0 && xm_warm_of(0, 370) == 1 && xm_warm_of(1, 351) == 1 && xm_warm_of(1, 350) == 0);
	assert(xm_warm_of(1, 410) == 2 && xm_warm_of(2, 391) == 2 && xm_warm_of(2, 390) == 1 && xm_warm_of(2, 340) == 0);
	assert(xm_places(d8, 10, 937) == 1 && xm_places(full, 12, 937) == 3 && xm_places(d8, 10, UINT32_MAX) == 0);
	assert(d8[9 - xm_places(d8, 10, 763)] == 763 && full[11 - xm_places(full, 12, 644)] == 644);
	assert(xm_places(d8, 10, 1) == 9 - 0 && xm_places(d8, 0, 1) == 0 && xm_places(d8, 1, 1) == 0);
	puts("thermal-skin-test: ok");
	return 0;
}
