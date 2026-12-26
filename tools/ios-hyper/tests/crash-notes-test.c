/* cc -fsanitize=address,undefined -Wall -I arch/arm64/kernel tools/ios-hyper/tests/crash-notes-test.c && ./a.out */
#define _GNU_SOURCE
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
static char *test_strnstr(const char *s, const char *f, size_t n)
{
	size_t l = strlen(f);
	for (size_t i = 0; i + l <= n && s[i]; i++) if (!strncmp(s + i, f, l)) return (char *)s + i;
	return NULL;
}
#define strnstr test_strnstr
#include "crash_notes.h"
static struct crash_notes n;
static void show(void) { for (int i = 0; i < NOTE_LINES; i++) printf("|%s\n", n.line[i]); puts(""); }
int main(void)
{
	uint64_t f[16] = { 0x1a2b3c4d0, 0x1a2b3c4d4, 0x104567890, 0x199999990, 0x1a2b3c4d0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 0x1fffffff0 }, b[8] = { 0, 0, 0x104000000 };
	char p[8][72] = { "", "", "Application/X/TikTok.app/Frameworks/TikTokCore.framework/T" };

	notes_app(&n, "TikTok", 6); notes_app(&n, "AVeryLongApplicationName", 24); notes_app(&n, "TikTok", 6);
	assert(n.app_at == 2);
	notes_line(&n, "thermal: hot: 41 b37 d76 game cpu 2208/2284 gpu 937 s0");
	notes_line(&n, "haptic: way: waves 11, bus errors 0"); notes_line(&n, "cam8: onyx cam: more: vc0 dt2b x5120");
	notes_line(&n, "adsp: mic: more: fn 12 seq 3"); notes_line(&n, "sensors: found: registry resampler");
	notes_line(&n, "sensors: missed: 4 /a/b"); notes_line(&n, "sensors: 2 a0 g0");
	assert(!strcmp(n.line[22], "hot 41 b37 d76 game cpu 2208/2284 gpu 937 s0") && !strcmp(n.line[23], "hap waves 11, bus errors 0"));
	assert(!strcmp(n.line[24], "cam vc0 dt2b x5120") && !strcmp(n.line[25], "mic fn 12 seq 3") && n.line[13][0] == 0 && n.line[14][0] == 0);
	assert(!strcmp(n.line[26], "sen registry resampler") && !strcmp(n.line[27], "sen no 4 /a/b") && !strcmp(n.line[21], "sen 2 a0 g0"));
	notes_line(&n, "ramfs-flash: read: TikTok 9s 412M 903r 2210/140 c3/612");
	assert(!strcmp(n.line[27], "rd TikTok 9s 412M 903r 2210/140 c3/612"));
	notes_line(&n, "HakiosMetal[backboardd 71]: notes: kept 812 new 3 bad 0 cut 0");
	notes_line(&n, "exec: SIGKILL to TikTok[400] from runningboardd[50], reason namespace 15 code 0xdead10cc");
	assert(n.line[1][0] == 0);                      /* closed by the owner */
	notes_line(&n, "exec: SIGKILL to backboardd[71] from kernel_task[0], reason namespace 1 code 0x2");
	assert(n.line[1][0] == 0);                      /* no app */
	notes_line(&n, "exec: SIGKILL to TikTok[400] from kernel_task[0], reason namespace 1 code 0x2"); show();
	assert(strstr(n.line[1], "out of memory"));
	notes_line(&n, "exec: SIGKILL to AVeryLongApplicationName[401] from runningboardd[9], reason namespace 15 code 0x8badf00d"); show();
	assert(strstr(n.line[1], "it hung"));
	notes_line(&n, "HakiosMetal[TikTok 402]: uncaught NSInvalidArgumentException: -[NBTexture foo:bar:]: unrecognized selector sent to instance 0x1234567890abcdef and more text that is cut");
	notes_line(&n, "exec: abort by TikTok[402], namespace 6 code 0: something later");
	notes_crash(&n, "TikTok", 402, 6, 0x1abc000, 0x10, f, 16, b, p, 8); show();
	assert(strstr(n.line[1], "TikTok[402] signal 6") && !strncmp(n.line[2], "NSInvalidArgumentException: -[NBTexture", 39) && n.line[3][0] != 0);
	assert(!strncmp(n.line[4], "1a2b3c4d0 1a2b3c4d4 104567890 199999990", 39) && !strcmp(n.line[8], "#2 T +567890"));
	f[0] = 5; notes_crash(&n, "TikTok", 402, 11, 0, 0, f, 16, b, p, 8); assert(strstr(n.line[1], "signal 6"));  /* the first stays */
	notes_crash(&n, "Other", 500, 11, 0, 0xdeadbeef8, f, 2, b, p, 2);
	assert(!strcmp(n.line[2], "bad address deadbeef8") && n.line[5][0] == 0);
	b[2] = 0; notes_crash(&n, "Far", 501, 6, 0, 0, f, 16, b, p, 8); show();    /* in no image: not named */
	assert(n.line[2][0] == 0 && n.line[8][0] == 0);
	/* live metal-refusal and app-draw/gl-note stay visible even after an earlier crash */
	memset(&n, 0, sizeof(n));
	notes_crash(&n, "TikTok", 601, 11, 0, 0, f, 2, b, p, 2);
	assert(!strcmp(n.line[2], "bad address 0"));
	notes_line(&n, "HakiosMetal[minecraftpe 600]: app-draw: m3 g42 n0 p42 e42 pa0 bl0");
	assert(!strcmp(n.line[10], "minecraftpe: m3 g42 n0 p42 e42 pa0 bl0"));
	notes_line(&n, "HakiosMetal[minecraftpe 600]: metal-refusal: pipe: Unsup{feature: Foo, needs: Bar}");
	assert(strstr(n.line[11], "minecraftpe! pipe: Unsup{feature: Foo"));
	notes_line(&n, "HakiosMetal[SystemCheck 652]: metal-refusal: pipe: Translation { error: InvalidInput(InputError { kind: Intrinsic(DeclaredSignatureMismatch { name: \"air.get_sample_position.v2f32\" }), at: Function");
	{
		char two[2 * NOTE_COLUMNS + 2];

		snprintf(two, sizeof(two), "%s%s", n.line[11], n.line[12]);
		assert(strstr(two, "SystemCheck! Intrinsic(DeclaredSignatureMismatch { name: \"air.get_sample_po"));
	}
	notes_line(&n, "EnableOpenGL[GeometryJump 605]: gl-note: 1848x854 f1 mid=ff112233");
	assert(!strcmp(n.line[10], "GL GeometryJump: 1848x854 f1 mid=ff112233"));
	notes_line(&n, "EnableOpenGL[GeometryJump 605]: gl-note: 120 fps 1912x880 10.5ms+");
	assert(!strcmp(n.line[10], "GL GeometryJump: 120 fps 1912x880 10.5ms+") && strlen(n.line[10]) <= 44);
	/* (2026-12-25) lines of their own: the frame rate asked for, why OpenGL failed; another app's Metal line leaves them */
	notes_line(&n, "EnableOpenGL[GeometryJump 605]: gl-note: asks interval 1 0 0 (up to 120)");
	notes_line(&n, "EnableOpenGL[GeometryJump 605]: gl-note: S11 libsystem+4 GeometryJump+9924");
	notes_line(&n, "MESA: error: ZINK: vkCreateDevice failed (VK_ERROR_FEATURE_NOT_PRESENT)");
	notes_line(&n, "HakiosMetal[minecraftpe 700]: app-draw: p1 pa2");
	assert(!strncmp(n.line[19], "GL GeometryJump: asks interval 1", 32));
	assert(!strcmp(n.line[20], "GL GeometryJump: S11 libsystem+4 GeometryJum"));
	assert(!strncmp(n.line[12], "ZINK: vkCreateDevice failed", 27));
	assert(!strncmp(n.line[10], "minecraftpe: p1", 15));
	notes_line(&n, "EnableOpenGL[GeometryJump 605]: gl-note: NO CORE why");
	assert(!strcmp(n.line[20], "GL GeometryJump: NO CORE why"));
	notes_line(&n, "cam8: onyx cam: IMX882 NO FRAME for 1000 ms: csid top 0x0 rx 0x10 path 0x0 buf 0x0; SMMU fault 0x0");
	assert(!strncmp(n.line[13], "cam IMX882 NO FRAME for 1000 ms", 31) && strlen(n.line[13]) == NOTE_COLUMNS);
	notes_line(&n, "adsp: mic: try 2: the bottom microphone NOT ON (state 3), the top one ON (state 0); mode 1, bias code 2");
	assert(!strncmp(n.line[14], "mic the bottom microphone NOT ON (state 3)", 42));
	notes_line(&n, "hakios: camera: gpu: the picture is the processor's");
	assert(!strcmp(n.line[13], "cam: gpu: the picture is the processor's"));
	notes_line(&n, "HakiosMetal[TikTok 602]: metal-refusal: pipe: Unsup{feature: VertexFormat}");
	notes_crash(&n, "TikTok", 602, 11, 0, 0, f, 2, b, p, 2);
	assert(strstr(n.line[2], "pipe: Unsup{feature: VertexFormat}"));
	notes_line(&n, "HakiosMetal[minecraftpe 600]: m2v-tele 125: H frame-gpu <1=9 <2=0");
	notes_line(&n, "HakiosMetal[minecraftpe 600]: m2v-tele 125: H frame-enc <1=0 <2=3 <4=7");
	notes_line(&n, "HakiosMetal[minecraftpe 600]: m2v-tele 125: G commit-to-complete n=2846 total=22800ms max=49ms mean=8011us");
	notes_line(&n, "HakiosMetal[minecraftpe 600]: m2v-tele 125: TH cpu 14321ms in 5003ms | Rendering_Pool(0):3301 MINECRAFT:2100");
	notes_line(&n, "HakiosMetal[minecraftpe 600]: m2v-tele 125: THb m2v-complete:900 #12ab:400");
	notes_line(&n, "HakiosMetal[backboardd 71]: m2v-tele 130: H frame-enc <1=628");
	notes_line(&n, "HakiosMetal[camera 90]: m2v-tele 130: H frame-enc <1=5");
	notes_line(&n, "HakiosMetal[camera 90]: m2v-tele 130: G commit-to-complete n=1 total=1ms max=1ms mean=1us");
	notes_line(&n, "HakiosMetal[camera 90]: m2v-tele 130: TH cpu 3ms in 5072ms | #040f:1");
	notes_line(&n, "HakiosMetal[camera 90]: m2v-tele 130: THb #1:1");
	notes_line(&n, "adsp: call: hear ON, amp ON, talk NO, mics NO"); assert(!strcmp(n.line[14], "call hear ON, amp ON, talk NO, mics NO"));
	/* (12-23) the video being decoded */
	notes_line(&n, "hakios: video: videocodecd[312]: now: avc1 1080x1920 30/s 5.2 ms max 12"); assert(!strcmp(n.line[28], "vid avc1 1080x1920 30/s 5.2 ms max 12"));
	notes_line(&n, "hakios: video: videocodecd[312]: create avc1: 0"); assert(!strcmp(n.line[28], "vid avc1 1080x1920 30/s 5.2 ms max 12"));
	for (int i = 0; i < 9; i++) { char t[64]; snprintf(t, sizeof(t), "hakios: save: %d.0 photo coded in 900 ms (0)", i); notes_line(&n, t); }
	assert(!strcmp(n.line[29], "1.0 photo coded in 900 ms (0)") && !strcmp(n.line[36], "8.0 photo coded in 900 ms (0)"));
	notes_line(&n, "hakios: camera: save: 12.5 photo made 4032x3024 in 410 ms"); assert(!strcmp(n.line[36], "12.5 photo made 4032x3024 in 410 ms"));
	notes_line(&n, "hakios: video: cameracaptured[80]: paravirtual encoder: set RealTime (not a number) 0.00"); assert(!strncmp(n.line[36], "12.5", 4));
	notes_line(&n, "hakios: video: cameracaptured[80]: paravirtual encoder: first frame 1920x1080, 90000 bytes (key)");
	assert(!strcmp(n.line[36], "first frame 1920x1080, 90000 bytes (key)") && !strncmp(n.line[35], "12.5", 4));
	notes_line(&n, "sensors: attach OK, 412 files read"); assert(!strcmp(n.line[21], "sen attach OK, 412 files read"));
	notes_line(&n, "novatek: next: 9 receive doorbell"); assert(!strcmp(n.line[15], "tch next: 9 receive doorbell"));
	notes_line(&n, "novatek: dma: works"); assert(!strcmp(n.line[15], "tch dma: works"));
	assert(!strcmp(n.line[17], "minecr H frame-enc <1=0 <2=3 <4=7"));
	assert(!strcmp(n.line[18], "minecr wait total=22800ms max=49ms mean=8011"));
	assert(!strcmp(n.line[19], "TH 14321/5003 Rendering_Pool(0):3301 MINECRA"));
	assert(!strcmp(n.line[20], "THb m2v-complete:900 #12ab:400"));
	for (int i = 0; i < 200000; i++) {              /* any text at all */
		char t[600]; static const char *const heads[] = { "exec: SIGKILL to ", "exec: abort by ", "HakiosMetal[", "HakiosMetal[a 1]: m2v-tele 1: TH cpu 5ms in " };
		int u = sprintf(t, "%s", heads[i & 3]);
		for (int k = u; k < 599; k++) { i += 0; t[k] = (char)(33 + (unsigned)(i * 7919 + k * 104729) % 90); } t[u + i % (599 - u)] = 0;
		notes_line(&n, t);
	}
	puts("crash notes ok");
	return 0;
}
