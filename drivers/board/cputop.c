/*
 * Every 30 seconds (boot-arg cputop=S: every S; cputop=0: never), the processes that took the most CPU time since the last
 * time, by name and pid, and how many processes came and went meanwhile; then each CPU's busy share in that time and the
 * clock it runs at now (a loop of additions on each, 2 to 130 us). (popsicle, 2026-11-25: on by itself, for the heat.) (All cores at 98-100 % for the first minute and
 * more after boot -- the governor's own line says how busy each CPU is, not for whom.)
 *
 * A process's time is its task's (recount_task_times: every thread's, the ones that are gone too), taken from each live
 * process in turn (proc_iterate holds a reference to it meanwhile). A process that came and went between two looks is
 * not seen, only counted: what each process had at the last look is kept by pid.
 */
#include <sys/param.h>
#include <sys/systm.h>
#include <sys/proc_internal.h>
#include <kern/startup.h>
#include <kern/recount.h>
#include <kern/thread.h>
#include <kern/clock.h>
#include <machine/machine_routines.h>
#include <pexpert/pexpert.h>

#define CPUTOP_PROCS            640
#define CPUTOP_SHOWN            7               /* (a line of hakios_tl() is 191 characters at most) */
#define CPUTOP_MAX_SECONDS      3600

extern void hakios_tl(const char *format, ...) __printflike(1, 2);
extern task_t proc_task(proc_t);
extern task_t kernel_task;

struct cputop_entry {
	int             pid;
	uint64_t        total;          /* user and system, absolute time */
	uint64_t        took;           /* since the last look */
	uint64_t        system, system_took;    /* of these in the kernel */
	char            name[24];
};

static struct cputop_entry cputop_was[CPUTOP_PROCS], cputop_now[CPUTOP_PROCS];
static uint32_t cputop_was_count, cputop_now_count, cputop_new;
static uint32_t cputop_seconds = 30;

extern uint64_t hakios_cpu_idle_mach(int cpu);
extern bool hakios_cpu_run_on(int cpu);         /* osfmk/arm64/cpu_idle.c */
extern void hakios_kernel_threads_top(char *line, size_t size, unsigned shown);

/* the MHz of the core this thread is on: 20000 dependent additions, one a cycle (MiniIOMobileFramebuffer.cpp's loop) */
static uint32_t
cputop_mhz(void)
{
	uint64_t t0, t1, ns, x = 1, n = 2000;
	boolean_t enabled = ml_set_interrupts_enabled(FALSE);

	t0 = mach_absolute_time();
	__asm__ volatile ("1:\n\tadd %0, %0, %0\n\tadd %0, %0, %0\n\tadd %0, %0, %0\n\tadd %0, %0, %0\n\tadd %0, %0, %0\n\t"
	    "add %0, %0, %0\n\tadd %0, %0, %0\n\tadd %0, %0, %0\n\tadd %0, %0, %0\n\tadd %0, %0, %0\n\tsubs %1, %1, #1\n\tb.ne 1b"
	    : "+r" (x), "+r" (n) : : "cc");
	t1 = mach_absolute_time();
	(void)ml_set_interrupts_enabled(enabled);
	absolutetime_to_nanoseconds(t1 - t0, &ns);
	return ns ? (uint32_t)(20000ull * 1000 / ns) : 0;
}

/* "cpus: 12%@1669 ...": busy share since the last look and MHz of each CPU (none for one that is off or parked) */
static void
cputop_cpus(uint64_t passed)
{
	static uint64_t idle_was[MAX_CPUS];
	const ml_topology_info_t *topology = ml_get_topology_info();
	char line[170] = "";
	int at = 0;

	for (unsigned i = 0; i < topology->num_cpus && i < MAX_CPUS && at < (int)sizeof(line) - 1; i++) {
		uint64_t idle, took;

		idle = hakios_cpu_idle_mach((int)i);
		took = idle - idle_was[i];
		idle_was[i] = idle;
		at += snprintf(line + at, sizeof(line) - (size_t)at, " %llu%%", passed != 0 && took < passed ? 100 * (passed - took) / passed : 0);
		if (at < (int)sizeof(line) - 1 && hakios_cpu_run_on((int)i)) {
			at += snprintf(line + at, sizeof(line) - (size_t)at, "@%u", cputop_mhz());
		}
	}
	(void)hakios_cpu_run_on(-1);
	hakios_tl("cputop: cpus (busy@MHz):%s\n", line);
}

static int
cputop_one(proc_t p, void *arg __unused)
{
	struct cputop_entry *e;
	struct recount_times_mach times;
	task_t task = proc_task(p);
	int pid = proc_pid(p);
	uint32_t i;

	if (task == TASK_NULL || cputop_now_count >= CPUTOP_PROCS) {
		return PROC_RETURNED;
	}
	times = recount_task_times(task);
	e = &cputop_now[cputop_now_count++];
	e->pid = pid;
	e->total = times.rtm_user + times.rtm_system;
	e->took = e->total;
	e->system = e->system_took = times.rtm_system;
	for (i = 0; i < cputop_was_count; i++) {
		if (cputop_was[i].pid == pid) {
			e->took = e->total >= cputop_was[i].total ? e->total - cputop_was[i].total : 0;
			e->system_took = e->system >= cputop_was[i].system ? e->system - cputop_was[i].system : 0;
			break;
		}
	}
	if (i == cputop_was_count && cputop_was_count != 0) {
		cputop_new++;
	}
	strlcpy(e->name, proc_best_name(p), sizeof(e->name));
	return PROC_RETURNED;
}

/*
 * (popsicle 12-10 prof1) boot-arg prof=NAME (prof_us=N, default 1000): osfmk/arm64/cpu_idle.c samples that process; each
 * round "prof:" lines: the counts, its shared cache (base, size, slide), then the busiest buckets of each kind as "hex:n"
 * (hex = address >> 5; user addresses as they are: unslide the cache's with its slide), then for user buckets outside the
 * cache the file each is in ("prof: file START-END +OFFSET PATH"). Decoded on the PC: work/perf-1207/profsym.py.
 */
#include <sys/bsdtask_info.h>
#include <sys/vnode.h>

#define PROF_KEYS       8192
#define PROF_FILES      24

extern void hakios_prof_set(task_t task, uint32_t us);
extern uint32_t hakios_prof_take(uint64_t *keys, uint32_t *counts, uint32_t max, uint32_t *stats);
extern bool hakios_prof_cache(task_t task, uint64_t *base, uint64_t *size, uint64_t *slide);

static char prof_name[24];
static uint32_t prof_us = 1000;
static uint64_t prof_keys[PROF_KEYS];
static uint32_t prof_counts[PROF_KEYS];

/* the `shown` biggest of kind `type` to the front of [from, n) (selection), printed 9 to a line; returns how many */
static uint32_t
prof_top(uint32_t n, uint32_t from, uint64_t type, uint32_t shown, const char *what)
{
	uint32_t got = 0;
	char line[180];
	int at = 0;

	for (uint32_t s = from; s < n && got < shown; s++) {
		uint32_t best = UINT32_MAX;

		for (uint32_t i = s; i < n; i++) {
			if (prof_keys[i] >> 56 == type && (best == UINT32_MAX || prof_counts[i] > prof_counts[best])) {
				best = i;
			}
		}
		if (best == UINT32_MAX) {
			break;
		}
		if (best != s) {
			uint64_t k = prof_keys[s];
			uint32_t c = prof_counts[s];

			prof_keys[s] = prof_keys[best];
			prof_counts[s] = prof_counts[best];
			prof_keys[best] = k;
			prof_counts[best] = c;
		}
		at += snprintf(line + at, sizeof(line) - (size_t)at, " %llx:%u", prof_keys[s] & ((1ull << 56) - 1), prof_counts[s]);
		got++;
		if (got % 9 == 0) {
			hakios_tl("prof: %s%s\n", what, line);
			at = 0;
		}
	}
	if (at != 0) {
		hakios_tl("prof: %s%s\n", what, line);
	}
	return got;
}

static void
prof_round(void)
{
	uint32_t stats[8], n, shown;
	uint64_t base = 0, size = 0, slide = 0;
	uint64_t file_start[PROF_FILES], file_end[PROF_FILES];
	uint32_t files = 0;
	int pid = -1;
	proc_t p;
	task_t task;

	for (uint32_t i = 0; i < cputop_now_count; i++) {
		if (strcmp(cputop_now[i].name, prof_name) == 0) {
			pid = cputop_now[i].pid;
			break;
		}
	}
	p = pid >= 0 ? proc_find(pid) : PROC_NULL;
	if (p == PROC_NULL) {
		hakios_prof_set(TASK_NULL, prof_us);
		hakios_tl("prof: no process %s now\n", prof_name);
		return;
	}
	task = proc_task(p);
	n = hakios_prof_take(prof_keys, prof_counts, PROF_KEYS, stats);
	hakios_prof_set(task, prof_us);
	(void)hakios_prof_cache(task, &base, &size, &slide);
	hakios_tl("prof: %s[%d] %u s: user %u kernel %u (full %u) | sent %u not %u other %u looks %u busy %u | %u keys | "
	    "cache %llx size %llx slide %llx\n", prof_name, pid, cputop_seconds, stats[0], stats[1], stats[2], stats[3], stats[4],
	    stats[5], stats[6], stats[7], n, base, size, slide);
	shown = prof_top(n, 0, 1, 270, "pc");
	shown += prof_top(n, shown, 2, 90, "lr");
	shown += prof_top(n, shown, 3, 45, "kpc");
	shown += prof_top(n, shown, 4, 36, "klr");
	/* the files of the user buckets shown that are outside the cache */
	for (uint32_t i = 0; i < shown && files < PROF_FILES; i++) {
		uint64_t type = prof_keys[i] >> 56, addr = (prof_keys[i] & ((1ull << 56) - 1)) << 5;
		struct proc_regioninfo_internal ri = {};
		uintptr_t vp = 0;
		uint32_t vid = 0, f;
		char path[128] = "?";
		int len = sizeof(path);

		if (type == 3 || (addr >= base && addr < base + size)) {
			continue;
		}
		for (f = 0; f < files; f++) {
			if (addr >= file_start[f] && addr < file_end[f]) {
				break;          /* (that region said already) */
			}
		}
		if (f < files) {
			continue;
		}
		if (fill_procregioninfo(task, addr, &ri, &vp, &vid) == 0 || ri.pri_address > addr) {
			continue;
		}
		if (vp != 0 && vnode_getwithvid((vnode_t)vp, vid) == 0) {
			(void)vn_getpath((vnode_t)vp, path, &len);
			vnode_put((vnode_t)vp);
		}
		file_start[files] = ri.pri_address;
		file_end[files++] = ri.pri_address + ri.pri_size;
		hakios_tl("prof: file %llx-%llx +%llx %s\n", ri.pri_address, ri.pri_address + ri.pri_size, ri.pri_offset, path);
	}
	proc_rele(p);
}

/*
 * (onyx, 12-16) selftest=2: what spins. Each round "spin: SECONDS NAME MS ..." (who had the CPU), and for a program or the
 * kernel with more than SPIN_MS of the round: its busiest thread, three of its stacks, the busiest places it was caught at.
 * Addresses: "c+HEX" the shared cache's as in its files, "NAME+HEX" an offset into that file's mapping's file, "k+HEX" the
 * kernel's, unslid, above 0xfffffff000000000. Lines of 78 characters at most: the loader shows them twice as big.
 */
#define SPIN_MS         3000
#define SPIN_LINE       78
extern bool hakios_busy_thread(task_t task, uint32_t ms, uint64_t *tid, char *name, size_t size, uint32_t *user_ms,
    uint32_t *kernel_ms);
extern unsigned hakios_thread_frames(task_t task, uint64_t tid, uint64_t *out, unsigned max);
static bool spin_on;
#define SPIN_FILES      10
static struct {
	char name[16];
	uint32_t count;
} spin_files[SPIN_FILES];         /* (cputop_thread's alone) */

/* one more word on the line, a new line when it is full; NULL: what is there is said */
static void
spin_word(const char *head, char *line, int *at, const char *word)
{
	if (*at != 0 && (word == NULL || *at + 1 + (int)strlen(word) > SPIN_LINE)) {
		hakios_tl("%s\n", line);
		*at = 0;
	}
	if (word != NULL) {
		*at += snprintf(line + *at, SPIN_LINE + 2 - (size_t)*at, "%s%s", *at == 0 ? head : " ", *at == 0 ? "" : word);
		if (*at == (int)strlen(head)) {
			*at += snprintf(line + *at, SPIN_LINE + 2 - (size_t)*at, " %s", word);
		}
	}
}

static void
spin_where(task_t task, uint64_t addr, uint64_t base, uint64_t size, uint64_t slide, char *out, size_t room)
{
	struct proc_regioninfo_internal ri = {};
	uintptr_t vp = 0;
	uint32_t vid = 0;
	char path[128] = "";
	int len = sizeof(path);
	const char *file;

	if (addr >= base && addr < base + size) {
		snprintf(out, room, "c+%llx", addr - slide);
		return;
	}
	if (fill_procregioninfo(task, addr, &ri, &vp, &vid) == 0 || ri.pri_address > addr) {
		snprintf(out, room, "?%llx", addr);
		return;
	}
	if (vp != 0 && vnode_getwithvid((vnode_t)vp, vid) == 0) {
		if (vn_getpath((vnode_t)vp, path, &len) != 0) {
			path[0] = 0;
		}
		vnode_put((vnode_t)vp);
	}
	file = strrchr(path, '/');
	snprintf(out, room, "%.12s+%llx", file != NULL ? file + 1 : "?", addr - ri.pri_address + ri.pri_offset);
}

static void
spin_look(task_t task, const char *who)
{
	uint64_t tid = 0, base = 0, size = 0, slide = 0, frames[9];
	uint32_t user = 0, kernel = 0, n, stats[8], total = 0;
	char name[40] = "", line[SPIN_LINE + 4] = "", word[48];
	int at = 0;

	hakios_prof_set(task, 1000);
	(void)hakios_prof_take(prof_keys, prof_counts, PROF_KEYS, stats);       /* (what was counted for another) */
	if (!hakios_busy_thread(task, 1500, &tid, name, sizeof(name), &user, &kernel)) {
		hakios_tl("spin+ %s: no thread took any time\n", who);
		hakios_prof_set(TASK_NULL, 1000);
		return;
	}
	n = hakios_prof_take(prof_keys, prof_counts, PROF_KEYS, stats);
	hakios_prof_set(TASK_NULL, 1000);
	hakios_tl("spin+ %.16s/%.28s: user %u kernel %u of 1500 ms\n", who, name, user, kernel);
	(void)hakios_prof_cache(task, &base, &size, &slide);
	for (int look = 0; task != kernel_task && look < 3; look++) {
		unsigned depth = hakios_thread_frames(task, tid, frames, look == 0 ? 9 : 5);

		for (unsigned i = 0; i < depth; i++) {
			spin_where(task, frames[i], base, size, slide, word, sizeof(word));
			spin_word("spin+  at", line, &at, word);
		}
		spin_word("", line, &at, NULL);
		delay_for_interval(37, NSEC_PER_MSEC);
	}
	for (uint32_t i = 0; i < n; i++) {
		uint64_t type = prof_keys[i] >> 56;

		total += type == 1 || type == 3 ? prof_counts[i] : 0;
	}
	/* (12-22) and in which files the program was: its own code, the Metal layer, Turnip, the shared cache (c), the kernel (k) */
	bzero(spin_files, sizeof(spin_files));
	for (uint32_t i = 0; i < n; i++) {
		uint64_t type = prof_keys[i] >> 56;
		uint32_t f;
		char *cut;

		if ((type != 1 && type != 3) || prof_counts[i] == 0) {
			continue;
		}
		if (type == 3) {
			snprintf(word, sizeof(word), "k");
		} else {
			spin_where(task, (prof_keys[i] & ((1ull << 56) - 1)) << 5, base, size, slide, word, sizeof(word));
		}
		if ((cut = strchr(word, word[0] == '?' ? '?' : '+')) != NULL) {
			cut[word[0] == '?'] = 0;        /* (no file: all as "?") */
		}
		for (f = 0; f < SPIN_FILES - 1 && spin_files[f].name[0] != 0 && strncmp(spin_files[f].name, word, 15) != 0; f++) {
		}
		if (spin_files[f].name[0] == 0) {
			strlcpy(spin_files[f].name, f == SPIN_FILES - 1 ? "others" : word, sizeof(spin_files[f].name));
		}
		spin_files[f].count += prof_counts[i];
	}
	for (int shown = 0; shown < SPIN_FILES; shown++) {
		uint32_t best = 0;

		for (uint32_t f = 1; f < SPIN_FILES; f++) {
			best = spin_files[f].count > spin_files[best].count ? f : best;
		}
		if (spin_files[best].count == 0 || total == 0) {
			break;
		}
		snprintf(word, sizeof(word), "%s:%llu%%", spin_files[best].name, 100ull * spin_files[best].count / total);
		spin_word("spin+  in", line, &at, word);
		spin_files[best].count = 0;
	}
	spin_word("", line, &at, NULL);
	for (int shown = 0; shown < 8; shown++) {
		uint32_t best = UINT32_MAX;
		uint64_t addr;

		for (uint32_t i = 0; i < n; i++) {
			uint64_t type = prof_keys[i] >> 56;

			if ((type == 1 || type == 3) && prof_counts[i] != 0 && (best == UINT32_MAX || prof_counts[i] > prof_counts[best])) {
				best = i;
			}
		}
		if (best == UINT32_MAX) {
			break;
		}
		addr = (prof_keys[best] & ((1ull << 56) - 1)) << 5;
		if (prof_keys[best] >> 56 == 3) {
			snprintf(word, sizeof(word), "k+%llx", addr);
		} else {
			spin_where(task, addr, base, size, slide, word, sizeof(word));
		}
		{
			size_t l = strlen(word);

			snprintf(word + l, sizeof(word) - l, ":%u%%", total != 0 ? 100 * prof_counts[best] / total : 0);
		}
		spin_word("spin+  hot", line, &at, word);
		prof_counts[best] = 0;
	}
	spin_word("", line, &at, NULL);
}

/* (cputop_now: sorted, the biggest first) */
static void
spin_round(void)
{
	char line[SPIN_LINE + 4] = "", head[16], word[48];
	int at = 0, looked = 0;
	uint64_t ns;

	absolutetime_to_nanoseconds(mach_absolute_time(), &ns);
	snprintf(head, sizeof(head), "spin: %llu", ns / NSEC_PER_SEC);
	for (uint32_t i = 0; i < 4 && i < cputop_now_count; i++) {
		absolutetime_to_nanoseconds(cputop_now[i].took, &ns);
		snprintf(word, sizeof(word), "%.12s:%llu", cputop_now[i].name, ns / NSEC_PER_MSEC);
		if (at + 1 + (int)strlen(word) <= SPIN_LINE) {          /* (one line a round) */
			spin_word(head, line, &at, word);
		}
	}
	spin_word("", line, &at, NULL);
	for (uint32_t i = 0; i < 3 && i < cputop_now_count && looked < 2; i++) {
		proc_t p;

		absolutetime_to_nanoseconds(cputop_now[i].took, &ns);
		if (ns / NSEC_PER_MSEC < SPIN_MS) {
			break;
		}
		if (cputop_now[i].pid == 0) {
			spin_look(kernel_task, "kernel");
			looked++;
		} else if ((p = proc_find(cputop_now[i].pid)) != PROC_NULL) {
			spin_look(proc_task(p), cputop_now[i].name);
			proc_rele(p);
			looked++;
		}
	}
}

/*
 * (12-22) Spotlight's indexer stuck: on the phone searchd burnt two cores for the whole of a game, its index's threads all in
 * libdispatch's __DISPATCH_WAIT_FOR_ENQUEUER__ (thread_switch over and over, for a thread that never came). Why that one never
 * came is not known. More than a whole core for two looks in a row, most of it in the kernel (an indexer at work is in user
 * code): it is ended, and launchd starts it again when somebody searches. SEARCHD_ENDS times a run at most; searchd_guard=0: never.
 */
#define SEARCHD_ENDS    3
static TUNABLE(uint32_t, searchd_guard, "searchd_guard", 1);

static void
searchd_look(uint64_t passed)
{
	static int stuck_pid = -1;
	static unsigned ends;

	for (uint32_t i = 0; searchd_guard != 0 && i < cputop_now_count; i++) {
		const struct cputop_entry *e = &cputop_now[i];

		if (strcmp(e->name, "searchd") != 0) {
			continue;
		}
		if (e->took <= passed || e->system_took <= e->took / 2) {
			stuck_pid = -1;
		} else if (stuck_pid != e->pid) {
			stuck_pid = e->pid;
		} else if (ends < SEARCHD_ENDS) {
			ends++;
			stuck_pid = -1;
			hakios_tl("spin: searchd[%d] STUCK, ended (%u of %u)\n", e->pid, ends, SEARCHD_ENDS);
			proc_signal(e->pid, SIGKILL);
		}
		return;
	}
}

static void
cputop_thread(void *arg __unused, wait_result_t w __unused)
{
	uint64_t then = mach_absolute_time(), looked = then;

	for (;;) {
		uint64_t all = 0, ns;
		uint32_t gone = 0;
		char line[640] = "";            /* (said as it is when no process took any time: empty, not whatever was there) */
		int at = 0;

		delay_for_interval(cputop_seconds * 1000, NSEC_PER_MSEC);
		cputop_now_count = 0;
		cputop_new = 0;
		proc_iterate(PROC_ALLPROCLIST, cputop_one, NULL, NULL, NULL);
		for (uint32_t i = 0; i < cputop_was_count; i++) {
			uint32_t j;

			for (j = 0; j < cputop_now_count && cputop_now[j].pid != cputop_was[i].pid; j++) {
			}
			gone += j == cputop_now_count;
		}
		for (uint32_t i = 0; i < cputop_now_count; i++) {
			all += cputop_now[i].took;
		}
		/* the CPUTOP_SHOWN that took most, by selection: a few hundred processes */
		for (uint32_t shown = 0; shown < CPUTOP_SHOWN && shown < cputop_now_count; shown++) {
			uint32_t best = shown;

			for (uint32_t i = shown + 1; i < cputop_now_count; i++) {
				if (cputop_now[i].took > cputop_now[best].took) {
					best = i;
				}
			}
			if (best != shown) {
				struct cputop_entry t = cputop_now[shown];

				cputop_now[shown] = cputop_now[best];
				cputop_now[best] = t;
			}
			if (cputop_now[shown].took == 0) {
				break;
			}
			absolutetime_to_nanoseconds(cputop_now[shown].took, &ns);
			at += snprintf(line + at, sizeof(line) - (size_t)at, " %s[%d] %llu", cputop_now[shown].name,
			    cputop_now[shown].pid, ns / NSEC_PER_MSEC);
			if (at >= (int)sizeof(line) - 1) {
				break;
			}
		}
		absolutetime_to_nanoseconds(all, &ns);
		hakios_tl("cputop: %u s: %llu ms of CPU in %u processes (%u new, %u gone); most, ms:%.110s\n", cputop_seconds,
		    ns / NSEC_PER_MSEC, cputop_now_count, cputop_new, gone, line);
		if (spin_on) {
			spin_round();
		}
		if (cputop_was_count != 0) {
			searchd_look(mach_absolute_time() - looked);
		}
		looked = mach_absolute_time();
		bcopy(cputop_now, cputop_was, sizeof(cputop_now[0]) * cputop_now_count);
		cputop_was_count = cputop_now_count;
		{
			/* (popsicle, 2026-11-25, r4-perf) and kernel_task's own: which of its threads, by name */
			char threads[150];

			hakios_kernel_threads_top(threads, sizeof(threads), 5);
			hakios_tl("cputop: kernel_task's threads, ms:%s\n", threads);
		}
		{
			uint64_t now = mach_absolute_time();

			cputop_cpus(now - then);
			then = mach_absolute_time();
		}
		if (prof_name[0] != 0) {
			prof_round();         /* (12-10 prof1) */
		}
	}
}

extern void hakios_autotouch_start(void);      /* (12-10 prof2, board/input.c) */
void hakios_cputop_start(void);
void
hakios_cputop_start(void)
{
	thread_t thread;

	hakios_autotouch_start();

	{
		uint32_t selftest = 0;          /* (onyx, 12-16) selftest=2, for a system that freezes: every 10 s */

		if (PE_parse_boot_argn("selftest", &selftest, sizeof(selftest)) && selftest >= 2) {
			cputop_seconds = 10;
			spin_on = true;
		}
	}
	(void)PE_parse_boot_argn("cputop", &cputop_seconds, sizeof(cputop_seconds));
	(void)PE_parse_boot_argn("prof", prof_name, sizeof(prof_name));      /* (12-10 prof1) */
	(void)PE_parse_boot_argn("prof_us", &prof_us, sizeof(prof_us));
	if (cputop_seconds == 0) {
		return;
	}
	/* at most an hour: in milliseconds (the wait's unit) more than 49 days would not fit in 32 bits */
	cputop_seconds = cputop_seconds > CPUTOP_MAX_SECONDS ? CPUTOP_MAX_SECONDS : cputop_seconds;
	if (kernel_thread_start(cputop_thread, NULL, &thread) == KERN_SUCCESS) {
		thread_deallocate(thread);
	}
}
