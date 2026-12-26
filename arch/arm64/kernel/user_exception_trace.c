/*
 * Bring-up aid: with boot-arg systrace set, describe every fatal-looking
 * exception a user thread takes, before it is delivered. There is no crash
 * reporter in this system, so this is the only place a crash is recorded.
 *
 * Besides the registers it prints the shared cache slide (most crashes are
 * inside system libraries: subtract the slide and look the address up in
 * the cache with "ipsw dyld a2s"), any text a register points at (the
 * library crash helpers leave their message in one) and the return
 * addresses found by walking the frame pointers.
 */

#include <arm/thread.h>
#include <kern/clock.h>
#include <kern/debug.h>
#include <kern/locks.h>
#include <kern/misc_protos.h>
#include <kern/startup.h>
#include <kern/task.h>
#include <kern/thread.h>
#include <mach/exception_types.h>
#include <mach/machine/thread_status.h>
#include <string.h>
#include <vm/vm_map.h>
#include <vm/vm_map_xnu.h>          /* xnu-12377 split the kernel-internal VM API into *_xnu.h */
#include <vm/vm_shared_region.h>
#include <vm/vm_shared_region_xnu.h>

extern char *proc_name_address(struct proc *p);

void user_exception_trace(exception_type_t exception, mach_exception_data_t code, mach_msg_type_number_t count, thread_t thread);

static TUNABLE(uint32_t, user_exception_trace_enabled, "systrace", 0);

static bool
plausible_user_address(uint64_t address)
{
	return address >= 0x100000000ULL && address < MACH_VM_MAX_ADDRESS;
}

/*
 * Any program can take exceptions as fast as it likes (a handler that returns from SIGSEGV or SIGTRAP) or call
 * abort() with SIGABRT ignored, in a loop, and each report is lines on a console that may be a serial port: so many
 * reports in ten seconds and no more. The first one of the next ten seconds says how many were left out.
 */
#define USER_TRACE_BURST        10
#define USER_TRACE_WINDOW_NS    (10 * NSEC_PER_SEC)

static LCK_GRP_DECLARE(user_trace_group, "user_exception_trace");
static LCK_SPIN_DECLARE(user_trace_lock, &user_trace_group);

static bool
user_trace_allowed(void)
{
	static uint64_t window_start;
	static uint32_t taken, left_out;
	uint64_t now = mach_absolute_time(), elapsed_ns;
	uint32_t told = 0;
	bool allowed;

	lck_spin_lock(&user_trace_lock);
	absolutetime_to_nanoseconds(now - window_start, &elapsed_ns);
	if (window_start == 0 || elapsed_ns >= USER_TRACE_WINDOW_NS) {
		window_start = now;
		taken = 0;
		told = left_out;
		left_out = 0;
	}
	allowed = taken < USER_TRACE_BURST;
	if (allowed) {
		taken++;
	} else {
		left_out++;
	}
	lck_spin_unlock(&user_trace_lock);
	if (told != 0) {
		printf("usertrap: %u more exceptions and aborts were not described (at most %u in %llu seconds)\n", told,
		    USER_TRACE_BURST, (unsigned long long)(USER_TRACE_WINDOW_NS / NSEC_PER_SEC));
	}
	return allowed;
}

void
user_exception_trace(exception_type_t exception, mach_exception_data_t code, mach_msg_type_number_t count, thread_t thread)
{
	static const unsigned message_registers[] = { 0, 1, 2, 3, 8, 16 };
	const arm_saved_state_t *state;
	vm_shared_region_t region;
	uint64_t frame[2], fp;
	uint32_t slide = 0;
	task_t task;
	struct proc *proc;

	if (!user_exception_trace_enabled || thread != current_thread()) {
		return;
	}
	if (exception != EXC_BAD_ACCESS && exception != EXC_BAD_INSTRUCTION && exception != EXC_ARITHMETIC &&
	    exception != EXC_BREAKPOINT) {
		return;
	}
	task = get_threadtask(thread);
	state = get_user_regs(thread);
	if (task == kernel_task || state == NULL || !is_saved_state64(state) || !user_trace_allowed()) {
		return;
	}
	region = vm_shared_region_get(task);
	if (region != NULL) {
		slide = region->sr_slide;
		vm_shared_region_deallocate(region);
	}
	proc = get_bsdtask_info(task);

	printf("usertrap: %s[%d] exception %d code 0x%llx 0x%llx: pc 0x%llx lr 0x%llx sp 0x%llx, shared cache slide 0x%x\n",
	    proc ? proc_name_address(proc) : "?", proc ? proc_pid(proc) : -1, exception,
	    count > 0 ? (unsigned long long)code[0] : 0, count > 1 ? (unsigned long long)code[1] : 0,
	    (unsigned long long)get_saved_state_pc(state), (unsigned long long)get_saved_state_lr(state),
	    (unsigned long long)get_saved_state_sp(state), slide);

	for (unsigned i = 0; i < sizeof(message_registers) / sizeof(message_registers[0]); i++) {
		uint64_t value = (uint64_t)get_saved_state_reg(state, message_registers[i]);
		char text[128];
		vm_size_t length = 0;
		bool printable = true;

		if (!plausible_user_address(value)) {
			continue;
		}
		bzero(text, sizeof(text));
		(void)copyinstr((user_addr_t)value, text, sizeof(text) - 1, &length);
		for (unsigned c = 0; c < 6; c++) {
			printable = printable && text[c] >= 0x20 && text[c] < 0x7f;
		}
		/*
		 * ... and of the rest only what comes before the first character that is not: a newline or an escape
		 * sequence of the program's would be the console's (a line of its own that looks like the kernel's)
		 */
		for (unsigned c = 6; c < sizeof(text); c++) {
			if (text[c] < 0x20 || text[c] >= 0x7f) {
				text[c] = 0;
				break;
			}
		}
		if (printable) {
			printf("usertrap:   x%u -> \"%s\"\n", message_registers[i], text);
		}
	}

	fp = (uint64_t)get_saved_state_fp(state);
	for (int depth = 0; depth < 10 && plausible_user_address(fp) && (fp & 7) == 0; depth++) {
		if (copyin((user_addr_t)fp, frame, sizeof(frame)) != 0) {
			break;
		}
		printf("usertrap:   called from 0x%llx\n", (unsigned long long)frame[1]);
		if (frame[0] <= fp) {
			break;
		}
		fp = frame[0];
	}
}

/*
 * A program calls abort(): say which, and from where. The reason is usually an exception nobody
 * caught, or an assertion; the text of it goes to the program's standard error (boot-arg applog=1
 * puts that on the console), the stack is here.
 */
void user_abort_trace(void);

void
user_abort_trace(void)
{
	thread_t thread = current_thread();
	task_t task = get_threadtask(thread);
	const arm_saved_state_t *state = get_user_regs(thread);
	struct proc *proc = get_bsdtask_info(task);
	vm_shared_region_t region;
	uint64_t frame[2], fp;
	uint32_t slide = 0;

	if (task == kernel_task || state == NULL || !is_saved_state64(state) || !user_trace_allowed()) {
		return;
	}
	region = vm_shared_region_get(task);
	if (region != NULL) {
		slide = region->sr_slide;
		vm_shared_region_deallocate(region);
	}
	printf("userabort: %s[%d] aborts, shared cache slide 0x%x; called from:", proc ? proc_name_address(proc) : "?",
	    proc ? proc_pid(proc) : -1, slide);
	fp = (uint64_t)get_saved_state_fp(state);
	for (int depth = 0; depth < 24 && plausible_user_address(fp) && (fp & 7) == 0; depth++) {
		if (copyin((user_addr_t)fp, frame, sizeof(frame)) != 0) {
			break;
		}
		printf(" 0x%llx", (unsigned long long)frame[1]);
		if (frame[0] <= fp) {
			break;
		}
		fp = frame[0];
	}
	printf("\n");
}

/*
 * Boot-args ustacks=NAME ustacks_at=SECONDS [ustacks_ms=MILLISECONDS]: that long after boot
 * (and then periodically) print where every thread of every process called NAME is -- pc, lr
 * and the return addresses up the stack. Shows what a daemon that "does nothing" waits for.
 * ustacks_now(NAME) does it at once: under QEMU, "qemu/touch.py stacks NAME" on the host.
 * The addresses are symbolized on the host (qemu/symstack.py).
 * The name "top" asks for something else: who has had the processor (see ustacks_top()).
 */
#include <kern/recount.h>
#include <kern/thread_call.h>
#include <kern/clock.h>
#include <kern/queue.h>
#include <pexpert/pexpert.h>

extern queue_head_t tasks;
extern lck_mtx_t tasks_threads_lock;

#define USTACKS_MAX_THREADS 96
#define USTACKS_MAX_FRAMES  14

static char ustacks_name[32];
static uint32_t ustacks_every;
static uint32_t ustacks_threads = USTACKS_MAX_THREADS;  /* boot-arg ustacks_threads=N: only the first N (1: the main thread) */
/*
 * Boot-arg ustacks_tname=TEXT: only the threads whose name has TEXT in it (ustacks_tname=coreanimation:
 * the window server's render-server and its other threads), each line with the thread's name and, in
 * the first, the time in microseconds of mach_absolute_time (as the "tl:" lines of tools/latency.py);
 * the lines are few enough then to go to the loader's log as well, where all of a long run is kept.
 * ustacks_tname=* takes every thread, named or not, and sends them to the loader's log too.
 */
static char ustacks_tname[32];
static uint32_t ustacks_count;          /* boot-arg ustacks_count=N: so many times, then no more (0: for ever) */
static thread_call_t ustacks_call;

extern void bsd_getthreadname(void *uth, char *buffer);
extern void loader_log_line(const char *line);

/*
 * (onyx, 12-16) boot-arg selftest=2, for a system that freezes: every 10 s where the main threads of the window server's
 * side, SpringBoard and the audio server are, a line each, short enough for a photo of the loader's report: "freeze: NAME
 * runs|waits ADDRESS ...", the shared cache's addresses as they are in its files (the slide taken off).
 */
static bool ustacks_freeze;

static bool
ustacks_freeze_name(const char *name)
{
	return ustacks_freeze && (strcmp(name, "SpringBoard") == 0 || strcmp(name, "backboardd") == 0 ||
	       strcmp(name, "audiomxd") == 0);
}

static void
ustacks_say(const char *line)
{
	printf("%s", line);
	if (ustacks_tname[0] != 0) {
		loader_log_line(line);
	}
}

/*
 * Where the task's first thread waits in the kernel, said before anything of the program's own memory is read (a page of it
 * that has to come from a storage that does not answer would stop this thread too): "freeze-k: NAME ADDRESS ...", as in the
 * kernel's file (the slide taken off). Looked at while it may wake: only words inside its own kernel stack are read.
 */
static void
ustacks_freeze_kernel(task_t task, struct proc *proc)
{
	char line[260];
	uint64_t pc[9];
	unsigned n = 0;
	int state = 0, at;
	thread_t thread;

	task_lock(task);
	if (!queue_empty(&task->threads)) {
		thread = (thread_t)queue_first(&task->threads);
		spl_t s = splsched();

		thread_lock(thread);
		state = thread->state;
		if (!(state & TH_RUN) && thread->kernel_stack != 0 && thread->machine.kstackptr != NULL) {
			vm_offset_t low = thread->kernel_stack, high = low + kernel_stack_size;
			const struct arm_kernel_saved_state *ss = &((thread_kernel_state_t)thread->machine.kstackptr)->machine.ss;
			vm_offset_t fp = (vm_offset_t)ss->fp;

			pc[n++] = VM_KERNEL_STRIP_PTR(ss->lr);
			while (n < sizeof(pc) / sizeof(pc[0]) && (fp & 7) == 0 && fp >= low && fp + 16 <= high) {
				const uint64_t *frame = (const uint64_t *)fp;

				pc[n++] = VM_KERNEL_STRIP_PTR(frame[1]);
				if (frame[0] <= fp) {
					break;
				}
				fp = (vm_offset_t)frame[0];
			}
		}
		thread_unlock(thread);
		splx(s);
	}
	task_unlock(task);
	at = snprintf(line, sizeof(line), "freeze-k: %s %s", proc_name_address(proc), (state & TH_RUN) ? "runs" :
	    n == 0 ? "waits (no stack)" : "waits");
	for (unsigned i = 0; i < n && at < (int)sizeof(line) - 24; i++) {
		at += snprintf(line + at, sizeof(line) - at, " %llx", VM_KERNEL_UNSLIDE(pc[i]) & 0xffffffffffull);
	}
	snprintf(line + at, sizeof(line) - at, "\n");
	loader_log_line(line);
}

static void
ustacks_task(task_t task, struct proc *proc)
{
	static struct {
		uint64_t tid, pc, lr, fp;
		int state;
		char name[64];          /* (bsd_getthreadname() copies MAXTHREADNAMESIZE, 64) */
	} snap[USTACKS_MAX_THREADS];
	char line[512];
	int at;
	vm_shared_region_t region;
	vm_map_t map;
	vm_map_switch_context_t old_map;  /* xnu-12377: switch returns an opaque context */
	thread_t thread;
	uint32_t slide = 0;
	unsigned count = 0;

	task_lock(task);
	queue_iterate(&task->threads, thread, thread_t, task_threads) {
		const arm_saved_state_t *state = get_user_regs(thread);

		if (count == USTACKS_MAX_THREADS || count >= ustacks_threads || state == NULL || !is_saved_state64(state)) {
			continue;
		}
		snap[count].name[0] = 0;
		if (get_bsdthread_info(thread) != NULL) {
			bsd_getthreadname(get_bsdthread_info(thread), snap[count].name);
			snap[count].name[63] = 0;
		}
		if (ustacks_tname[0] != 0 && strcmp(ustacks_tname, "*") != 0 &&
		    strnstr(snap[count].name, ustacks_tname, sizeof(snap[count].name)) == NULL) {
			continue;
		}
		snap[count].tid = thread_tid(thread);
		snap[count].state = thread->state;
		snap[count].pc = get_saved_state_pc(state);
		snap[count].lr = get_saved_state_lr(state);
		snap[count].fp = get_saved_state_fp(state);
		count++;
	}
	map = task->map;
	if (map != VM_MAP_NULL) {
		vm_map_reference(map);
	}
	task_unlock(task);
	if (map == VM_MAP_NULL) {
		return;
	}
	region = vm_shared_region_get(task);
	if (region != NULL) {
		slide = region->sr_slide;
		vm_shared_region_deallocate(region);
	}
	clock_sec_t secs;
	clock_usec_t usecs;

	uint64_t nanos;

	clock_get_system_microtime(&secs, &usecs);
	absolutetime_to_nanoseconds(mach_absolute_time(), &nanos);
	snprintf(line, sizeof(line), "ustacks: %s[%d] %u threads, shared cache slide 0x%x, uptime %lu.%03u, at %llu\n",
	    proc_name_address(proc), proc_pid(proc), count, slide, (unsigned long)secs, (unsigned)usecs / 1000, nanos / 1000);
	if (!ustacks_freeze) {
		ustacks_say(line);
	}

	if (ustacks_freeze) {
		uint64_t frame[2] = { 0, snap[0].pc }, fp = snap[0].fp;

		if (count != 0) {
			at = snprintf(line, sizeof(line), "freeze: %s %s", proc_name_address(proc), (snap[0].state & TH_RUN) ? "runs" : "waits");
			old_map = vm_map_switch_to(map);
			for (int depth = 0; depth < 13; depth++) {
				uint64_t a = depth == 1 ? snap[0].lr : frame[1];

				a &= 0x7fffffffffull;
				at += snprintf(line + at, sizeof(line) - at, " %llx", a >= 0x180000000ull + slide ? a - slide : a);
				if (depth == 0) {
					continue;
				}
				if (!plausible_user_address(fp) || (fp & 7) != 0 || copyin((user_addr_t)fp, frame, sizeof(frame)) != 0 ||
				    frame[0] <= fp) {
					break;
				}
				fp = frame[0];
			}
			vm_map_switch_back(old_map);
			snprintf(line + at, sizeof(line) - at, "\n");
			loader_log_line(line);
		}
		vm_map_deallocate(map);
		return;
	}
	old_map = vm_map_switch_to(map);
	for (unsigned i = 0; i < count; i++) {
		uint64_t frame[2], fp = snap[i].fp;

		/* (a thread that runs shows where it last came into the kernel, not where it is) */
		at = snprintf(line, sizeof(line), "ustacks:  thread 0x%llx%s%s%s%s: 0x%llx 0x%llx", (unsigned long long)snap[i].tid,
		    snap[i].name[0] ? " \"" : "", snap[i].name, snap[i].name[0] ? "\"" : "",
		    (snap[i].state & TH_RUN) ? " (running)" : "", (unsigned long long)snap[i].pc, (unsigned long long)snap[i].lr);
		for (int depth = 0; depth < USTACKS_MAX_FRAMES && plausible_user_address(fp) && (fp & 7) == 0; depth++) {
			if (copyin((user_addr_t)fp, frame, sizeof(frame)) != 0) {
				break;
			}
			if (at < (int)sizeof(line) - 24) {
				at += snprintf(line + at, sizeof(line) - at, " 0x%llx", (unsigned long long)frame[1]);
			}
			if (frame[0] <= fp) {
				break;
			}
			fp = frame[0];
		}
		snprintf(line + at, sizeof(line) - at, "\n");
		ustacks_say(line);
	}
	vm_map_switch_back(old_map);
	vm_map_deallocate(map);
}

/*
 * (onyx, 12-16) The thread of a task that has had the most processor time over `ms` milliseconds (board/cputop.c, selftest=2):
 * its id, name, and how much of that was in user space and in the kernel. Measured here and now, nothing kept between calls.
 */
#define BUSY_THREADS    512
bool hakios_busy_thread(task_t task, uint32_t ms, uint64_t *tid, char *name, size_t size, uint32_t *user_ms, uint32_t *kernel_ms);
bool
hakios_busy_thread(task_t task, uint32_t ms, uint64_t *tid, char *name, size_t size, uint32_t *user_ms, uint32_t *kernel_ms)
{
	static struct {
		uint64_t tid, user, kernel;
	} was[BUSY_THREADS];                    /* (one caller: cputop's thread) */
	uint64_t best = 0, best_user = 0, best_kernel = 0, ns;
	unsigned count = 0;
	thread_t thread;
	char full[64] = "";

	task_lock(task);
	queue_iterate(&task->threads, thread, thread_t, task_threads) {
		struct recount_times_mach t = recount_thread_times(thread);

		if (count == BUSY_THREADS) {
			break;
		}
		was[count].tid = thread_tid(thread);
		was[count].user = t.rtm_user;
		was[count++].kernel = t.rtm_system;
	}
	task_unlock(task);
	delay_for_interval(ms, NSEC_PER_MSEC);
	task_lock(task);
	queue_iterate(&task->threads, thread, thread_t, task_threads) {
		struct recount_times_mach t = recount_thread_times(thread);
		uint64_t id = thread_tid(thread), user, kernel;
		unsigned i;

		for (i = 0; i < count && was[i].tid != id; i++) {
		}
		if (i == count || (thread->state & TH_IDLE)) {
			continue;
		}
		user = t.rtm_user - was[i].user;
		kernel = t.rtm_system - was[i].kernel;
		if (user + kernel <= best) {
			continue;
		}
		best = user + kernel;
		best_user = user;
		best_kernel = kernel;
		*tid = id;
		full[0] = 0;
		if (task == kernel_task) {
			thread_get_thread_name(thread, full);
		} else if (get_bsdthread_info(thread) != NULL) {
			bsd_getthreadname(get_bsdthread_info(thread), full);
		}
		full[63] = 0;
	}
	task_unlock(task);
	if (best == 0) {
		return false;
	}
	strlcpy(name, full[0] != 0 ? full : "(no name)", size);
	absolutetime_to_nanoseconds(best_user, &ns);
	*user_ms = (uint32_t)(ns / NSEC_PER_MSEC);
	absolutetime_to_nanoseconds(best_kernel, &ns);
	*kernel_ms = (uint32_t)(ns / NSEC_PER_MSEC);
	return true;
}

/* Where that thread last came into the kernel from (a spinning one: its last timer interrupt), and its callers; how many. */
unsigned hakios_thread_frames(task_t task, uint64_t tid, uint64_t *out, unsigned max);
unsigned
hakios_thread_frames(task_t task, uint64_t tid, uint64_t *out, unsigned max)
{
	uint64_t fp = 0, frame[2];
	vm_map_switch_context_t old_map;
	unsigned n = 0;
	thread_t thread;
	vm_map_t map;

	task_lock(task);
	queue_iterate(&task->threads, thread, thread_t, task_threads) {
		const arm_saved_state_t *state;

		if (thread_tid(thread) != tid) {
			continue;
		}
		state = get_user_regs(thread);
		if (state != NULL && is_saved_state64(state) && max >= 2) {
			out[n++] = get_saved_state_pc(state) & 0x7fffffffffull;
			out[n++] = get_saved_state_lr(state) & 0x7fffffffffull;
			fp = get_saved_state_fp(state);
		}
		break;
	}
	map = task->map;
	if (map != VM_MAP_NULL) {
		vm_map_reference(map);
	}
	task_unlock(task);
	if (map == VM_MAP_NULL) {
		return n;
	}
	old_map = vm_map_switch_to(map);
	while (n != 0 && n < max && plausible_user_address(fp) && (fp & 7) == 0 &&
	    copyin((user_addr_t)fp, frame, sizeof(frame)) == 0) {
		out[n++] = frame[1] & 0x7fffffffffull;
		if (frame[0] <= fp) {
			break;
		}
		fp = frame[0];
	}
	vm_map_switch_back(old_map);
	vm_map_deallocate(map);
	return n;
}

/*
 * ustacks_now("top"): the processes that have had the processor since this was last asked (the
 * first time: since boot), each with its share of that time. A system that feels slow is either
 * busy -- this says with what -- or waiting for something, and the two look the same on the screen.
 */
#define USTACKS_TOP_TASKS 512
#define USTACKS_TOP_LINES 12

static void
ustacks_top(void)
{
	static struct {
		int pid;
		uint64_t total;                 /* user + system time so far, in Mach time units */
		uint64_t used;                  /* ... of it since the last time */
		char name[33];                  /* as long as a process name gets (2 * MAXCOMLEN + 1) */
	} now[USTACKS_TOP_TASKS];
	static struct {
		int pid;
		uint64_t total;
	} before[USTACKS_TOP_TASKS];
	static unsigned before_count;
	static uint64_t before_when;
	uint64_t when = mach_absolute_time(), elapsed = when - before_when, elapsed_ns, busy = 0;
	unsigned count = 0;
	task_t task;

	lck_mtx_lock(&tasks_threads_lock);
	queue_iterate(&tasks, task, task_t, tasks) {
		struct proc *proc = get_bsdtask_info(task);
		struct recount_times_mach times;

		if (count == USTACKS_TOP_TASKS || proc == NULL) {
			continue;
		}
		times = recount_task_times(task);
		now[count].pid = proc_pid(proc);
		now[count].total = times.rtm_user + times.rtm_system;
		strlcpy(now[count].name, proc_name_address(proc), sizeof(now[count].name));
		count++;
	}
	lck_mtx_unlock(&tasks_threads_lock);

	/* a process that was not there the last time has used all it has since */
	for (unsigned i = 0; i < count; i++) {
		uint64_t earlier = 0;

		for (unsigned j = 0; j < before_count; j++) {
			if (before[j].pid == now[i].pid) {
				earlier = before[j].total;
				break;
			}
		}
		now[i].used = now[i].total - MIN(earlier, now[i].total);
		busy += now[i].used;
	}
	absolutetime_to_nanoseconds(elapsed, &elapsed_ns);
	printf("top: in the last %llu ms the processor was busy %llu%% of the time\n", elapsed_ns / NSEC_PER_MSEC,
	    elapsed ? busy * 100 / elapsed : 0);
	for (unsigned i = 0; i < count; i++) {
		before[i].pid = now[i].pid;
		before[i].total = now[i].total;
	}
	before_count = count;
	before_when = when;
	for (unsigned line = 0; line < USTACKS_TOP_LINES && count != 0 && elapsed != 0; line++) {
		unsigned most = 0;

		for (unsigned i = 1; i < count; i++) {
			if (now[i].used > now[most].used) {
				most = i;
			}
		}
		if (now[most].used * 1000 / elapsed == 0) {
			break;
		}
		printf("top:  %3llu.%llu%%  %s[%d]\n", now[most].used * 100 / elapsed, now[most].used * 1000 / elapsed % 10,
		    now[most].name, now[most].pid);
		now[most].used = 0;
	}
}

static void
ustacks_fire(__unused thread_call_param_t p0, __unused thread_call_param_t p1)
{
	static task_t found[8];
	unsigned count = 0;
	task_t task;

	if (strcmp(ustacks_name, "top") == 0) {
		ustacks_top();
		goto again;
	}
	lck_mtx_lock(&tasks_threads_lock);
	queue_iterate(&tasks, task, task_t, tasks) {
		struct proc *proc = get_bsdtask_info(task);

		if (count < 8 && proc != NULL && (strncmp(proc_name_address(proc), ustacks_name, sizeof(ustacks_name)) == 0 ||
		    ustacks_freeze_name(proc_name_address(proc)))) {
			task_reference(task);
			found[count++] = task;
		}
	}
	lck_mtx_unlock(&tasks_threads_lock);
	if (count == 0) {
		printf("ustacks: no process called %s\n", ustacks_name);
	}
	for (unsigned i = 0; ustacks_freeze && i < count; i++) {
		struct proc *proc = get_bsdtask_info(found[i]);

		if (proc != NULL) {
			ustacks_freeze_kernel(found[i], proc);
		}
	}
	for (unsigned i = 0; i < count; i++) {
		struct proc *proc = get_bsdtask_info(found[i]);

		if (proc != NULL) {
			ustacks_task(found[i], proc);
		}
		task_deallocate(found[i]);
	}
again:
	if (ustacks_count != 0 && --ustacks_count == 0) {
		return;
	}
	if (ustacks_every != 0) {
		uint64_t deadline;

		clock_interval_to_deadline(ustacks_every, NSEC_PER_MSEC, &deadline);
		thread_call_enter_delayed(ustacks_call, deadline);
	}
}

/* The same at once, for whoever asks (a debugging key sequence, see bsd/dev/board/virtio_input.c). */
void ustacks_now(const char *name);

void
ustacks_now(const char *name)
{
	strlcpy(ustacks_name, name, sizeof(ustacks_name));
	if (ustacks_call == NULL) {
		ustacks_call = thread_call_allocate(ustacks_fire, NULL);
	}
	thread_call_enter(ustacks_call);
}

static void
ustacks_init(void)
{
	uint32_t at = 0, selftest = 0;
	uint64_t deadline;

	if (PE_parse_boot_argn("selftest", &selftest, sizeof(selftest)) && selftest >= 2) {
		ustacks_freeze = true;
		ustacks_threads = 1;
		ustacks_every = 10000;
		strlcpy(ustacks_name, "SpringBoard", sizeof(ustacks_name));
		ustacks_call = thread_call_allocate(ustacks_fire, NULL);
		clock_interval_to_deadline(45, NSEC_PER_SEC, &deadline);
		thread_call_enter_delayed(ustacks_call, deadline);
		return;
	}
	if (!PE_parse_boot_argn("ustacks", ustacks_name, sizeof(ustacks_name)) ||
	    !PE_parse_boot_argn("ustacks_at", &at, sizeof(at)) || at == 0) {
		return;
	}
	PE_parse_boot_argn("ustacks_ms", &ustacks_every, sizeof(ustacks_every));
	PE_parse_boot_argn("ustacks_threads", &ustacks_threads, sizeof(ustacks_threads));
	PE_parse_boot_argn("ustacks_tname", ustacks_tname, sizeof(ustacks_tname));
	PE_parse_boot_argn("ustacks_count", &ustacks_count, sizeof(ustacks_count));
	ustacks_call = thread_call_allocate(ustacks_fire, NULL);
	clock_interval_to_deadline(at, NSEC_PER_SEC, &deadline);
	thread_call_enter_delayed(ustacks_call, deadline);
}
STARTUP(EARLY_BOOT, STARTUP_RANK_LAST, ustacks_init);
