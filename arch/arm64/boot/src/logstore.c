/* Part of the loader (included by loader.c, not compiled alone): the log kept across runs: a raw write to a partition (phone only). */
/* ------------------------------------------------------------------------ */
/* Log persistence: raw write to a GPT partition (phone only)               */

static efi_block_io *
find_log_partition(void)
{
	static const efi_guid part_guid = EFI_PARTITION_INFO_GUID;
	static const efi_guid blk_guid = EFI_BLOCK_IO_GUID;
	static const char16 want[] = LOG_PARTITION;
	efi_handle *handles;
	uint64_t count;

	if (EFI_ERROR(BS->locate_handle_buffer(ByProtocol, &part_guid, NULL, &count, &handles))) {
		return NULL;
	}
	for (uint64_t i = 0; i < count; i++) {
		efi_partition_info *info;
		efi_block_io *bio;
		int match = 1;

		if (EFI_ERROR(BS->handle_protocol(handles[i], &part_guid, (void **)&info)) || info->type != 2) {
			continue;
		}
		for (unsigned k = 0; k < sizeof(want) / sizeof(want[0]); k++) {
			if (info->name[k] != want[k]) {
				match = 0;
				break;
			}
		}
		if (match && !EFI_ERROR(BS->handle_protocol(handles[i], &blk_guid, (void **)&bio))) {
			BS->free_pool(handles);
			return bio;
		}
	}
	BS->free_pool(handles);
	return NULL;
}

/*
 * The "staged" buffer holds the loader log followed by the kernel log of the
 * last run. It is what gets written to the log partition and what the host
 * fetches over USB (fastboot get_staged).
 */
static char out_buf[2 * 1024 * 1024];
/* the storage's reads for the kernel land here (block_poll); also where the log is read back */
#define BLOCK_BUFFER_SIZE  (4u << 20)
static uint8_t block_buffer[BLOCK_BUFFER_SIZE] __attribute__((aligned(0x2000)));
static const char *staged_data = out_buf;   /* what "upload" sends: normally the log in out_buf */
static uint64_t staged_len;
/*
 * Where the last run's kernel log is in out_buf, from its separator to its end marker. It stays after the
 * loader's own log until the next run begins: a log composed again ("oem log", a write of the partition)
 * used to be the loader's alone, and a host that asked for the log just after the kernel came back got
 * that and not what the kernel said.
 */
static uint64_t kernel_part_at, kernel_part_len;

/* what compose_logs() leaves for the loader's log beside the kernel's: all of log_buf, the two lines around, a block */
#define KERNEL_PART_ROOM        (sizeof(log_buf) + 2 * 32 + 512)

static void
compose_logs(const char *klog, uint64_t klog_len)
{
	static const char sep[] = "\n== KERNEL LOG ==\n", end[] = "\n== END OF LOG ==\n";
	uint64_t n = log_len;

	staged_data = out_buf;
	if (klog == NULL && kernel_part_len != 0 && n + kernel_part_len <= sizeof(out_buf)) {
		memmove(out_buf + n, out_buf + kernel_part_at, kernel_part_len);     /* (the loader's log may have grown) */
		kernel_part_at = n;
		memcpy(out_buf, log_buf, log_len);
		n += kernel_part_len;
		memset(out_buf + n, 0, sizeof(out_buf) - n);
		staged_len = n;
		return;
	}
	memset(out_buf, 0, sizeof(out_buf));
	memcpy(out_buf, log_buf, log_len);
	kernel_part_len = 0;
	if (klog != NULL) {
		/*
		 * (room left for the loader's log to grow to its whole size, and the two lines around the kernel's: else a later
		 * compose_logs(NULL) would find no room for the kernel's part and leave it out for good)
		 */
		if (klog_len > sizeof(out_buf) - n - (KERNEL_PART_ROOM)) {
			klog_len = sizeof(out_buf) - n - (KERNEL_PART_ROOM);
		}
		kernel_part_at = n;
		memcpy(out_buf + n, sep, sizeof(sep) - 1);
		n += sizeof(sep) - 1;
		memcpy(out_buf + n, klog, klog_len);
		n += klog_len;
		memcpy(out_buf + n, end, sizeof(end) - 1);
		n += sizeof(end) - 1;
		kernel_part_len = n - kernel_part_at;
	}
	staged_len = n;
}

static int hc_list_is_uefis(void);
static int hc_log_skips;                /* logs not written this run (said twice at most) */
static void hc_print_state(const char *when);
static void hc_take_back(const char *when);

/*
 * (ios-hyper 12-13) Where a phone has no log partition (popsicle), the boot menu keeps the log in its own partition instead
 * (slot.c menu_keep_log): set when iOS is chosen in the menu, called with the composed log -- the loader's, then the
 * kernel's when it came back or hung -- so a run that ended in a crash leaves its reason where HyperOS can read it.
 */
static void (*log_keep_hook)(const char *text, uint64_t len);

static void wdt_pet(void);

/* the lines of a log for each subsystem, on the screen: each gets its own cap so no driver drowns another */
#define SUMMARY_LINES 32
static uint64_t summary_width = 190;
static void report_enlarge(void);       /* menu_screen.c */
static int
line_has(const char *s, uint64_t n, const char *word)
{
	uint64_t w = 0;

	while (word[w] != 0) {
		w++;
	}
	for (uint64_t i = 0; i + w <= n; i++) {
		uint64_t k = 0;

		while (k < w && s[i + k] == word[k]) {
			k++;
		}
		if (k == w) {
			return 1;
		}
	}
	return 0;
}

static void
log_summary(const char *log, uint64_t len, const char *const *words, unsigned word_count, uint64_t lines)
{
	uint64_t start[SUMMARY_LINES], end[SUMMARY_LINES], count = 0;

	if (lines > SUMMARY_LINES) {
		lines = SUMMARY_LINES;
	}
	for (uint64_t i = 0; i < len;) {
		uint64_t j = i;

		while (j < len && log[j] != '\n') {
			j++;
		}
		for (unsigned k = 0; k < word_count; k++) {
			if (line_has(log + i, j - i, words[k])) {
				start[count % lines] = i;
				end[count % lines] = j;
				count++;
				break;
			}
		}
		i = j + 1;
	}
	if (count == 0) {
		print("  (none)\n");
		return;
	}
	for (uint64_t n = count > lines ? count - lines : 0; n < count; n++) {
		uint64_t a = start[n % lines], b = end[n % lines];

		for (uint64_t i = a; i < b && i < a + summary_width; i++) {
			put_char(log[i]);
		}
		put_char('\n');
	}
}

static void
write_logs(const char *klog, uint64_t klog_len)
{
	efi_block_io *bio = find_log_partition();


	compose_logs(klog, klog_len);
	if (bio == NULL) {
		if (log_keep_hook != NULL) {
			log_keep_hook(out_buf, staged_len);
		}
		/* No log partition (QEMU): echo the returned kernel log on the console instead. */
		if (klog != NULL) {
			/*
			 * (onyx, 12-14) the whole log at the screen's pace is minutes with nothing to read at the end: the
			 * lines of the GPU, the Metal plug-in, the window server and touch instead, the newest last, to be
			 * photographed
			 */
			uint64_t len = klog_len < sizeof(out_buf) ? klog_len : sizeof(out_buf);
			static const char *const gpu[] = { "HakiosGPU", "dgpu", "gpu8", "gen8", "adreno", "Adreno", "GMU", "hang" };
			static const char *const touch[] = { "novatek:" };
			static const char *const disp[] = { "MiniIOMobileFramebuffer:", "dd: ", "not direct #" };
			static const char *const ufs[] = { "ufs: native:", "ramfs-flash:", "takes writes" };
			static const char *const wifi[] = { "wifi:", "wlfw", "ath12k", "lx: " };
			static const char *const bt[] = { "bt-uart:", "bt:", "hakios-bt:" };
			static const char *const cam[] = { "onyx cam:", "camera:", "cam:", "sensor:" };
			static const char *const audio[] = { "aw882xx:", "cs35l43:", "adsp: spk:", "THE AUDIO DSP", "sound:" };
			static const char *const audio_end[] = { "audio-report:" };
			static const char *const ssc[] = { "ssc:" };
			static const char *const modem[] = { "mpss:", "ipa:", "ipa55:", "cell:", "rmtfs", "tftp:" };
			static const char *const died[] = { "LAST WORDS", "crash reason", "GIVEN UP", "memshare:", "THE BUFFER", "rmtfs:",
				"NOT HERE", "the partition", "WATCHDOG", "registered;" };
			static const char *const haptic[] = { "haptic:", "HakiosHaptics:" };
			static const char *const misc[] = { "backlight:", "vbat:" };
			static const char *const errs[] = { "panic", "fault", "crashlog" };

			/*
			 * (onyx, 12-16) a freeze test (selftest=2): what spins and nothing else, on a screen of its own, twice as big --
			 * a photo of the whole report was too small to read. 72 rows of 80 at that size.
			 */
			static const char *const spin[] = { "spin: " };
			static const char *const spins[] = { "spin+" };

			if (len != 0 && line_has(klog, len, spin[0])) {
				static const char *const hung[] = { "RECOVERY", "hang blame", "PREEMPTION FAULTED", "ring is full", "gpu: no answer" };
				static const char *const save[] = { "ramfs-flash: commit", "no answer from the loader" };
				static const char *const hand[] = { "LET GO", "HELD:", "FIRMWARE HAD STOPPED", "a frame's read", "touch work: ", "configuration bus vote" };
				static const char *const shaders[] = { "shaders: " };          /* (HakiosMetalCA.m, every 5 s) */
				static const char *const bad[] = { "panic", "deadlock", "IS STUCK in" };

				if (ST->con_out != NULL && ST->con_out->clear_screen != NULL) {
					ST->con_out->clear_screen(ST->con_out);
				}
				console_attribute(EFI_TEXT_ATTRIBUTE(EFI_TEXT_LIGHTGRAY, EFI_TEXT_BLACK));
				summary_width = 78;
				print("== FREEZE REPORT: photograph this ==\n-- time, who used the CPU (ms) --\n");
				log_summary(klog, len, spin, 1, 17);
				print("-- the threads that spin --\n");
				log_summary(klog, len, spins, 1, 24);
				print("-- the screen's shaders --\n");
				log_summary(klog, len, shaders, 1, 4);
				print("-- gpu hangs --\n");
				log_summary(klog, len, hung, sizeof(hung) / sizeof(hung[0]), 3);
				print("-- saves --\n");
				log_summary(klog, len, save, sizeof(save) / sizeof(save[0]), 3);
				print("-- touch --\n");
				log_summary(klog, len, hand, sizeof(hand) / sizeof(hand[0]), 3);
				print("-- panics --\n");
				log_summary(klog, len, bad, sizeof(bad) / sizeof(bad[0]), 3);
				print("== END == (restarts in 3 minutes)\n");
				summary_width = 190;
				report_enlarge();
				for (unsigned i = 0; i < 1800; i++) {
					wdt_pet();
					BS->stall(100000);
				}
				return;
			}
			/* (iOS's last picture off the screen: white behind the lines made them unreadable in a photo) */
			if (ST->con_out != NULL && ST->con_out->clear_screen != NULL) {
				ST->con_out->clear_screen(ST->con_out);
			}
			print("\n== ONYX DRIVER REPORT (%d bytes) ==\n", len);
			print("-- GPU --\n");
			log_summary(klog, len, gpu, sizeof(gpu) / sizeof(gpu[0]), 4);
			static const char *const fps[] = { "screen: " };
			static const char *const pace[] = { "gov: ", "thermal: hottest", "thermal: the guard is" };
			print("-- SPEED --\n");
			log_summary(klog, len, fps, 1, 6);
			log_summary(klog, len, pace, sizeof(pace) / sizeof(pace[0]), 4);
			print("-- TOUCH --\n");
			log_summary(klog, len, touch, sizeof(touch) / sizeof(touch[0]), 4);
			print("-- DISPLAY --\n");
			log_summary(klog, len, disp, sizeof(disp) / sizeof(disp[0]), 4);
			print("-- UFS / FLASH --\n");
			log_summary(klog, len, ufs, sizeof(ufs) / sizeof(ufs[0]), 4);
			print("-- WI-FI --\n");
			log_summary(klog, len, wifi, sizeof(wifi) / sizeof(wifi[0]), 5);
			print("-- BLUETOOTH --\n");
			log_summary(klog, len, bt, sizeof(bt) / sizeof(bt[0]), 4);
			print("-- CAMERA --\n");
			log_summary(klog, len, cam, sizeof(cam) / sizeof(cam[0]), 4);
			print("-- SPEAKER / ADSP --\n");
			/* (the kernel's own account, said as the run ends; then the last of what was said on the way) */
			log_summary(klog, len, audio_end, 1, SUMMARY_LINES);
			log_summary(klog, len, audio, sizeof(audio) / sizeof(audio[0]), 3);
			print("-- SENSORS (SSC) --\n");
			log_summary(klog, len, ssc, sizeof(ssc) / sizeof(ssc[0]), 3);
			print("-- MODEM / IPA --\n");
			log_summary(klog, len, modem, sizeof(modem) / sizeof(modem[0]), 4);
			static const char *const data[] = { "cell:", "INIT_DRIVER", "THE DATA PATH", "no data path", "wds:", "IMS REGISTRATION",
				"IMS IS", "mpss: ims:", "mpss: voice:" };
			print("-- MOBILE DATA / CALLS --\n");
			log_summary(klog, len, data, sizeof(data) / sizeof(data[0]), 6);
			print("-- MODEM: WHY IT STOPPED, ITS FILES, ITS MEMORY --\n");
			log_summary(klog, len, died, sizeof(died) / sizeof(died[0]), 4);
			static const char *const busy[] = { "cputop: " };
			static const char *const stuck[] = { "freeze: ", "freeze-k: ", "stacks: killed", "deadlock" };
			print("-- FREEZE: WHO USES THE CPU, WHERE IOS WAITS --\n");
			static const char *const gpu_hung[] = { "RECOVERY", "hang blame", "given up", "PREEMPTION FAULTED", "ring is full", "THE SMMU REFUSED", "gpu: no answer",
				"gpu:   BR:", "gpu:   BV:" };
			static const char *const saves[] = { "ramfs-flash: commit", "no answer from the loader", "read failed", "proof FAILED",
				"list not put in", "TrustZone lock was not" };
			static const char *const finger[] = { "LET GO", "HELD:", "FIRMWARE HAD STOPPED" };
			print("gpu hangs:\n");
			log_summary(klog, len, gpu_hung, sizeof(gpu_hung) / sizeof(gpu_hung[0]), 8);
			print("saves to flash:\n");
			log_summary(klog, len, saves, sizeof(saves) / sizeof(saves[0]), 5);
			print("touch:\n");
			static const char *const touch_work[] = { "touch work: " };
			log_summary(klog, len, finger, sizeof(finger) / sizeof(finger[0]), 3);
			log_summary(klog, len, touch_work, 1, 2);
			print("cpu, and where iOS waits:\n");
			log_summary(klog, len, busy, 1, 6);
			log_summary(klog, len, stuck, sizeof(stuck) / sizeof(stuck[0]), 8);
			static const char *const mics[] = { "mic-report:" };
			print("-- MICROPHONE / CALL SOUND --\n");
			log_summary(klog, len, mics, 1, SUMMARY_LINES);
			static const char *const charging[] = { "onyx-charge:" };
			print("-- CHARGING --\n");
			log_summary(klog, len, charging, 1, 6);
			print("-- VIBRATION --\n");
			log_summary(klog, len, haptic, sizeof(haptic) / sizeof(haptic[0]), 5);
			print("-- BACKLIGHT / VBAT --\n");
			log_summary(klog, len, misc, sizeof(misc) / sizeof(misc[0]), 2);
			print("-- PANICS / FAULTS --\n");
			log_summary(klog, len, errs, sizeof(errs) / sizeof(errs[0]), 4);
			print("== END == (the phone restarts in 3 minutes)\n");
			for (unsigned i = 0; i < 1800; i++) {   /* (one-shot boots reset right after this: time to read it) */
				wdt_pet();
				BS->stall(100000);
			}
		}
		return;
	}
	uint64_t bs = bio->media->block_size, len;
	efi_status ws, fs = 0, rs = 0;
	int same = 0;

	/*
	 * Nothing past the partition's end: the log is written from its first block, and a logdump smaller than the
	 * log (or a medium that says its blocks are of no size) is not written at all rather than written beyond.
	 */
	if (bs == 0 || bio->media->last_block >= ~0ULL / bs ||
	    (len = (staged_len + 1 + bs - 1) / bs * bs) > (bio->media->last_block + 1) * bs) {
		print("log: NOT WRITTEN to logdump: %d bytes, the partition has %d blocks of %d\n", staged_len + 1,
		    bio->media->last_block + 1, bs);
		compose_logs(klog, klog_len);
		return;
	}
	/* only through UEFI's own transfer list (see hc_take_back) */
	if (!hc_list_is_uefis()) {
		if (hc_log_skips++ < 2) {
			hc_print_state("log not written");
			print("log: NOT WRITTEN to logdump: UEFI's transfer list is not the one in the controller\n");
		}
		compose_logs(klog, klog_len);
		return;
	}
	ws = bio->write_blocks(bio, bio->media->media_id, 0, len, out_buf);

	if (!EFI_ERROR(ws)) {
		/*
		 * (out of the device's own cache first, and its answer taken: a flush that failed and a read
		 * back from that cache would have said "the same" of blocks that are not on the flash)
		 */
		fs = bio->flush_blocks(bio);
	}
	if (!EFI_ERROR(ws) && !EFI_ERROR(fs)) {
		/*
		 * And read back: that the log is in the partition is what a run of the kernel's own UFS
		 * driver must leave possible (the controller is shared with this one). The line goes into
		 * the copy the host fetches over USB, not into the partition, which already has the rest.
		 */
		if (len <= sizeof(block_buffer)) {
			rs = bio->read_blocks(bio, bio->media->media_id, 0, len, block_buffer);
			same = !EFI_ERROR(rs) && memcmp(block_buffer, out_buf, len) == 0;
		}
	}
	print("log: %d bytes written to logdump (%x), flushed (%x), read back %s (%x)\n", len, ws, fs,
	    EFI_ERROR(ws) ? "not tried" : EFI_ERROR(fs) ? "not tried: the flush FAILED" : same ? "the same" : "DIFFERENT", rs);
	compose_logs(klog, klog_len);
}

static void
flush_log(void)
{
	write_logs(NULL, 0);
}
