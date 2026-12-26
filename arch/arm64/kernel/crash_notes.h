/*
 * crash_notes.h: the last crash of an app the owner installed, and the window server's shader counts, as short lines for the
 * numbers on the screen (MiniIOMobileFramebuffer.cpp, boot-arg fb_numbers=1; onyx, 2026-12-17). A phone with no computer beside
 * it has no other way to say why an app ended. Name, signal, reason, addresses: nothing else of the app's.
 *
 * Plain string work on a struct, no kernel calls: tools/ios-hyper/tests/crash-notes-test.c runs it on the PC. The caller holds
 * the log's lock (loader_return.c); a reader without it may see a line half changed, never one without its end.
 */
#ifndef HAKIOS_CRASH_NOTES_H
#define HAKIOS_CRASH_NOTES_H

#define NOTE_COLUMNS    44
#define NOTE_LINES      37              /* 0: shaders, 1..9: crash, 10: live app draw/gl, 11..12: live metal refusal, 13: camera,
                                         * 14: microphones, 15..16: touch, 17..20: an app's GPU telemetry, m2v_tele (12-18),
                                         * 21: the sensor hub (12-22), 22: the heat limits, 23: the motor, 24: the
	                                 * camera's receiver, 25: the microphones' codec, 26..27: the sensor hub's files,
                                         * 28: the video being decoded (12-23), 29..36: how the last
                                         * photographs and videos were saved, the newest at the bottom (12-23) */
#define NOTE_SAVES      29
#define NOTE_CRASH_END  10
#define NOTE_APPS       8
#define NOTE_FRAMES     16

struct crash_notes {
	char     line[NOTE_LINES][NOTE_COLUMNS + 1];
	int      pid;                   /* whose crash is in the lines */
	bool     framed;                /* ... with its stack: a second report of the same process (its own handler's) is not better */
	int      why_pid;
	char     why[2 * NOTE_COLUMNS + 1];
	char     app[NOTE_APPS][16];    /* the names of the apps started last */
	unsigned app_at;
};

/* the app NAME (of LEN characters) is being started */
static inline void
notes_app(struct crash_notes *n, const char *name, size_t len)
{
	char short_name[16] = "";

	len = len < sizeof(short_name) - 1 ? len : sizeof(short_name) - 1;
	for (size_t i = 0; i < len; i++) {
		short_name[i] = name[i];
	}
	for (unsigned i = 0; i < NOTE_APPS; i++) {
		if (strncmp(n->app[i], short_name, sizeof(short_name)) == 0) {
			return;
		}
	}
	for (size_t i = 0; i < sizeof(short_name); i++) {
		n->app[n->app_at % NOTE_APPS][i] = short_name[i];
	}
	n->app_at++;
}

/* "NAME[PID]..." at P: the pid if NAME is an app started lately (or ANY), else 0 */
static inline int
notes_whose(const struct crash_notes *n, const char *p, bool any)
{
	size_t len = 0;
	int pid = 0;
	bool known = any;

	while (p[len] != 0 && p[len] != '[') {
		len++;
	}
	if (p[len] != '[' || len == 0) {
		return 0;
	}
	for (unsigned i = 0; !known && i < NOTE_APPS; i++) {
		const size_t have = strnlen(n->app[i], sizeof(n->app[i]));

		/* (a name may be told cut to 15 characters, or whole) */
		known = have != 0 && strncmp(n->app[i], p, have) == 0 && (have == len || have == sizeof(n->app[i]) - 1);
	}
	for (const char *d = p + len + 1; known && *d >= '0' && *d <= '9' && pid < 10000000; d++) {
		pid = pid * 10 + (*d - '0');
	}
	return pid;
}

static inline void
notes_clear(struct crash_notes *n, int pid)
{
	for (unsigned i = 1; i < NOTE_CRASH_END; i++) {
		n->line[i][0] = 0;
	}
	n->pid = pid;
	n->framed = false;
}

/* the reason that was said before the end, on two lines */
static inline void
notes_put_why(struct crash_notes *n)
{
	size_t len = strnlen(n->why, sizeof(n->why));

	if (n->why_pid != n->pid) {
		return;
	}
	snprintf(n->line[2], sizeof(n->line[2]), "%.*s", NOTE_COLUMNS, n->why);
	snprintf(n->line[3], sizeof(n->line[3]), "%s", len > NOTE_COLUMNS ? n->why + NOTE_COLUMNS : "");
}

/* one more step of a photograph's or a video's saving: the older ones a line up */
static inline void
notes_save(struct crash_notes *n, const char *text)
{
	for (int i = NOTE_SAVES; i + 1 < NOTE_LINES; i++) {
		memcpy(n->line[i], n->line[i + 1], sizeof(n->line[0]));
	}
	snprintf(n->line[NOTE_LINES - 1], sizeof(n->line[0]), "%s", text);
}

/* one whole LINE of the log */
static inline void
notes_line(struct crash_notes *n, const char *line)
{
	static const char kill[] = "exec: SIGKILL to ", gave_up[] = "exec: abort by ", by[] = ", reason namespace ";
	static const char uncaught[] = "]: uncaught ", refusal[] = "]: metal-refusal: ", appdraw[] = "]: app-draw: ";
	static const char shaders[] = "]: notes: ", metal[] = "HakiosMetal[";
	static const char opengl[] = "EnableOpenGL[", glnote[] = "]: gl-note: ";
	static const char camera[] = "cam8: onyx cam: ", camera_app[] = "hakios: camera: ", mic[] = "adsp: mic: ";
	static const char call[] = "adsp: call: ";
	static const char zones[] = "novatek: zones: ", cells[] = "novatek: cells: ", tele[] = "]: m2v-tele ";
	static const char sensors[] = "sensors: ", video[] = "hakios: video: ", video_now[] = "]: now: ";
	static const char next[] = "novatek: next: ", dma[] = "novatek: dma: ";
	static const char *const not_games[] = { "backboardd ", "SpringBoard ", "camera ", "Camera ", "cameracaptured " };
	static const char *const tele_rows[4] = { "H frame-enc ", "G ", "TH ", "THb " };
	static const struct { const char *start, *name; int line; } details[] = {
		{ "thermal: hot: ", "hot", 22 }, { "haptic: way: ", "hap", 23 }, { "cam8: onyx cam: more: ", "cam", 24 },
		{ "adsp: mic: more: ", "mic", 25 }, { "sensors: found: ", "sen", 26 }, { "sensors: missed: ", "sen no", 27 },
		/* (12-23) who reads /private/var: NAME SECONDS MB REQUESTS MS/MS waited for the lock, commits/longest ms (ramfs_flash.h); in the place of the sensors missed, said once at boot */
		{ "ramfs-flash: read: ", "rd", 27 },
	};
	const char *p;
	int pid;

	/* (12-22) what a part says besides its one line above */
	for (unsigned i = 0; i < sizeof(details) / sizeof(details[0]); i++) {
		const size_t len = strlen(details[i].start);

		if (strncmp(line, details[i].start, len) == 0) {
			snprintf(n->line[details[i].line], sizeof(n->line[0]), "%s %s", details[i].name, line + len);
			return;
		}
	}

	/* (12-23) "hakios: save: SECONDS WHAT", and what the camera's H.264 encoder says of a video (not each setting it is given) */
	if (strncmp(line, "hakios: save: ", 14) == 0 || strncmp(line, "hakios: camera: save: ", 22) == 0) {
		notes_save(n, strnstr(line, "save: ", 30) + 6);
		return;
	}
	if (strncmp(line, "hakios: video: cameracaptured[", 30) == 0 && (p = strnstr(line, "encoder: ", 80)) != NULL &&
	    strncmp(p + 9, "set ", 4) != 0) {
		notes_save(n, p + 9);
		return;
	}
	/* (12-23) "hakios: video: NAME[PID]: now: CODEC SIZE FRAMES/s MS max MS" (components/video): what is being decoded, and how fast */
	if (strncmp(line, video, sizeof(video) - 1) == 0) {
		if ((p = strnstr(line, video_now, 100)) != NULL) {
			snprintf(n->line[28], sizeof(n->line[28]), "vid %s", p + sizeof(video_now) - 1);
		}
		return;
	}

	/* (12-18) the touch's presses per zone (top/middle/bottom third, edges: presses/mean peak/faint), its cells' zero */
	if (strncmp(line, zones, sizeof(zones) - 1) == 0) {
		snprintf(n->line[15], sizeof(n->line[15]), "tch %s", line + sizeof(zones) - 1);
		return;
	}
	if (strncmp(line, cells, sizeof(cells) - 1) == 0) {
		snprintf(n->line[16], sizeof(n->line[16]), "tch %s", line + sizeof(cells) - 1);
		return;
	}

	/* (12-22) the touch screen's DMA (touch_spi=1): the step it is about to take, or how it ended, in the zones' place */
	if (strncmp(line, next, sizeof(next) - 1) == 0) {
		snprintf(n->line[15], sizeof(n->line[15]), "tch next: %s", line + sizeof(next) - 1);
		return;
	}
	if (strncmp(line, dma, sizeof(dma) - 1) == 0) {
		snprintf(n->line[15], sizeof(n->line[15]), "tch dma: %s", line + sizeof(dma) - 1);
		return;
	}

	/* (12-17) the camera's last word: its driver's frames each second or why none came, or cameracaptured's GPU/CPU picture */
	if (strncmp(line, camera, sizeof(camera) - 1) == 0) {
		snprintf(n->line[13], sizeof(n->line[13]), "cam %s", line + sizeof(camera) - 1);
		return;
	}
	/* (12-22) how far the sensor hub is, then its samples (fastrpc_sm8850.h, ssc_sm8850.h) */
	if (strncmp(line, sensors, sizeof(sensors) - 1) == 0) {
		snprintf(n->line[21], sizeof(n->line[21]), "sen %s", line + sizeof(sensors) - 1);
		return;
	}
	if (strncmp(line, call, sizeof(call) - 1) == 0) {
		snprintf(n->line[14], sizeof(n->line[14]), "call %s", line + sizeof(call) - 1);
		return;
	}
	/* (12-17) the microphones' last try: both on, or what the codec said */
	if (strncmp(line, mic, sizeof(mic) - 1) == 0 && (strnstr(line, ": try ", 24) != NULL || strnstr(line, "NOT BOTH ON", 32) != NULL ||
	    strnstr(line, "NO WCD9378", 32) != NULL)) {
		const char *t = line + sizeof(mic) - 1;

		snprintf(n->line[14], sizeof(n->line[14]), "mic %s", strncmp(t, "try ", 4) == 0 && strchr(t, ':') ? strchr(t, ':') + 2 : t);
		return;
	}
	if (strncmp(line, camera_app, sizeof(camera_app) - 1) == 0) {
		snprintf(n->line[13], sizeof(n->line[13]), "cam: %s", line + sizeof(camera_app) - 1);
		return;
	}

	if (strncmp(line, metal, sizeof(metal) - 1) == 0) {
		/*
		 * (12-18) "HakiosMetal[NAME PID]: m2v-tele SECONDS: ROW" (boot-arg m2v_tele): of the frame's GPU and encode times
		 * (H), the waits (G) and, 12-22, its busiest threads (TH: "TH ALL/WINDOW NAME:MS ...", milliseconds; THb: the next
		 * three), the last of each
		 */
		if ((p = strnstr(line, tele, 64)) != NULL && (p = strchr(p + sizeof(tele) - 1, ':')) != NULL) {
			const char *name = line + sizeof(metal) - 1, *row = p + 2;
			size_t nlen = 0;

			/* (the window server's, or the camera's, would take the place of the game's) */
			for (unsigned i = 0; i < sizeof(not_games) / sizeof(not_games[0]); i++) {
				if (strncmp(name, not_games[i], strlen(not_games[i])) == 0) {
					return;
				}
			}
			while (name[nlen] != 0 && name[nlen] != ' ' && name[nlen] != ']' && nlen < 6) {
				nlen++;
			}
			for (int r = 0; r < 4; r++) {
				if (strncmp(row, tele_rows[r], strlen(tele_rows[r])) == 0) {
					const char *of = strnstr(row, "ms in ", 40), *names = strnstr(row, "ms | ", 40);

					if (r == 1 && (p = strnstr(row, "total=", 60)) != NULL) {
						snprintf(n->line[18], sizeof(n->line[18]), "%.*s wait %s", (int)nlen, name, p);
					} else if (r == 2 && strncmp(row, "TH cpu ", 7) == 0 && of != NULL && names != NULL && names > of + 6) {
						snprintf(n->line[19], sizeof(n->line[19]), "TH %.*s/%.*s %s", (int)(of - row - 7), row + 7,
						    (int)(names - of - 6), of + 6, names + 5);
					} else if (r == 3) {
						snprintf(n->line[20], sizeof(n->line[20]), "%s", row);
					} else {
						snprintf(n->line[17 + r], sizeof(n->line[17 + r]), "%.*s %s", (int)nlen, name, row);
					}
				}
			}
			return;
		}
		if ((p = strnstr(line, shaders, 64)) != NULL) {
			snprintf(n->line[0], sizeof(n->line[0]), "%s", p + sizeof(shaders) - 1);
		} else if ((p = strnstr(line, uncaught, 64)) != NULL) {
			/* ("HakiosMetal[NAME PID]: uncaught EXCEPTION: REASON": only the owner's apps say it) */
			const char *d = p;

			while (d > line && d[-1] >= '0' && d[-1] <= '9') {
				d--;
			}
			for (pid = 0; *d >= '0' && *d <= '9' && pid < 10000000; d++) {
				pid = pid * 10 + (*d - '0');
			}
			n->why_pid = pid;
			snprintf(n->why, sizeof(n->why), "%s", p + sizeof(uncaught) - 1);
		} else if ((p = strnstr(line, appdraw, 64)) != NULL) {
			const char *name = line + sizeof(metal) - 1, *text = p + sizeof(appdraw) - 1;
			size_t nlen = 0;

			while (name[nlen] != 0 && name[nlen] != ' ' && name[nlen] != ']' && nlen < 12) {
				nlen++;
			}
			snprintf(n->line[10], sizeof(n->line[10]), "%.*s: %s", (int)nlen, name, text);
		} else if ((p = strnstr(line, refusal, 64)) != NULL) {
			/* ("HakiosMetal[NAME PID]: metal-refusal: TEXT": latest Metal refusal of an owner's app) */
			const char *name = line + sizeof(metal) - 1, *d = p, *text = p + sizeof(refusal) - 1;
			char live[2 * NOTE_COLUMNS + 1];
			size_t nlen = 0, llen;

			while (d > line && d[-1] >= '0' && d[-1] <= '9') {
				d--;
			}
			for (pid = 0; *d >= '0' && *d <= '9' && pid < 10000000; d++) {
				pid = pid * 10 + (*d - '0');
			}
			while (name[nlen] != 0 && name[nlen] != ' ' && name[nlen] != ']' && nlen < 12) {
				nlen++;
			}
			n->why_pid = pid;
			/* (12-23) "pipe: Translation { error: InvalidInput(InputError { kind: WHAT": the two lines are for WHAT */
			if ((d = strnstr(text, "InputError { kind: ", 96)) != NULL) {
				text = d + sizeof("InputError { kind: ") - 1;
			}
			snprintf(n->why, sizeof(n->why), "%s", text);
			snprintf(live, sizeof(live), "%.*s! %s", (int)nlen, name, text);
			llen = strnlen(live, sizeof(live));
			snprintf(n->line[11], sizeof(n->line[11]), "%.*s", NOTE_COLUMNS, live);
			snprintf(n->line[12], sizeof(n->line[12]), "%s", llen > NOTE_COLUMNS ? live + NOTE_COLUMNS : "");
		}
	} else if (strncmp(line, opengl, sizeof(opengl) - 1) == 0 && (p = strnstr(line, glnote, 64)) != NULL) {
		const char *name = line + sizeof(opengl) - 1, *text = p + sizeof(glnote) - 1;
		size_t nlen = 0;
		/* (2026-12-25) what a game asks of the display, and why its OpenGL failed: lines of their own (an app's Metal took 10) */
		const int row = strncmp(text, "asks ", 5) == 0 ? 19 : (strncmp(text, "NO ", 3) == 0 ||
		    (text[0] == 'S' && text[1] >= '0' && text[1] <= '9')) ? 20 : 10;

		while (name[nlen] != 0 && name[nlen] != ' ' && name[nlen] != ']' && nlen < 12) {
			nlen++;
		}
		snprintf(n->line[row], sizeof(n->line[row]), "GL %.*s: %s", (int)nlen, name, text);
	} else if ((p = strnstr(line, "ZINK: ", 40)) != NULL && strncmp(line, "hakios", 6) != 0) {
		/* (Mesa's OpenGL layer says on stderr why it does not start) */
		snprintf(n->line[12], sizeof(n->line[12]), "%s", p);
	} else if (strncmp(line, gave_up, sizeof(gave_up) - 1) == 0) {
		p = line + sizeof(gave_up) - 1;
		if ((pid = notes_whose(n, p, false)) != 0 && (p = strchr(p, ',')) != NULL && n->why_pid != pid) {
			n->why_pid = pid;
			snprintf(n->why, sizeof(n->why), "%s", p + 2);
		}
	} else if (strncmp(line, kill, sizeof(kill) - 1) == 0) {
		const char *name = line + sizeof(kill) - 1, *why = strnstr(name, by, 160);
		unsigned space = 0;
		int end;

		pid = notes_whose(n, name, false);
		if (pid == 0 || why == NULL || pid == n->pid) {
			return;
		}
		for (why += sizeof(by) - 1; *why >= '0' && *why <= '9' && space < 1000; why++) {
			space = space * 10 + (unsigned)(*why - '0');
		}
		/*
		 * FrontBoard (10) and RunningBoard (15) end an app that the owner closed, or one nobody looks at: no crash, unless it
		 * hung (0x8badf00d). No namespace at all: a plain kill. Memory (1), code signing (3) and the others are told.
		 */
		if (space == 0 || ((space == 10 || space == 15) && strnstr(why, "8badf00d", 64) == NULL)) {
			return;
		}
		notes_clear(n, pid);
		for (end = 0; end < 15 && name[end] != '['; end++) {
		}
		snprintf(n->line[1], sizeof(n->line[1]), "%.*s killed: %s", end, name,
		    space == 1 ? "out of memory" : space == 3 ? "code signature" : space == 10 || space == 15 ? "it hung" : "see below");
		snprintf(n->line[2], sizeof(n->line[2]), "namespace %u%s", space, why);
	}
}

/*
 * The kernel's report of a fatal signal: FRAMES return addresses (pc and lr first), and for the first NAMED of them the image
 * (PATH, the end of it) and its load address, 0 where it is the shared cache's (named on the PC, with SLIDE). FAR: the address that
 * could not be read or written, told for the signals that have one (10, 11).
 */
static inline void
notes_crash(struct crash_notes *n, const char *name, int pid, int sig, unsigned long long slide, unsigned long long far, const uint64_t *frame,
    unsigned frames, const uint64_t *base, const char (*path)[72], unsigned named)
{
	unsigned at = 4;

	if (n->pid == pid && n->framed) {
		return;
	}
	notes_clear(n, pid);
	n->framed = true;
	snprintf(n->line[1], sizeof(n->line[1]), "%.15s[%d] signal %d slide %llx", name, pid, sig, slide);
	notes_put_why(n);
	if (n->line[2][0] == 0 && (sig == 10 || sig == 11)) {
		snprintf(n->line[2], sizeof(n->line[2]), "bad address %llx", far);
	}
	for (unsigned i = 0; i < frames && at < 8; at++) {
		int used = 0;

		for (unsigned c = 0; c < 4 && i < frames; c++, i++) {
			used += snprintf(n->line[at] + used, sizeof(n->line[at]) - (size_t)used, "%llx ", (unsigned long long)frame[i]);
			if (used >= (int)sizeof(n->line[at])) {
				break;
			}
		}
	}
	at = 8;
	for (unsigned i = 0; i < named && at < NOTE_CRASH_END; i++) {
		const char *file = path[i];

		if (base[i] == 0 || frame[i] < base[i] || (frame[i] >= 0x180000000ull && frame[i] < 0x300000000ull)) {
			continue;                       /* (no image known, or the shared cache) */
		}
		for (const char *c = path[i]; *c != 0; c++) {
			file = *c == '/' ? c + 1 : file;
		}
		snprintf(n->line[at++], sizeof(n->line[0]), "#%u %.24s +%llx", i, file, (unsigned long long)(frame[i] - base[i]));
	}
}

#endif
