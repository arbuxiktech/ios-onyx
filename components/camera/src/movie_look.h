/*
 * movie_look.h (onyx, 2026-12-23): what is in a movie file, in one short line for the numbers on the screen: its size, and of each
 * track the codec, size, samples and seconds -- or what a player would miss (no "moov": the file was never finished; no samples).
 * Plain reads with every length checked, no iOS calls: workbench/movie_look_test.c runs it on the PC.
 */
#ifndef HAKIOS_MOVIE_LOOK_H
#define HAKIOS_MOVIE_LOOK_H
#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#define MOVIE_MOOV_MAX  (32u << 20)

struct movie_track { char kind[5], codec[5]; uint32_t samples, scale, width, height; uint64_t duration; };

static inline uint32_t
movie_be32(const uint8_t *p)
{
	return (uint32_t)p[0] << 24 | (uint32_t)p[1] << 16 | (uint32_t)p[2] << 8 | p[3];
}

static inline void
movie_name(char out[5], const uint8_t *p)
{
	for (int i = 0; i < 4; i++) {
		out[i] = p[i] > 32 && p[i] < 127 ? (char)p[i] : '?';
	}
	out[4] = 0;
}

/* the boxes of a track, those inside others too */
static inline void
movie_boxes(const uint8_t *p, size_t n, struct movie_track *t, int depth)
{
	while (n >= 8) {
		uint32_t size = movie_be32(p);
		const uint8_t *b = p + 8;

		if (size == 0) {
			size = n > UINT32_MAX ? UINT32_MAX : (uint32_t)n;
		}
		if (size < 8 || size > n) {
			return;
		}
		size_t body = size - 8;

		if (memcmp(p + 4, "mdia", 4) == 0 || memcmp(p + 4, "minf", 4) == 0 || memcmp(p + 4, "stbl", 4) == 0) {
			if (depth < 6) {
				movie_boxes(b, body, t, depth + 1);
			}
		} else if (memcmp(p + 4, "hdlr", 4) == 0 && body >= 12 && t->kind[0] == 0) {
			movie_name(t->kind, b + 8);
		} else if (memcmp(p + 4, "mdhd", 4) == 0 && body >= 20) {
			if (b[0] == 1 && body >= 32) {
				t->scale = movie_be32(b + 20);
				t->duration = (uint64_t)movie_be32(b + 24) << 32 | movie_be32(b + 28);
			} else if (b[0] == 0) {
				t->scale = movie_be32(b + 12);
				t->duration = movie_be32(b + 16);
			}
		} else if (memcmp(p + 4, "stsd", 4) == 0 && body >= 16) {
			movie_name(t->codec, b + 12);
			if (body >= 44) {
				t->width = (uint32_t)b[40] << 8 | b[41];
				t->height = (uint32_t)b[42] << 8 | b[43];
			}
		} else if (memcmp(p + 4, "stsz", 4) == 0 && body >= 12) {
			t->samples = movie_be32(b + 8);
		}
		p += size;
		n -= size;
	}
}

static inline void
movie_look(const char *path, char *out, size_t room)
{
	int fd = open(path, O_RDONLY | O_CLOEXEC);
	struct stat st;
	uint64_t at = 0, moov_at = 0, moov_size = 0;
	bool media = false;
	size_t len;

	if (fd < 0 || fstat(fd, &st) != 0) {
		snprintf(out, room, "no file");
		if (fd >= 0) {
			close(fd);
		}
		return;
	}
	const uint64_t whole = (uint64_t)st.st_size;

	for (int i = 0; i < 4096 && whole >= 8 && at <= whole - 8; i++) {
		uint8_t h[16];
		uint64_t size;
		uint32_t head = 8;

		if (pread(fd, h, 8, (off_t)at) != 8) {
			break;
		}
		size = movie_be32(h);
		if (size == 1) {
			if (pread(fd, h + 8, 8, (off_t)at + 8) != 8) {
				break;
			}
			size = (uint64_t)movie_be32(h + 8) << 32 | movie_be32(h + 12);
			head = 16;
		} else if (size == 0) {
			size = whole - at;
		}
		if (size < head || size > whole - at) {
			break;
		}
		media |= memcmp(h + 4, "mdat", 4) == 0;
		if (memcmp(h + 4, "moov", 4) == 0) {
			moov_at = at + head;
			moov_size = size - head;
		}
		at += size;
	}
	len = (size_t)snprintf(out, room, "%.1fMB", (double)whole / 1e6);
	if (moov_size == 0 || moov_size > MOVIE_MOOV_MAX) {
		snprintf(out + (len < room ? len : room), len < room ? room - len : 0, moov_size == 0 ? " NOT FINISHED (no moov)%s" : " moov too large%s", media ? "" : ", no mdat");
		close(fd);
		return;
	}
	uint8_t *moov = malloc(moov_size);

	if (moov != NULL && pread(fd, moov, moov_size, (off_t)moov_at) == (ssize_t)moov_size) {
		const uint8_t *p = moov;
		size_t n = moov_size;

		while (n >= 8 && movie_be32(p) >= 8 && movie_be32(p) <= n && len < room) {
			uint32_t size = movie_be32(p);

			if (memcmp(p + 4, "trak", 4) == 0) {
				struct movie_track t = { 0 };
				int more;

				movie_boxes(p + 8, size - 8, &t, 0);
				if (strcmp(t.kind, "vide") == 0) {
					more = snprintf(out + len, room - len, " %s %ux%u %uf %.1fs", t.codec, t.width, t.height, t.samples,
					    t.scale ? (double)t.duration / t.scale : 0);
				} else if (strcmp(t.kind, "soun") == 0) {
					more = snprintf(out + len, room - len, " %s %uf", t.codec, t.samples);
				} else {
					more = 0;
				}
				len += more > 0 ? (size_t)more : 0;
			}
			p += size;
			n -= size;
		}
	}
	free(moov);
	close(fd);
}
#endif
