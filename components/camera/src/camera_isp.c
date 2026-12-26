/*
 * The cameras' frames made into pictures by the processor (see camera_isp.h): one pixel per 2x2
 * cell, the nearest cell for each pixel of the picture (previews), or every pixel by bilinear
 * demosaic (stills); per pixel, in this order: the black level off, lens shading (a grid of gains per
 * colour, when there is one), the white balance's and AE's gains, the colour matrix (identity until
 * one is set), sRGB's curve. Grey-world white balance; no noise reduction yet. The colour matrix and
 * the lens shading can come from the camera's own tuning (isp_load_tuning(), isp_tune()).
 */
#include <fcntl.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>
#include <unistd.h>
#include <sys/stat.h>
#include "camera_isp.h"
#include "gpu_isp.h"

_Static_assert(GISP_LSC_W == LSC_W && GISP_LSC_H == LSC_H, "the GPU's lens shading grid is the processor's");

#define WHITE          959             /* 1023 less the black level of 64 */
#define LUT_WHITE       3836            /* WHITE in the gamma table's steps */

void
isp_init(struct isp *isp)
{
	memset(isp, 0, sizeof(*isp));
	isp->wb[0] = isp->wb[1] = isp->wb[2] = 1;
	isp->digital = 1;
	isp->zoom = 1;
	for (int i = 0; i < 3; i++) {
		isp->ccm[i][i] = 1;
	}
	for (int i = 0; i < 4096; i++) {
		double v = i >= LUT_WHITE ? 1 : (double)i / LUT_WHITE;

		v = v <= 0.0031308 ? 12.92 * v : 1.055 * pow(v, 1 / 2.4) - 0.055;
		isp->gamma[i] = (uint8_t)(v * 255 + 0.5);
	}
}

bool
isp_frame_readable(const struct hakios_camera_frame *f)
{
	/*
	 * Two cells each way: crop() keeps at least two, and of a frame with one it would begin before the frame's
	 * first line (a height of 2 or 3 had the still picture start some four billion lines down). A line's pixels
	 * are read four at a time with the fifth byte of their group, by unpack_line() also where the width ends
	 * one pixel into a group: (width + 3) / 4 groups of five bytes, one group more than cell() reads when the
	 * width is one more than a multiple of 4.
	 */
	return f->format == 1 && f->width >= 4 && f->height >= 4 && f->stride >= ((uint64_t)f->width + 3) / 4 * 5;
}

/* where red and blue are in a cell (0 top left, 1 top right, 2 bottom left, 3 bottom right) */
static void
cell_places(uint32_t bayer, int *r, int *b)
{
	static const int red[4] = { 0, 1, 2, 3 }, blue[4] = { 3, 2, 1, 0 };

	*r = red[bayer & 3];
	*b = blue[bayer & 3];
}

/* the four values of the cell at cx of the pair of lines from `top' (above black, 0 and up) */
static inline void
cell(const uint8_t *top, size_t stride, uint32_t cx, int v[4])
{
	const uint8_t *g0 = top + (size_t)(cx >> 1) * 5, *g1 = g0 + stride;
	unsigned o = (cx & 1) * 2;

	v[0] = (g0[o] << 2 | (g0[4] >> (o * 2) & 3)) - 64;
	v[1] = (g0[o + 1] << 2 | (g0[4] >> (o * 2 + 2) & 3)) - 64;
	v[2] = (g1[o] << 2 | (g1[4] >> (o * 2) & 3)) - 64;
	v[3] = (g1[o + 1] << 2 | (g1[4] >> (o * 2 + 2) & 3)) - 64;
	for (int i = 0; i < 4; i++) {
		v[i] = v[i] < 0 ? 0 : v[i];
	}
}

float
isp_sharpness(const struct hakios_camera_frame *f, const uint8_t *raw, float x0, float y0, float x1, float y1, float *level)
{
	enum { BLOCK = 4, MAX_BLOCKS = 512 };
	uint32_t cells_w = f->width / 2, cells_h = f->height / 2;
	uint32_t cx0 = (uint32_t)(x0 * cells_w), cx1 = (uint32_t)(x1 * cells_w), cy0 = (uint32_t)(y0 * cells_h),
	    cy1 = (uint32_t)(y1 * cells_h);
	float above[MAX_BLOCKS], here[MAX_BLOCKS];
	double steps = 0, sum = 0;
	uint32_t blocks_w, rows = 0, n = 0;
	int r, b;

	cell_places(f->bayer, &r, &b);
	cx1 = cx1 > cells_w ? cells_w : cx1;
	cy1 = cy1 > cells_h ? cells_h : cy1;
	blocks_w = cx1 > cx0 ? (cx1 - cx0) / BLOCK : 0;
	blocks_w = blocks_w > MAX_BLOCKS ? MAX_BLOCKS : blocks_w;
	/*
	 * Green's mean over blocks of 4x4 cells, and the squares of the steps between neighbouring
	 * blocks: a cell's own noise is a quarter of itself in a block's mean, and the picture's edges are
	 * not -- in the dark, at 32x and more, the steps from cell to cell were the noise's alone and the
	 * focus went wherever it liked.
	 */
	for (uint32_t by = cy0; by + BLOCK <= cy1; by += BLOCK, rows++) {
		for (uint32_t bx = 0; bx < blocks_w; bx++) {
			uint32_t g = 0;

			for (uint32_t cy = by; cy < by + BLOCK; cy++) {
				const uint8_t *top = raw + (size_t)cy * 2 * f->stride;

				for (uint32_t cx = cx0 + bx * BLOCK; cx < cx0 + bx * BLOCK + BLOCK; cx++) {
					int v[4];

					cell(top, f->stride, cx, v);
					for (int i = 0; i < 4; i++) {
						g += i != r && i != b ? (uint32_t)v[i] : 0;
					}
				}
			}
			here[bx] = g / (2.0f * BLOCK * BLOCK);
			sum += here[bx];
			n++;
			if (bx > 0) {
				steps += (here[bx] - here[bx - 1]) * (here[bx] - here[bx - 1]);
			}
			if (rows > 0) {
				steps += (here[bx] - above[bx]) * (here[bx] - above[bx]);
			}
		}
		memcpy(above, here, sizeof(float) * blocks_w);
	}
	double mean = n ? sum / n : 0;

	if (level != NULL) {
		*level = (float)mean;
	}
	return mean > 0 ? (float)(steps / n / (mean * mean)) : 0;
}

static inline void lsc_at(const struct isp *isp, float u, float v, float g[3]);

void
isp_measure(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, struct isp_stats *s)
{
	uint32_t cells_w = f->width / 2, cells_h = f->height / 2;
	double sum[3] = { 0, 0, 0 }, grey[2] = { 0, 0 }, neutral[2] = { 0, 0 };
	float gains[3] = { 1, 1, 1 };
	int r, b;

	memset(s, 0, sizeof(*s));
	cell_places(f->bayer, &r, &b);
	for (uint32_t cy = 0; cy < cells_h; cy += 4) {
		const uint8_t *top = raw + (size_t)cy * 2 * f->stride;
		float v_pos = cells_h > 1 ? (float)cy / (cells_h - 1) : 0;

		for (uint32_t cx = 0; cx < cells_w; cx += 4) {
			int v[4], g = 0, top_v = 0;

			cell(top, f->stride, cx, v);
			for (int i = 0; i < 4; i++) {
				g += i != r && i != b ? v[i] : 0;
				top_v = v[i] > top_v ? v[i] : top_v;
			}
			g /= 2;
			sum[0] += v[r];
			sum[1] += g;
			sum[2] += v[b];
			/*
			 * The white balance leaves out a cell with a colour near white -- a lamp, a screen:
			 * green, the most sensitive, stops there first and the cell would count as magenta --
			 * and one near black, where noise cut off at the black level is all there is.
			 */
			if (top_v < WHITE * 9 / 10 && g >= 24) {
				float cr = (float)v[r], cg = (float)g, cb = (float)v[b];

				/*
				 * As the picture will have it: the lens shading raises the corners several times, and
				 * the light there counts for that much more than in the frame as it comes.
				 */
				if (isp != NULL && isp->lsc.on) {
					lsc_at(isp, cells_w > 1 ? (float)cx / (cells_w - 1) : 0, v_pos, gains);
					cr *= gains[0];
					cg *= gains[1];
					cb *= gains[2];
				}
				/*
				 * Each cell's colour, not its light: summed, a lamp or a screen in the picture -- tens of
				 * times brighter than the room it is in -- would have the white balance to itself, and
				 * the room would be left the colour of its light.
				 */
				grey[0] += cr / cg;
				grey[1] += cb / cg;
				s->grey_cells++;
				/*
				 * Grey, or within a third of it in red and blue, with the white balance as it is: what
				 * the white balance should make grey, without the coloured things around it (the
				 * colour matrix makes any mistake in it twice as plain).
				 */
				if (isp != NULL) {
					float wr = cr * isp->wb[0] / cg, wb = cb * isp->wb[2] / cg;

					if (wr > 0.75f && wr < 1.33f && wb > 0.75f && wb < 1.33f) {
						neutral[0] += cr / cg;
						neutral[1] += cb / cg;
						s->neutral_cells++;
					}
				}
			}
			s->hist[g >> 4 > 63 ? 63 : g >> 4]++;
			s->cells++;
		}
	}
	for (int c = 0; c < 3; c++) {
		s->mean[c] = s->cells ? sum[c] / s->cells : 0;
	}
	for (int c = 0; c < 2; c++) {
		s->grey[c] = s->grey_cells ? grey[c] / s->grey_cells : 0;
		s->neutral[c] = s->neutral_cells ? neutral[c] / s->neutral_cells : 0;
	}
	for (int i = 63, above = 0; i >= 0; i--) {
		above += s->hist[i];
		if (above * 100 >= (int)s->cells) {
			s->bright = i * 16 + 8;
			break;
		}
	}
}

/* isp_ae() with isp->steady (see camera_isp.h): the same target and the same order, longest first */
static bool
ae_steady(struct isp *isp, const struct hakios_camera_frame *f, const struct isp_stats *s, struct hakios_camera_command *c)
{
	const double unity = f->gain_unity ? f->gain_unity : 1, most = f->gain_max > unity ? f->gain_max / unity : 1;
	const double usual = most < 16 ? most : 16;
	uint32_t fast = f->frame_lines_min - f->margin;
	uint32_t longest = (isp->max_frame_lines ? isp->max_frame_lines : 2 * f->frame_lines_min) - f->margin;
	double period = isp->hz && f->line_ns ? 1e9 / (2.0 * isp->hz) / f->line_ns : 0;
	double level, bright, ratio, clip, want, lines, gain, digital;

	if (isp->asked && (f->exposure_lines != isp->asked_lines || f->gain != isp->asked_gain) && ++isp->asked_wait < 15) {
		return false;                   /* (this frame was taken before the last change: nothing to be learnt from it) */
	}
	isp->asked_wait = 0;
	if (isp->asked && isp->asked_digital > 0) {
		isp->digital = isp->asked_digital;      /* (with the exposure it was worked out for, not before) */
	}
	level = s->mean[1] * isp->digital > 0.5 ? s->mean[1] * isp->digital : 0.5;
	bright = s->bright * isp->digital;
	ratio = 0.11 * WHITE / level;
	if (bright > 0 && bright * ratio > 0.9 * WHITE) {
		clip = 0.9 * WHITE / bright;
		ratio = clip > ratio * 0.5 ? clip : ratio * 0.5;
	}
	if (isp->moving ? ratio > 0.95 && ratio < 1.05 : ratio > 0.88 && ratio < 1.14) {
		isp->moving = false;
		return false;
	}
	isp->moving = true;
	ratio = ratio < 0.125 ? 0.125 : ratio > 8 ? 8 : ratio;
	want = f->exposure_lines * (double)f->gain / unity * isp->digital * pow(ratio, 0.8);
	want = want < 8 ? 8 : want;

	lines = want < fast ? want : fast;
	if (want > fast * usual) {
		lines = want / usual < longest ? want / usual : longest;        /* (longer frames) */
	}
	if (period > 0 && lines >= period) {
		lines = floor(lines / period) * period;
	}
	lines = floor(lines);
	gain = want / lines;
	gain = gain < 1 ? 1 : gain > most ? most : gain;
	isp->asked_lines = (uint32_t)lines;
	isp->asked_gain = (uint32_t)(gain * unity);
	isp->asked_frame_lines = isp->asked_lines > fast ? isp->asked_lines + f->margin : 0;
	digital = want / (lines * (isp->asked_gain / unity));           /* (and what a coarse gain leaves) */
	isp->asked_digital = (float)(digital < 1 ? 1 : digital > 4 ? 4 : digital);
	isp->asked = true;
	memset(c, 0, sizeof(*c));
	c->command = HAKIOS_CAMERA_EXPOSURE;
	c->a = isp->asked_lines;
	c->b = isp->asked_gain;
	c->c = isp->asked_frame_lines;
	return true;
}

/*
 * Green's mean towards 15 % of white, unless that would put 1 % of the picture into white. The
 * exposure, longest first: the frame's lines at the shortest frame, then gain to 16x, then frames up
 * to max_frame_lines, then gain to the most; beyond that, digital gain (up to 4x).
 */
bool
isp_ae(struct isp *isp, const struct hakios_camera_frame *f, const struct isp_stats *s, struct hakios_camera_command *c)
{
	double now = (double)f->exposure_lines * f->gain / f->gain_unity * isp->digital, ratio, want;
	double target = 0.11 * WHITE /* (popsicle: 0.15 looked "flooded with sunlight") */, mean = s->mean[1] * isp->digital > 0.5 ? s->mean[1] * isp->digital : 0.5;
	double bright = s->bright * isp->digital;
	uint32_t fast = f->frame_lines_min - f->margin, longest = isp->max_frame_lines ? isp->max_frame_lines : 2 * f->frame_lines_min;
	uint32_t lines, gain, frame_lines = 0;
	double digital = 1;

	if (isp->steady) {
		return ae_steady(isp, f, s, c);
	}
	if (isp->asked && (f->exposure_lines != isp->asked_lines || f->gain != isp->asked_gain) && ++isp->asked_wait < 15) {
		return false;                   /* (the last change not in the frames yet; after 15 frames: changed by the kernel, AE on) */
	}
	isp->asked_wait = 0;
	/* (the measured levels are the sensor's: digital gain is applied to the picture only) */
	ratio = target / mean;
	if (bright * ratio > 0.9 * WHITE && bright > 0) {
		ratio = 0.9 * WHITE / bright > target / mean * 0.5 ? 0.9 * WHITE / bright : target / mean * 0.5;
	}
	ratio = ratio < 0.25 ? 0.25 : ratio > 4 ? 4 : ratio;
	if (ratio > 0.94 && ratio < 1.06) {
		return false;
	}
	want = now * pow(ratio, 0.7);
	if (want <= fast) {
		/*
		 * (12-03: at least 8, the kernel's own least -- asked fewer, the frames came with 8, never what was asked, and the
		 * exposure stopped for good above: the wide stayed overexposed in daylight)
		 */
		lines = want < 8 ? 8 : (uint32_t)want;
		gain = f->gain_unity;
	} else if (want <= (double)fast * 16) {
		lines = fast;
		gain = (uint32_t)(want / fast * f->gain_unity);
		/*
		 * (held to the sensor's most: a sensor whose most is under 16x -- 15.5x on two of them -- is held there by the
		 * kernel, and the frames' gain would never again be what was asked: the exposure would stop for good)
		 */
		if (gain > f->gain_max) {
			/* (popsicle: the wide's gain is fixed -- the rest is the picture's own, digital) */
			digital = want / ((double)lines * f->gain_max / f->gain_unity);
			digital = digital > 4 ? 4 : digital;
			gain = f->gain_max;
		}
	} else {
		lines = (uint32_t)(want / 16);
		lines = lines > longest - f->margin ? longest - f->margin : lines < fast ? fast : lines;
		frame_lines = lines + f->margin;
		double g = want / lines;

		if (g > (double)f->gain_max / f->gain_unity) {
			digital = g / ((double)f->gain_max / f->gain_unity);
			digital = digital > 4 ? 4 : digital;
			g = (double)f->gain_max / f->gain_unity;
		}
		gain = (uint32_t)(g * f->gain_unity);
	}
	isp->digital = (float)digital;
	isp->asked_lines = lines;
	isp->asked_gain = gain;
	isp->asked_frame_lines = frame_lines;
	isp->asked = true;
	memset(c, 0, sizeof(*c));
	c->command = HAKIOS_CAMERA_EXPOSURE;
	c->a = lines;
	c->b = gain;
	c->c = frame_lines;
	return true;
}

/*
 * The point of the reference lights' line nearest a light seen as red over green rg and blue over
 * green bg, on their logarithms: where along it (segment i and how far into it, 0 to 1).
 */
static void
on_reference_line(const struct isp_tuning *t, float rg, float bg, uint32_t *segment, float *along)
{
	float x = logf(rg), y = logf(bg), best = INFINITY;

	*segment = 0;
	*along = 0;
	for (uint32_t i = 0; i + 1 < t->refs; i++) {
		float x0 = logf(t->ref[i][0]), y0 = logf(t->ref[i][1]), dx = logf(t->ref[i + 1][0]) - x0,
		    dy = logf(t->ref[i + 1][1]) - y0, length = dx * dx + dy * dy;
		float u = length > 0 ? ((x - x0) * dx + (y - y0) * dy) / length : 0, d;

		u = u < 0 ? 0 : u > 1 ? 1 : u;
		d = (x0 + u * dx - x) * (x0 + u * dx - x) + (y0 + u * dy - y) * (y0 + u * dy - y);
		if (d < best) {
			best = d;
			*segment = i;
			*along = u;
		}
	}
}

float
isp_cct(const struct isp *isp)
{
	const struct isp_tuning *t = isp->tuning;
	uint32_t i;
	float u;

	if (t == NULL || t->refs < 2 || isp->wb[0] <= 0 || isp->wb[2] <= 0) {
		return 0;
	}
	on_reference_line(t, 1 / isp->wb[0], 1 / isp->wb[2], &i, &u);
	return t->ref[i][2] + u * (t->ref[i + 1][2] - t->ref[i][2]);
}

/*
 * (popsicle, 2026-11-25) Without a tuning's reference lights: red's gain times blue's, which the colour of the light hardly
 * changes (warmer, red's goes down as blue's goes up) and which is too low in a picture that is too green, too high in a
 * magenta one. From this phone's runs: the front 2.45 to 2.65 (16.5, seven scenes, 1.04 x 2.45 to 1.51 x 1.63), the wide
 * 3.7 to 3.8 by day and 4.3 under a lamp; a tenth of room on each side.
 */
static void
keep_tint(const struct hakios_camera_frame *f, float *r, float *b, bool start)
{
	static const struct {
		const char      *chip;
		float           least, most;
		float           red, blue;      /* some light's between day's and a lamp's: what a camera starts with in the dark */
	} of[] = { { "stx9500u", 3.3f, 4.7f, 1.8f, 2.1f }, { "ov50m", 2.2f, 2.9f, 1.35f, 1.85f } };

	for (unsigned i = 0; i < sizeof(of) / sizeof(of[0]); i++) {
		if (strncasecmp(f->chip, of[i].chip, sizeof(f->chip)) == 0) {
			float p = *r * *b, k = p < of[i].least ? of[i].least / p : p > of[i].most ? of[i].most / p : 1;

			*r = start ? of[i].red : *r * sqrtf(k);
			*b = start ? of[i].blue : *b * sqrtf(k);
		}
	}
}

void
isp_awb(struct isp *isp, const struct hakios_camera_frame *f, const struct isp_stats *s)
{
	/*
	 * The nearly grey cells, when there are enough of them; else every cell neither near
	 * white nor near black, when there are enough of those (1 in 16); else every cell's light.
	 * (popsicle, 2026-11-25) "Nearly grey" is by the white balance as it is, so it is only believed for what it is worth:
	 * not at all in the first picture (with the gains still 1 the nearly grey cells were the pink and the red ones: each
	 * frame crept a hundredth on from 1.0, for hundreds of frames), from 15 % to 35 % of the cells that could be grey more
	 * and more -- 1 in 32 held the front camera at 1.07 x 1.6 with grey world at 1.44 x 1.70: green.
	 */
	float r, b, w = 0;
	bool many = s->grey_cells * 16 >= s->cells && s->grey[0] > 0.01 && s->grey[1] > 0.01;

	isp->light = isp->wb_sequence == 0 ? (float)s->mean[1] : isp->light + ((float)s->mean[1] - isp->light) * 0.15f;

	if (!isp->wb_started && isp->wb_sequence == 0) {
		isp->wb_sequence = f->sequence;
		keep_tint(f, &isp->wb[0], &isp->wb[2], true);
	}
	if (isp->dark) {
		const struct isp_tuning *t = isp->tuning;

		if (!isp->wb_started && !isp->wb_from_ref && t != NULL && t->refs >= 1 && t->ref[t->refs / 2][0] > 0.1f && t->ref[t->refs / 2][1] > 0.1f) {
			isp->wb_from_ref = true;
			isp->wb[0] = 1 / t->ref[t->refs / 2][0];
			isp->wb[2] = 1 / t->ref[t->refs / 2][1];
		}
	}
	if (many) {
		r = (float)(1 / s->grey[0]);
		b = (float)(1 / s->grey[1]);
		if (isp->wb_started && s->neutral_cells * 32 >= s->cells && s->neutral[0] > 0.01 && s->neutral[1] > 0.01) {
			w = ((float)s->neutral_cells / s->grey_cells - 0.15f) / 0.20f;
			w = w < 0 ? 0 : w > 1 ? 1 : w;
			r += ((float)(1 / s->neutral[0]) - r) * w;
			b += ((float)(1 / s->neutral[1]) - b) * w;
		}
	} else if (s->mean[0] >= 2 && s->mean[1] >= (isp->dark ? 24 : 2) && s->mean[2] >= 2) {
		r = (float)(s->mean[1] / s->mean[0]);
		b = (float)(s->mean[1] / s->mean[2]);
	} else {
		return;
	}

	/*
	 * Onto the line of the reference lights: a scene's own colours pull grey world off it -- a pink
	 * screen, a green wall -- and off it is what shows as green or magenta, while along it is a
	 * warmer or colder white. (The wide camera under a warm white LED: grey world of the room with a
	 * screen in it 15 % short in both red and blue, the light measured on a white sheet; kept to the
	 * line, 2 % off.)
	 */
	if (isp->tuning != NULL && isp->tuning->refs >= 2) {
		const struct isp_tuning *t = isp->tuning;
		uint32_t i;
		float u;

		on_reference_line(t, 1 / r, 1 / b, &i, &u);
		r = 1 / expf(logf(t->ref[i][0]) + u * (logf(t->ref[i + 1][0]) - logf(t->ref[i][0])));
		b = 1 / expf(logf(t->ref[i][1]) + u * (logf(t->ref[i + 1][1]) - logf(t->ref[i][1])));
	} else {
		keep_tint(f, &r, &b, false);
	}
	r = r < 0.5f ? 0.5f : r > 4 ? 4 : r;
	b = b < 0.5f ? 0.5f : b > 4 ? 4 : b;
	/*
	 * A tenth of the way for each frame of the *sensor's* (30 at the most), not for each that got here: the 3.5 a second of a
	 * hot phone took eight seconds and more. The first picture with enough light in it, all of the way: the gains of 1 it
	 * starts from are no light's, they are the sensor's own green.
	 */
	uint64_t frames = isp->wb_sequence != 0 && f->sequence > isp->wb_sequence ? f->sequence - isp->wb_sequence : 1;
	float k = isp->wb_started || !many ? 1 - powf(0.9f, frames > 30 ? 30.0f : (float)frames) : 1;

	isp->wb_started = isp->wb_started || many;
	isp->wb_sequence = f->sequence;
	isp->wb_to[0] = r;
	isp->wb_to[1] = b;
	isp->wb_neutral = w;
	isp->wb[0] += (r - isp->wb[0]) * k;
	isp->wb[2] += (b - isp->wb[2]) * k;
}

/* the part of the sensor's cells the picture shows: its middle, in the picture's proportions, 1/zoom of it each way */
static void
crop(const struct isp *isp, const struct hakios_camera_frame *f, uint32_t width, uint32_t height, uint32_t *x0, uint32_t *y0,
    uint32_t *cw, uint32_t *ch)
{
	uint32_t w = f->width / 2, h = f->height / 2;
	float zoom = isp->zoom < 1 ? 1 : isp->zoom;

	if ((uint64_t)width * h > (uint64_t)height * w) {
		*cw = w;
		*ch = (uint32_t)((uint64_t)w * height / width);
	} else {
		*ch = h;
		*cw = (uint32_t)((uint64_t)h * width / height);
	}
	*cw = (uint32_t)(*cw / zoom) < 2 ? 2 : (uint32_t)(*cw / zoom);
	*ch = (uint32_t)(*ch / zoom) < 2 ? 2 : (uint32_t)(*ch / zoom);
	*x0 = (w - *cw) / 2;
	*y0 = (h - *ch) / 2;
}

void
isp_crop(const struct isp *isp, const struct hakios_camera_frame *f, uint32_t width, uint32_t height, uint32_t *x0, uint32_t *y0,
    uint32_t *cw, uint32_t *ch)
{
	crop(isp, f, width, height, x0, y0, cw, ch);
}

void
isp_set_ccm(struct isp *isp, const float m[9])
{
	for (int i = 0; i < 9; i++) {
		isp->ccm[i / 3][i % 3] = m[i];
	}
}

/*
 * The colour matrix with the white balance's and AE's gains folded in, in the gamma table's steps
 * (per 10-bit step above black): out[c] = sum over j of m[c][j] * value[j] (each value lens-shaded).
 */
struct pipe {
	float           m[3][3];
	bool            identity;
	/* (the highlights' own, pixel()) the matrix without the white balance, and the white balance's gains */
	float           k[3][3], wb[3];
};

static void
pipe_init(const struct isp *isp, struct pipe *p)
{
	p->identity = true;
	for (int c = 0; c < 3; c++) {
		for (int j = 0; j < 3; j++) {
			p->m[c][j] = isp->ccm[c][j] * isp->wb[j] * isp->digital * (LUT_WHITE / (float)WHITE);
			p->k[c][j] = isp->ccm[c][j] * isp->digital * (LUT_WHITE / (float)WHITE);
			p->identity = p->identity && (c == j ? isp->ccm[c][j] == 1 : isp->ccm[c][j] == 0);
		}
		p->wb[c] = isp->wb[c];
	}
}

static inline uint8_t
curve(const struct isp *isp, float v)
{
	int i = (int)(v + 0.5f);

	return isp->gamma[i < 0 ? 0 : i > 4095 ? 4095 : i];
}

/* (r, g, b lens-shaded by gains: the sensor's own levels are r / gains[0] ...) */
static inline void
pixel(const struct isp *isp, const struct pipe *p, float r, float g, float b, const float gains[3], uint8_t *rgb)
{
	if (p->identity) {
		rgb[0] = curve(isp, r * p->m[0][0]);
		rgb[1] = curve(isp, g * p->m[1][1]);
		rgb[2] = curve(isp, b * p->m[2][2]);
		return;
	}
	float o[3] = { p->m[0][0] * r + p->m[0][1] * g + p->m[0][2] * b, p->m[1][0] * r + p->m[1][1] * g + p->m[1][2] * b,
		       p->m[2][0] * r + p->m[2][1] * g + p->m[2][2] * b };
	const float knee = WHITE * 0.85f;

	/*
	 * (popsicle, from 16.5) highlights: a window's green clips first while white-balanced red and blue go on, and the
	 * colour matrix made that pink. From 85 % of the sensor's white on (its own levels, before the lens shading), the
	 * white-balanced colours held to the level a colour that clips has at its white, all of it at white: a window with
	 * its green clipped neutral, while no colour is ever raised and a clipping blue or red keeps its colour.
	 * (popsicle, 2026-11-26) It pulled every colour up to the brightest one's output instead: a bright blue -- blue's
	 * gain about 2x, the matrix's 1.6x, the digital gain's -- went white, pixel by pixel as the noise crossed 85 %: white
	 * dots over blue skies and screens, front and back, previews and photographs.
	 */
	if (r > knee * gains[0] || g > knee * gains[1] || b > knee * gains[2]) {
		float v[3] = { r / gains[0], g / gains[1], b / gains[2] }, w[3] = { r * p->wb[0], g * p->wb[1], b * p->wb[2] };

		for (int j = 0; j < 3; j++) {
			float t = (v[j] - knee) / (WHITE * 0.15f), s = WHITE * gains[j] * p->wb[j];

			t = t > 1 ? 1 : t;
			for (int c = 0; t > 0 && c < 3; c++) {
				w[c] -= w[c] > s ? (w[c] - s) * t : 0;
			}
		}
		for (int c = 0; c < 3; c++) {
			o[c] = p->k[c][0] * w[0] + p->k[c][1] * w[1] + p->k[c][2] * w[2];
		}
	}
	rgb[0] = curve(isp, o[0]);
	rgb[1] = curve(isp, o[1]);
	rgb[2] = curve(isp, o[2]);
}

/* the lens shading's gains at (u, v), 0 to 1 across the sensor */
static inline void
lsc_at(const struct isp *isp, float u, float v, float g[3])
{
	float gx = u * (LSC_W - 1), gy = v * (LSC_H - 1);
	int x = (int)gx, y = (int)gy;

	x = x < 0 ? 0 : x > LSC_W - 2 ? LSC_W - 2 : x;
	y = y < 0 ? 0 : y > LSC_H - 2 ? LSC_H - 2 : y;
	float fx = gx - x, fy = gy - y;

	for (int c = 0; c < 3; c++) {
		const float (*t)[LSC_W] = isp->lsc.gain[c];

		g[c] = (t[y][x] * (1 - fx) + t[y][x + 1] * fx) * (1 - fy) + (t[y + 1][x] * (1 - fx) + t[y + 1][x + 1] * fx) * fy;
	}
}

/* one line of the picture as 8-bit R, G, B */
static void
render_line(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, uint32_t width, uint32_t height,
    uint32_t row, uint8_t *rgb)
{
	uint32_t x0, y0, cw, ch, cells_w = f->width / 2, cells_h = f->height / 2;
	int r, b;
	struct pipe p;

	crop(isp, f, width, height, &x0, &y0, &cw, &ch);
	cell_places(f->bayer, &r, &b);
	pipe_init(isp, &p);
	if (isp->turned) {
		row = height - 1 - row;         /* (and each line from its end, below) */
	}
	if (cw < width && ch < height) {
		/*
		 * Magnified (the zoom): each pixel between the four cells around it. The nearest cell blown up
		 * to a square of pixels showed every cell's own colour, its noise and the colours a 2x2 cell
		 * gets wrong at an edge, as coloured dots.
		 */
		float fy = y0 + (row + 0.5f) * ch / height - 0.5f, ty, v_at;
		uint32_t cy0 = fy < 0 ? 0 : (uint32_t)fy, cy1;

		cy0 = cy0 > cells_h - 1 ? cells_h - 1 : cy0;
		cy1 = cy0 + 1 > cells_h - 1 ? cells_h - 1 : cy0 + 1;
		ty = fy < (float)cy0 ? 0 : fy - cy0;
		v_at = cells_h > 1 ? (float)cy0 / (cells_h - 1) : 0;
		const uint8_t *t0 = raw + (size_t)cy0 * 2 * f->stride, *t1 = raw + (size_t)cy1 * 2 * f->stride;
		float gains[3] = { 1, 1, 1 };
		/* (popsicle, 2026-11-25) the two lines' cells mixed first, each once: the pixels are more than the cells */
		enum { MAX_CELLS = 4096 };
		float mixed[MAX_CELLS][3];
		uint32_t first = x0 > 0 ? x0 - 1 : 0, end = x0 + cw + 2 < cells_w ? x0 + cw + 2 : cells_w;
		int g0 = -1, g1 = -1;

		for (int j = 0; j < 4; j++) {
			if (j != r && j != b) {
				g1 = g0 < 0 ? g1 : j;
				g0 = g0 < 0 ? j : g0;
			}
		}
		if (end <= first || end - first > MAX_CELLS) {
			return;
		}
		for (uint32_t cx = first; cx < end; cx++) {
			int u[4], d[4];
			float *m = mixed[cx - first];

			cell(t0, f->stride, cx, u);
			cell(t1, f->stride, cx, d);
			m[0] = u[r] + (d[r] - u[r]) * ty;
			m[1] = 0.5f * (u[g0] + u[g1] + (d[g0] + d[g1] - u[g0] - u[g1]) * ty);
			m[2] = u[b] + (d[b] - u[b]) * ty;
		}

		for (uint32_t x = 0; x < width; x++) {
			float fx = x0 + (x + 0.5f) * cw / width - 0.5f, tx, c[3];
			uint32_t cx0 = fx < 0 ? 0 : (uint32_t)fx, cx1;

			cx0 = cx0 > cells_w - 1 ? cells_w - 1 : cx0;
			cx0 = cx0 < first ? first : cx0 > end - 1 ? end - 1 : cx0;
			cx1 = cx0 + 1 > end - 1 ? end - 1 : cx0 + 1;
			tx = fx < (float)cx0 ? 0 : fx - cx0;
			for (int j = 0; j < 3; j++) {
				c[j] = mixed[cx0 - first][j] + (mixed[cx1 - first][j] - mixed[cx0 - first][j]) * tx;
			}
			if (isp->lsc.on) {
				lsc_at(isp, cells_w > 1 ? (float)cx0 / (cells_w - 1) : 0, v_at, gains);
			}
			pixel(isp, &p, c[0] * gains[0], c[1] * gains[1], c[2] * gains[2], gains, rgb +3 * (isp->turned ? width - 1 - x : x));
		}
		return;
	}
	uint32_t cy = y0 + (uint32_t)((uint64_t)row * ch / height);
	const uint8_t *top = raw + (size_t)cy * 2 * f->stride;
	uint64_t step = ((uint64_t)cw << 16) / width, at = (uint64_t)x0 << 16;
	float v_pos = cells_h > 1 ? (float)cy / (cells_h - 1) : 0, gains[3] = { 1, 1, 1 };

	for (uint32_t x = 0; x < width; x++, at += step) {
		uint32_t cx = (uint32_t)(at >> 16);
		int v[4], g = 0;

		cell(top, f->stride, cx, v);
		for (int j = 0; j < 4; j++) {
			g += j != r && j != b ? v[j] : 0;
		}
		if (isp->lsc.on) {
			lsc_at(isp, cells_w > 1 ? (float)cx / (cells_w - 1) : 0, v_pos, gains);
		}
		pixel(isp, &p, v[r] * gains[0], g * 0.5f * gains[1], v[b] * gains[2], gains, rgb +3 * (isp->turned ? width - 1 - x : x));
	}
}

/*
 * Two lines of 8-bit R, G, B as NV12 (BT.601's matrix, which CoreVideo's 420f and 420v and
 * components/camera/tools/camraw.py take): each pixel's Y (y1 NULL: the second line has none, the picture's last of an
 * odd height), each 2x2's Cb and Cr from the sum of its four. The coefficients in 1/65536ths, video
 * range's scaled to its 219 steps of luma (16 to 235) and 224 of chroma (16 to 240); every value
 * rounded to the nearest step, so that the primaries come back within one step of 0 and 255 (red's and
 * blue's cannot be exact: no 8-bit Y, Cb, Cr is both).
 */
static void
nv12_pair(const uint8_t *rgb0, const uint8_t *rgb1, uint32_t width, uint8_t *y0, uint8_t *y1, uint8_t *uv, bool video_range)
{
	static const int32_t full[9] = { 19595, 38470, 7471, -11058, -21710, 32768, 32768, -27439, -5329 };
	static const int32_t video[9] = { 16829, 33039, 6416, -9714, -19070, 28784, 28784, -24103, -4681 };
	const int32_t *k = video_range ? video : full;
	int32_t oy = (video_range ? 16 << 16 : 0) + (1 << 15);

	for (int l = 0; l < 2; l++) {
		const uint8_t *p = l ? rgb1 : rgb0;
		uint8_t *out = l ? y1 : y0;

		for (uint32_t x = 0; out != NULL && x < width; x++, p += 3) {
			out[x] = (uint8_t)((k[0] * p[0] + k[1] * p[1] + k[2] * p[2] + oy) >> 16);
		}
	}
	for (uint32_t x = 0; x < width; x += 2) {
		uint32_t x1 = x + 1 < width ? x + 1 : x;
		int32_t R = rgb0[3 * x] + rgb0[3 * x1] + rgb1[3 * x] + rgb1[3 * x1];
		int32_t G = rgb0[3 * x + 1] + rgb0[3 * x1 + 1] + rgb1[3 * x + 1] + rgb1[3 * x1 + 1];
		int32_t B = rgb0[3 * x + 2] + rgb0[3 * x1 + 2] + rgb1[3 * x + 2] + rgb1[3 * x1 + 2];
		/*
		 * (the sums are four pixels': 18 bits off, with 128 added and just under half a step to round;
		 * a tie goes down, so that chroma's -127.5, a full colour's, comes out 0 as its +127.5 does 255)
		 */
		int32_t cb = (k[3] * R + k[4] * G + k[5] * B + (128 << 18) + (1 << 17) - 1) >> 18;
		int32_t cr = (k[6] * R + k[7] * G + k[8] * B + (128 << 18) + (1 << 17) - 1) >> 18;

		uv[x] = (uint8_t)(cb < 0 ? 0 : cb > 255 ? 255 : cb);
		uv[x + 1] = (uint8_t)(cr < 0 ? 0 : cr > 255 ? 255 : cr);
	}
}

void
isp_render_nv12(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, uint8_t *y, size_t y_stride,
    uint8_t *uv, size_t uv_stride, uint32_t width, uint32_t height, uint32_t first_row, uint32_t end_row, bool video_range)
{
	uint8_t line[2][3 * 8192];

	if (width > 8192) {
		return;
	}
	for (uint32_t row = first_row & ~1u; row < end_row && row < height; row += 2) {
		bool second = row + 1 < height;

		render_line(isp, f, raw, width, height, row, line[0]);
		render_line(isp, f, raw, width, height, second ? row + 1 : row, line[1]);
		nv12_pair(line[0], line[1], width, y + (size_t)row * y_stride, second ? y + (size_t)(row + 1) * y_stride : NULL,
		    uv + (size_t)(row / 2) * uv_stride, video_range);
	}
}

void
isp_cells_for(const struct isp *isp, const struct hakios_camera_frame *f, uint32_t width, uint32_t height, struct isp_cells *c)
{
	uint32_t cw, ch, across, down;

	crop(isp, f, width, height, &c->x0, &c->y0, &cw, &ch);
	across = width ? cw / (2 * width) : 1;
	down = height ? ch / (2 * height) : 1;
	c->skip = across < down ? across : down;
	c->skip = c->skip < 1 ? 1 : c->skip;
	c->width = cw / c->skip & ~1u;
	c->height = ch / c->skip & ~1u;
}

/* a line of cells: R, G and B as 8 bits, in the picture's order */
static void
cells_line(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, const struct isp_cells *part,
    const struct pipe *p, const int place[4], uint32_t row, float *v[3], float *g[3], uint8_t *rgb[3])
{
	const uint32_t n = part->width, cells_w = f->width / 2, cells_h = f->height / 2, cy = part->y0 + row * part->skip;
	const uint8_t *top = raw + (size_t)cy * 2 * f->stride;
	const float knee = WHITE * 0.85f;

	for (uint32_t x = 0; x < n; x++) {
		int c[4];

		cell(top, f->stride, part->x0 + x * part->skip, c);
		v[0][x] = (float)c[place[0]];
		v[1][x] = (float)(c[place[1]] + c[place[2]]) * 0.5f;
		v[2][x] = (float)c[place[3]];
	}
	if (isp->lsc.on) {
		/* (the grid's two lines mixed once, then a straight run between each two of its points) */
		float gy = (cells_h > 1 ? (float)cy / (cells_h - 1) : 0) * (LSC_H - 1);
		int y = (int)gy > LSC_H - 2 ? LSC_H - 2 : (int)gy;
		const float scale = cells_w > 1 ? (float)(LSC_W - 1) / (cells_w - 1) : 0;

		for (int c = 0; c < 3; c++) {
			float at[LSC_W];
			uint32_t x = 0;

			for (int i = 0; i < LSC_W; i++) {
				at[i] = isp->lsc.gain[c][y][i] + (gy - y) * (isp->lsc.gain[c][y + 1][i] - isp->lsc.gain[c][y][i]);
			}
			for (int i = 0; i < LSC_W - 1 && x < n; i++) {
				uint32_t end = x;

				while (end < n && (i == LSC_W - 2 || (float)(part->x0 + end * part->skip) * scale < (float)(i + 1))) {
					end++;
				}
				const float slope = (at[i + 1] - at[i]) * scale * part->skip, base = at[i] + (at[i + 1] - at[i]) *
				    (part->x0 * scale - i);

				for (uint32_t k = x; k < end; k++) {
					g[c][k] = base + slope * (float)k;
				}
				x = end;
			}
		}
	} else {
		for (uint32_t x = 0; x < n; x++) {
			g[0][x] = g[1][x] = g[2][x] = 1;
		}
	}

	int bright = 0;

	for (uint32_t x = 0; x < n; x++) {
		bright |= (v[0][x] > knee) | (v[1][x] > knee) | (v[2][x] > knee);
		v[0][x] *= g[0][x];
		v[1][x] *= g[1][x];
		v[2][x] *= g[2][x];
	}
	for (uint32_t x = 0; x < n; x++) {
		const uint32_t to = isp->turned ? n - 1 - x : x;

		if (bright && (v[0][x] > knee * g[0][x] || v[1][x] > knee * g[1][x] || v[2][x] > knee * g[2][x])) {
			const float gains[3] = { g[0][x], g[1][x], g[2][x] };
			uint8_t o[3];

			pixel(isp, p, v[0][x], v[1][x], v[2][x], gains, o);
			rgb[0][to] = o[0];
			rgb[1][to] = o[1];
			rgb[2][to] = o[2];
			continue;
		}
		for (int c = 0; c < 3; c++) {
			rgb[c][to] = curve(isp, p->m[c][0] * v[0][x] + p->m[c][1] * v[1][x] + p->m[c][2] * v[2][x]);
		}
	}
}

bool
isp_render_cells(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, const struct isp_cells *part,
    uint8_t *y, size_t y_stride, uint8_t *uv, size_t uv_stride, uint32_t first_row, uint32_t end_row, bool video_range)
{
	const uint32_t n = part->width;
	const int32_t k0 = video_range ? 16829 : 19595, k1 = video_range ? 33039 : 38470, k2 = video_range ? 6416 : 7471,
	    k3 = video_range ? -9714 : -11058, k4 = video_range ? -19070 : -21710, k5 = video_range ? 28784 : 32768, k6 = k5,
	    k7 = video_range ? -24103 : -27439, k8 = video_range ? -4681 : -5329, oy = (video_range ? 16 << 16 : 0) + (1 << 15);
	float *floats, *v[3], *g[3];
	uint8_t *bytes, *rgb[2][3];
	int r, b, place[4] = { 0, -1, -1, 0 };
	struct pipe p;

	if (n < 2 || (n & 1) || (part->height & 1) || part->skip < 1 || part->x0 + (uint64_t)n * part->skip > f->width / 2 ||
	    part->y0 + (uint64_t)part->height * part->skip > f->height / 2) {
		return false;
	}
	floats = malloc(sizeof(float) * 6 * n);
	bytes = malloc(6 * (size_t)n);
	if (floats == NULL || bytes == NULL) {
		free(floats);
		free(bytes);
		return false;
	}
	for (int c = 0; c < 3; c++) {
		v[c] = floats + (size_t)c * n;
		g[c] = floats + (size_t)(c + 3) * n;
		rgb[0][c] = bytes + (size_t)c * n;
		rgb[1][c] = bytes + (size_t)(c + 3) * n;
	}
	cell_places(f->bayer, &r, &b);
	place[0] = r;
	place[3] = b;
	for (int j = 0; j < 4; j++) {
		if (j != r && j != b) {
			place[place[1] < 0 ? 1 : 2] = j;
		}
	}
	pipe_init(isp, &p);
	for (uint32_t row = first_row & ~1u; row < end_row && row < part->height; row += 2) {
		for (uint32_t l = 0; l < 2; l++) {
			uint8_t *out = y + (size_t)(row + l) * y_stride;
			const uint8_t *R = rgb[l][0], *G = rgb[l][1], *B = rgb[l][2];

			cells_line(isp, f, raw, part, &p, place, isp->turned ? part->height - 1 - row - l : row + l, v, g, rgb[l]);
			for (uint32_t x = 0; x < n; x++) {
				out[x] = (uint8_t)((k0 * R[x] + k1 * G[x] + k2 * B[x] + oy) >> 16);
			}
		}
		uint8_t *out = uv + (size_t)(row / 2) * uv_stride;

		for (uint32_t x = 0; x < n; x += 2) {
			/* (nv12_pair()'s rounding) */
			int32_t R = rgb[0][0][x] + rgb[0][0][x + 1] + rgb[1][0][x] + rgb[1][0][x + 1];
			int32_t G = rgb[0][1][x] + rgb[0][1][x + 1] + rgb[1][1][x] + rgb[1][1][x + 1];
			int32_t B = rgb[0][2][x] + rgb[0][2][x + 1] + rgb[1][2][x] + rgb[1][2][x + 1];
			int32_t cb = (k3 * R + k4 * G + k5 * B + (128 << 18) + (1 << 17) - 1) >> 18;
			int32_t cr = (k6 * R + k7 * G + k8 * B + (128 << 18) + (1 << 17) - 1) >> 18;

			out[x] = (uint8_t)(cb < 0 ? 0 : cb > 255 ? 255 : cb);
			out[x + 1] = (uint8_t)(cr < 0 ? 0 : cr > 255 ? 255 : cr);
		}
	}
	free(floats);
	free(bytes);
	return true;
}

/* (2026-12-01) isp_render_nv12()'s picture made on the GPU (src/gpu_isp.h): the kernel's arguments for this frame */
void
isp_gpu_params(const struct isp *isp, const struct hakios_camera_frame *f, uint32_t width, uint32_t height, bool video_range,
    struct gisp_params *P)
{
	struct pipe p;
	int r, b, g0 = -1, g1 = -1;

	memset(P, 0, sizeof(*P));
	P->width = width;
	P->height = height;
	P->gw = (width + 3) / 4;
	P->n = P->gw * ((height + 1) / 2);
	crop(isp, f, width, height, &P->x0, &P->y0, &P->cw, &P->ch);
	P->cells_w = f->width / 2;
	P->cells_h = f->height / 2;
	P->stride = f->stride;
	P->raw_off = f->header_bytes;
	cell_places(f->bayer, &r, &b);
	for (int j = 0; j < 4; j++) {
		if (j != r && j != b) {
			g1 = g0 < 0 ? g1 : j;
			g0 = g0 < 0 ? j : g0;
		}
	}
	P->r = (uint32_t)r;
	P->b = (uint32_t)b;
	P->g0 = (uint32_t)g0;
	P->g1 = (uint32_t)g1;
	P->magnified = P->cw < width && P->ch < height;
	P->turned = isp->turned;
	P->video_range = video_range;
	P->lsc_on = isp->lsc.on;
	pipe_init(isp, &p);
	P->identity = p.identity;
	P->y_stride = P->gw * 4;
	P->uv_off = P->y_stride * height;
	for (int i = 0; i < 9; i++) {
		P->m[i] = p.m[i / 3][i % 3];
		P->k[i] = p.k[i / 3][i % 3];
	}
	for (int c = 0; c < 3; c++) {
		P->wb[c] = p.wb[c];
	}
	P->knee = WHITE * 0.85f;
	P->white15 = WHITE * 0.15f;
	P->white = WHITE;
	memcpy(P->lsc, isp->lsc.gain, sizeof(P->lsc));
	memcpy(P->gamma, isp->gamma, sizeof(P->gamma));
}

void
isp_render_bgra(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, uint8_t *out, size_t stride,
    uint32_t width, uint32_t height, uint32_t first_row, uint32_t end_row)
{
	uint8_t line[3 * 8192];

	if (width > 8192) {
		return;
	}
	for (uint32_t row = first_row; row < end_row && row < height; row++) {
		uint8_t *o = out + (size_t)row * stride;

		render_line(isp, f, raw, width, height, row, line);
		for (uint32_t x = 0; x < width; x++) {
			o[4 * x] = line[3 * x + 2];
			o[4 * x + 1] = line[3 * x + 1];
			o[4 * x + 2] = line[3 * x];
			o[4 * x + 3] = 255;
		}
	}
}

/* ---- every pixel: bilinear demosaic -------------------------------------------------------------------- */

/* the colour of each site of a 2x2 cell (0 R, 1 G, 2 B), position y * 2 + x */
static void
cfa(uint32_t bayer, int colour[4])
{
	int r, b;

	cell_places(bayer, &r, &b);
	for (int i = 0; i < 4; i++) {
		colour[i] = i == r ? 0 : i == b ? 2 : 1;
	}
}

/* line y of the frame as values above black (y clamped into the frame) */
static void
unpack_line(const struct hakios_camera_frame *f, const uint8_t *raw, int y, int *out)
{
	y = y < 0 ? 0 : y >= (int)f->height ? (int)f->height - 1 : y;
	const uint8_t *line = raw + (size_t)y * f->stride;

	for (uint32_t x = 0; x + 3 < f->width + 3 && x < f->width; x += 4) {
		const uint8_t *g = line + (x >> 2) * 5;

		for (int i = 0; i < 4 && x + i < f->width; i++) {
			int v = (g[i] << 2 | (g[4] >> (i * 2) & 3)) - (int)f->black;

			out[x + i] = v < 0 ? 0 : v;
		}
	}
}

/* one line (y) at full size as 8-bit R, G, B, from the lines y - 1, y, y + 1 (l[0..2]) */
static void
full_line(const struct isp *isp, const struct hakios_camera_frame *f, const int *const l[3], uint32_t y, const int colour[4],
    const struct pipe *p, uint8_t *rgb)
{
	int w = (int)f->width;
	float v_pos = f->height > 1 ? (float)y / (f->height - 1) : 0, gains[3] = { 1, 1, 1 };

	for (int x = 0; x < w; x++) {
		float sum[3] = { 0, 0, 0 };
		int n[3] = { 0, 0, 0 };

		/* each colour: its own value where the site has it, else the mean of its sites in the 3x3 around */
		for (int dy = -1; dy <= 1; dy++) {
			const int *line = l[dy + 1];
			int yy = (int)y + dy;

			yy = yy < 0 ? 0 : yy >= (int)f->height ? (int)f->height - 1 : yy;
			for (int dx = -1; dx <= 1; dx++) {
				int xx = x + dx < 0 ? 0 : x + dx >= w ? w - 1 : x + dx;
				int c = colour[(yy & 1) * 2 + (xx & 1)];

				if (dx == 0 && dy == 0) {
					sum[c] = (float)line[xx] * 64;          /* (its own value wins over the neighbours') */
					n[c] = 64;
				} else if (n[c] < 64) {
					sum[c] += (float)line[xx];
					n[c]++;
				}
			}
		}
		if (isp->lsc.on) {
			lsc_at(isp, w > 1 ? (float)x / (w - 1) : 0, v_pos, gains);
		}
		pixel(isp, p, sum[0] / (n[0] ? n[0] : 1) * gains[0], sum[1] / (n[1] ? n[1] : 1) * gains[1],
		    sum[2] / (n[2] ? n[2] : 1) * gains[2], gains, rgb + 3 * x);
	}
}

void
isp_render_full_nv12(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, uint8_t *y, size_t y_stride,
    uint8_t *uv, size_t uv_stride, uint32_t first_row, uint32_t end_row, bool video_range)
{
	uint32_t width = f->width;
	int colour[4];
	struct pipe p;
	/* (this call's own lines, given back at its end: see isp_render_still_nv12()) */
	int *lines[4], *unpacked = isp_frame_readable(f) ? malloc(sizeof(int) * 4 * (size_t)width) : NULL;
	uint8_t *rgb[2], *made = unpacked != NULL ? malloc(3 * 2 * (size_t)width) : NULL;

	if (made == NULL) {
		free(unpacked);
		return;
	}
	for (int i = 0; i < 4; i++) {
		lines[i] = unpacked + (size_t)i * width;
	}
	rgb[0] = made;
	rgb[1] = made + 3 * (size_t)width;
	cfa(f->bayer, colour);
	pipe_init(isp, &p);
	for (uint32_t row = first_row & ~1u; row < end_row && row < f->height; row += 2) {
		for (int i = 0; i < 4; i++) {
			unpack_line(f, raw, (int)row - 1 + i, lines[i]);
		}
		const int *const above[3] = { lines[0], lines[1], lines[2] }, *const below[3] = { lines[1], lines[2], lines[3] };

		bool second = row + 1 < f->height;

		full_line(isp, f, above, row, colour, &p, rgb[0]);
		full_line(isp, f, below, second ? row + 1 : row, colour, &p, rgb[1]);
		nv12_pair(rgb[0], rgb[1], width, y + (size_t)row * y_stride, second ? y + (size_t)(row + 1) * y_stride : NULL,
		    uv + (size_t)(row / 2) * uv_stride, video_range);
	}
	free(made);
	free(unpacked);
}

/* one line (y) of the sensor demosaiced, as 8-bit R, G, B (the unpacked lines around it in the call's l) */
static void
demosaic_row(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, uint32_t row, const int colour[4],
    const struct pipe *p, int *const l[3], uint8_t *rgb)
{
	for (int i = 0; i < 3; i++) {
		unpack_line(f, raw, (int)row - 1 + i, l[i]);
	}
	full_line(isp, f, (const int *const *)l, row, colour, p, rgb);
}

void
isp_render_still_nv12(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, uint8_t *y, size_t y_stride,
    uint8_t *uv, size_t uv_stride, uint32_t width, uint32_t height, uint32_t first_row, uint32_t end_row, bool video_range)
{
	uint32_t x0, y0, cw, ch, fw = f->width;
	int colour[4];
	struct pipe p;
	int32_t cached[2] = { -1, -1 };
	/*
	 * The lines this call works in, its own and given back at its end. They were kept from call to call in
	 * the thread, but the calls come on dispatch's worker threads, which come and go: each thread that ended
	 * left its 96 KB behind, a photograph's pieces at a time. Two allocations of a call are nothing beside
	 * the demosaic of its rows.
	 */
	int *lines[3], *unpacked = isp_frame_readable(f) && width > 0 ? malloc(sizeof(int) * 3 * (size_t)fw) : NULL;
	uint8_t *rows[2], *out[2], *made = unpacked != NULL ? malloc(3 * 2 * ((size_t)fw + width)) : NULL;

	if (made == NULL) {
		free(unpacked);
		return;
	}
	for (int i = 0; i < 3; i++) {
		lines[i] = unpacked + (size_t)i * fw;
	}
	rows[0] = made;
	rows[1] = made + 3 * (size_t)fw;
	out[0] = made + 3 * 2 * (size_t)fw;
	out[1] = out[0] + 3 * (size_t)width;
	crop(isp, f, width, height, &x0, &y0, &cw, &ch);
	cfa(f->bayer, colour);
	pipe_init(isp, &p);
	float sx_step = 2.0f * cw / width, sy_step = 2.0f * ch / height;

	for (uint32_t row = first_row & ~1u; row < end_row && row < height; row += 2) {
		for (int k = 0; k < 2; k++) {
			uint32_t r = row + k < height ? row + k : row, at = isp->turned ? height - 1 - r : r;
			float sy = 2.0f * y0 + (at + 0.5f) * sy_step - 0.5f, ty;
			uint32_t sy0 = sy < 0 ? 0 : (uint32_t)sy, sy1, slot[2];

			sy0 = sy0 > f->height - 1 ? f->height - 1 : sy0;
			sy1 = sy0 + 1 > f->height - 1 ? f->height - 1 : sy0 + 1;
			ty = sy < (float)sy0 ? 0 : sy - sy0;
			/* the two lines of the sensor it is between, demosaiced (kept from the line before where they are the same) */
			for (int n = 0; n < 2; n++) {
				uint32_t want = n ? sy1 : sy0;

				if (cached[0] == (int32_t)want || cached[1] == (int32_t)want) {
					slot[n] = cached[0] == (int32_t)want ? 0 : 1;
					continue;
				}
				/* (into the slot the other line does not need: sy0's for sy1, and sy1's kept for sy0) */
				slot[n] = n == 1 ? slot[0] ^ 1 : cached[0] == (int32_t)sy1 ? 1 : 0;
				demosaic_row(isp, f, raw, want, colour, &p, lines, rows[slot[n]]);
				cached[slot[n]] = (int32_t)want;
			}
			const uint8_t *a = rows[slot[0]], *b = rows[slot[1]];
			uint8_t *o = out[k];

			for (uint32_t x = 0; x < width; x++) {
				float sx = 2.0f * x0 + (x + 0.5f) * sx_step - 0.5f, tx;
				uint32_t sx0 = sx < 0 ? 0 : (uint32_t)sx, sx1;

				sx0 = sx0 > fw - 1 ? fw - 1 : sx0;
				sx1 = sx0 + 1 > fw - 1 ? fw - 1 : sx0 + 1;
				tx = sx < (float)sx0 ? 0 : sx - sx0;
				uint8_t *px = o + 3 * (isp->turned ? width - 1 - x : x);

				for (int c = 0; c < 3; c++) {
					float top = a[3 * sx0 + c] + tx * (a[3 * sx1 + c] - a[3 * sx0 + c]);
					float bottom = b[3 * sx0 + c] + tx * (b[3 * sx1 + c] - b[3 * sx0 + c]);

					px[c] = (uint8_t)(top + ty * (bottom - top) + 0.5f);
				}
			}
		}
		bool second = row + 1 < height;

		nv12_pair(out[0], out[1], width, y + (size_t)row * y_stride, second ? y + (size_t)(row + 1) * y_stride : NULL,
		    uv + (size_t)(row / 2) * uv_stride, video_range);
	}
	free(made);
	free(unpacked);
}

/* ---- lens shading from a flat field --------------------------------------------------------------------- */

bool
isp_lsc_from_flat(struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, float *min_ratio)
{
	uint32_t cells_w = f->width / 2, cells_h = f->height / 2, half_w = cells_w / (LSC_W - 1) / 2, half_h = cells_h / (LSC_H - 1) / 2;
	float level[3][LSC_H][LSC_W], top[3] = { 0, 0, 0 };
	uint32_t clipped = 0, seen = 0;
	int r, b;

	cell_places(f->bayer, &r, &b);
	for (int gy = 0; gy < LSC_H; gy++) {
		for (int gx = 0; gx < LSC_W; gx++) {
			int cx0 = (int)((uint64_t)gx * (cells_w - 1) / (LSC_W - 1)) - (int)half_w;
			int cy0 = (int)((uint64_t)gy * (cells_h - 1) / (LSC_H - 1)) - (int)half_h;
			double sum[3] = { 0, 0, 0 };
			uint32_t n = 0;

			for (int cy = cy0; cy <= cy0 + 2 * (int)half_h; cy += 2) {
				for (int cx = cx0; cx <= cx0 + 2 * (int)half_w; cx += 2) {
					int v[4];

					if (cx < 0 || cy < 0 || cx >= (int)cells_w || cy >= (int)cells_h) {
						continue;
					}
					cell(raw + (size_t)cy * 2 * f->stride, f->stride, (uint32_t)cx, v);
					sum[0] += v[r];
					sum[2] += v[b];
					for (int j = 0; j < 4; j++) {
						sum[1] += j != r && j != b ? v[j] / 2.0 : 0;
						clipped += v[j] > WHITE - 30;
					}
					seen += 4;
					n++;
				}
			}
			for (int c = 0; c < 3; c++) {
				level[c][gy][gx] = n ? (float)(sum[c] / n) : 0;
				top[c] = level[c][gy][gx] > top[c] ? level[c][gy][gx] : top[c];
			}
		}
	}
	/* bright enough to tell shading from noise, and not clipped anywhere that counts */
	if (top[1] < 100 || clipped * 1000 > seen) {
		return false;
	}
	float darkest = 1;

	for (int c = 0; c < 3; c++) {
		for (int gy = 0; gy < LSC_H; gy++) {
			for (int gx = 0; gx < LSC_W; gx++) {
				float l = level[c][gy][gx] > 1 ? level[c][gy][gx] : 1;

				isp->lsc.gain[c][gy][gx] = top[c] / l;
				if (c == 1 && l / top[c] < darkest) {
					darkest = l / top[c];
				}
			}
		}
	}
	isp->lsc.on = true;
	if (min_ratio != NULL) {
		*min_ratio = darkest;
	}
	return true;
}

/* one module's part of a tuning file (components/camera/tools/camtuning.py): its ranges, and where each range's values are */
static bool
tune_set(const uint8_t **p, const uint8_t *end, struct isp_tune_set *set, size_t floats)
{
	uint32_t n;

	if (end - *p < 4) {
		return false;
	}
	memcpy(&n, *p, 4);
	*p += 4;
	if (n == 0 || n > TUNE_LIGHTS) {
		return false;
	}
	set->lights = n;
	for (uint32_t i = 0; i < n; i++) {
		if (end - *p < 12) {
			return false;
		}
		memcpy(&set->light[i].lux_from, *p, 4);
		memcpy(&set->light[i].lux_to, *p + 4, 4);
		memcpy(&set->light[i].ccts, *p + 8, 4);
		*p += 12;
		if (set->light[i].ccts == 0 || set->light[i].ccts > TUNE_CCTS) {
			return false;
		}
		for (uint32_t j = 0; j < set->light[i].ccts; j++) {
			if ((size_t)(end - *p) < (2 + floats) * 4) {
				return false;
			}
			memcpy(&set->light[i].cct_from[j], *p, 4);
			memcpy(&set->light[i].cct_to[j], *p + 4, 4);
			set->light[i].v[j] = (const float *)(const void *)(*p + 8);     /* (every field is 4 bytes) */
			*p += (2 + floats) * 4;
		}
	}
	return true;
}

bool
isp_load_tuning(struct isp *isp, const char *path)
{
	struct isp_tuning *t = calloc(1, sizeof(*t));
	int fd = open(path, O_RDONLY);
	struct stat st;
	const uint8_t *p, *end;
	bool good = false;

	if (isp->tuning != NULL) {
		free(isp->tuning->file);
		free(isp->tuning);
		isp->tuning = NULL;
	}
	if (t != NULL && fd >= 0 && fstat(fd, &st) == 0 && st.st_size > 8 && st.st_size < (16 << 20) &&
	    (t->file = malloc((size_t)st.st_size)) != NULL && read(fd, t->file, (size_t)st.st_size) == st.st_size) {
		p = t->file;
		end = p + st.st_size;
		good = memcmp(p, "RWCISP02", 8) == 0;
		p += 8;
		good = good && tune_set(&p, end, &t->ccm, 9) && tune_set(&p, end, &t->lsc, 4 * LSC_W * LSC_H) && end - p >= 4;
		if (good) {
			memcpy(&t->refs, p, 4);
			p += 4;
			good = t->refs <= 16 && (size_t)(end - p) >= t->refs * 12;
		}
		if (good) {
			memcpy(t->ref, p, t->refs * 12);
		}
	}
	if (fd >= 0) {
		close(fd);
	}
	if (!good) {
		if (t != NULL) {
			free(t->file);
		}
		free(t);
		return false;
	}
	isp->tuning = t;
	return true;
}

/*
 * Where x falls among ascending ranges [from[i], to[i]]: in one (a = b), or between two (a, b and how
 * far from a's end to b's start, 0 to 1); before the first, the first; after the last, the last.
 */
static void
pick(const float *from, const float *to, uint32_t n, float x, uint32_t *a, uint32_t *b, float *t)
{
	*a = *b = n - 1;
	*t = 0;
	for (uint32_t i = 0; i < n; i++) {
		if (x <= to[i]) {
			*a = *b = i;
			if (i > 0 && x < from[i]) {
				*a = i - 1;
				*t = (x - to[i - 1]) / (from[i] - to[i - 1]);
			}
			return;
		}
	}
}

/* a module's values for this light and temperature: those of the ranges they fall in, or between */
static void
tune_blend(const struct isp_tune_set *set, float lux_index, float cct, size_t floats, float *out)
{
	float from[TUNE_LIGHTS], to[TUNE_LIGHTS], tl;
	uint32_t la, lb;

	for (uint32_t i = 0; i < set->lights; i++) {
		from[i] = set->light[i].lux_from;
		to[i] = set->light[i].lux_to;
	}
	pick(from, to, set->lights, lux_index, &la, &lb, &tl);
	memset(out, 0, floats * sizeof(float));
	for (int k = 0; k < 2; k++) {
		uint32_t l = k ? lb : la, ca, cb;
		float w = k ? tl : 1 - tl, tc;

		if (w == 0) {
			continue;
		}
		pick(set->light[l].cct_from, set->light[l].cct_to, set->light[l].ccts, cct, &ca, &cb, &tc);
		for (size_t i = 0; i < floats; i++) {
			out[i] += w * ((1 - tc) * set->light[l].v[ca][i] + tc * set->light[l].v[cb][i]);
		}
	}
}

void
isp_tune(struct isp *isp, float lux_index, float cct)
{
	const struct isp_tuning *t = isp->tuning;
	float m[9], g[4 * LSC_H * LSC_W];
	const int grid = LSC_H * LSC_W;

	if (t == NULL) {
		return;
	}
	tune_blend(&t->ccm, lux_index, cct, 9, m);
	isp_set_ccm(isp, m);
	tune_blend(&t->lsc, lux_index, cct, 4 * (size_t)grid, g);
	for (int gy = 0; gy < LSC_H; gy++) {
		for (int gx = 0; gx < LSC_W; gx++) {
			int at = gy * LSC_W + gx;

			isp->lsc.gain[0][gy][gx] = g[at];
			isp->lsc.gain[1][gy][gx] = (g[grid + at] + g[2 * grid + at]) / 2;
			isp->lsc.gain[2][gy][gx] = g[3 * grid + at];
		}
	}
	if (isp->lsc_part > 0 && isp->lsc_part < 0.99f) {
		/* a mode that reads the middle lines only: the grid is laid over the frame, so the middle of it */
		struct isp_lsc whole = isp->lsc;

		for (int gy = 0; gy < LSC_H; gy++) {
			float at = (0.5f + ((float)gy / (LSC_H - 1) - 0.5f) * isp->lsc_part) * (LSC_H - 1);
			int y = (int)at > LSC_H - 2 ? LSC_H - 2 : (int)at;

			for (int i = 0; i < 3 * LSC_W; i++) {
				int k = i / LSC_W, x = i % LSC_W;

				isp->lsc.gain[k][gy][x] = whole.gain[k][y][x] + (at - y) * (whole.gain[k][y + 1][x] - whole.gain[k][y][x]);
			}
		}
	}
	isp->lsc.on = true;
}

/* ---- a made picture finished (camera_isp.h) ------------------------------------------------------------- */

void
isp_contrast(struct isp *isp, float amount)
{
	for (int i = 0; i < 4096; i++) {
		double v = i >= LUT_WHITE ? 1 : (double)i / LUT_WHITE;

		v = v <= 0.0031308 ? 12.92 * v : 1.055 * pow(v, 1 / 2.4) - 0.055;
		v += amount * (v * v * (3 - 2 * v) - v);
		isp->gamma[i] = (uint8_t)(v * 255 + 0.5);
	}
}

void
isp_finish_for(const struct isp *isp, const struct hakios_camera_frame *f, struct isp_finish *j)
{
	float gain = (f->gain_unity ? (float)f->gain / f->gain_unity : 1) * isp->digital;

	j->dark = isp->dark && gain >= 8;       /* (only where the camera has nearly run out of light) */

	/* (the noise in a picture goes with the root of the gain: about 2 steps at 1x, 9 at 16x) */
	gain = gain < 1 ? 1 : gain > 40 ? 40 : gain;
	j->noise = 2.2f * sqrtf(gain);
	j->noise = j->noise > 10 ? 10 : j->noise;
	j->sharpen = gain < 2 ? 0.7f : gain < 8 ? 0.55f : 0.35f;
}

/* where an output line (or pixel) lies in the source: the first of three taps and their weights in 1/256ths, 256 in all */
static void
taps(uint32_t at, uint32_t out, uint32_t in, int *first, int w[3])
{
	float r = (float)in / out, c = (at + 0.5f) * r - 0.5f, half = r > 1 ? r : 1, sum = 0, v[3];
	int mid = (int)floorf(c + 0.5f);

	for (int i = 0; i < 3; i++) {
		float d = fabsf(mid - 1 + i - c);

		v[i] = d < half ? half - d : 0;
		sum += v[i];
	}
	w[0] = (int)(v[0] / sum * 256 + 0.5f);
	w[2] = (int)(v[2] / sum * 256 + 0.5f);
	w[1] = 256 - w[0] - w[2];
	*first = mid - 1;
}

static inline int
within(int v, int n)
{
	return v < 0 ? 0 : v >= n ? n - 1 : v;
}

struct tap { int at[3], w[3]; };

/* one line of the picture, `step' bytes a sample (1: Y; 2: CbCr pairs), before it is finished */
static void
scaled_line(const uint8_t *src, size_t stride, uint32_t sw, uint32_t sh, uint32_t width, uint32_t height, int row, const struct tap *t,
    int step, uint16_t *mixed, uint8_t *out)
{
	int first, w[3];
	const uint8_t *l[3];

	row = within(row, (int)height);
	taps((uint32_t)row, height, sh, &first, w);
	for (int i = 0; i < 3; i++) {
		l[i] = src + (size_t)within(first + i, (int)sh) * stride;
	}
	if (sw == width && sh == height) {
		memcpy(out, l[1], (size_t)width * (size_t)step);
		return;
	}
	for (uint32_t x = 0; x < sw * (uint32_t)step; x++) {
		mixed[x] = (uint16_t)(w[0] * l[0][x] + w[1] * l[1][x] + w[2] * l[2][x]);
	}
	for (uint32_t x = 0; x < width; x++) {
		for (int c = 0; c < step; c++) {
			out[x * (uint32_t)step + (uint32_t)c] = (uint8_t)(((uint32_t)t[x].w[0] * mixed[t[x].at[0] + c] +
			    (uint32_t)t[x].w[1] * mixed[t[x].at[1] + c] + (uint32_t)t[x].w[2] * mixed[t[x].at[2] + c] + 32768) >> 16);
		}
	}
}

static void
taps_across(struct tap *t, uint32_t width, uint32_t sw, int step)
{
	for (uint32_t x = 0; x < width; x++) {
		int first;

		taps(x, width, sw, &first, t[x].w);
		for (int i = 0; i < 3; i++) {
			t[x].at[i] = within(first + i, (int)sw) * step;
		}
	}
}

void
isp_finish_nv12(const struct isp_finish *j, uint8_t *y, size_t y_stride, uint8_t *uv, size_t uv_stride, uint32_t first_row,
    uint32_t end_row)
{
	const uint32_t W = j->width, H = j->height, cw = (W + 1) / 2, ch = (H + 1) / 2, csw = (j->sw + 1) / 2, csh = (j->sh + 1) / 2;
	const uint32_t most = W > j->sw ? W : j->sw;
	struct tap *t = malloc(sizeof(*t) * (W + 1));
	uint16_t *mixed = malloc(sizeof(*mixed) * (most + 2));
	uint8_t *ring = malloc((size_t)5 * (W + 2));
	int16_t shape[511];             /* by how much a pixel differs from those around it: how much of that is kept */
	const uint8_t *l[5];

	first_row &= ~1u;
	end_row = end_row > H ? H : end_row;
	if (t == NULL || mixed == NULL || ring == NULL || W < 4 || H < 4 || j->sw < 4 || j->sh < 4) {
		goto out;
	}
	for (int d = -255; d <= 255; d++) {
		/* (below the noise nearly nothing, above it all and the sharpening; a strong edge gets no halo) */
		float a = fabsf((float)d), n = j->noise * 1.3f, keep = a * a / (a * a + n * n + 0.01f);
		float more = j->sharpen * keep * keep * a;

		more = more > 14 ? 14 : more;
		a = a * (0.25f + 0.75f * keep) + more;
		shape[d + 255] = (int16_t)(d < 0 ? -(int)(a + 0.5f) : (int)(a + 0.5f));
	}
	taps_across(t, W, j->sw, 1);
	for (int64_t row = first_row; row < (int64_t)end_row; row++) {
		for (int i = 0; i < 3; i++) {
			int64_t r = row - 1 + i;
			uint8_t *at = ring + (size_t)((r + 3) % 3) * (W + 2);

			if (i == 2 || row == first_row) {
				scaled_line(j->y, j->y_stride, j->sw, j->sh, W, H, (int)r, t, 1, mixed, at);
			}
			l[i] = at;
		}
		uint8_t *o = y + (size_t)row * y_stride;

		for (uint32_t x = 0; x < W; x++) {
			uint32_t a = x > 0 ? x - 1 : 0, b = x + 1 < W ? x + 1 : x;
			int round = (l[0][a] + 2 * l[0][x] + l[0][b] + 2 * l[1][a] + 4 * l[1][x] + 2 * l[1][b] + l[2][a] + 2 * l[2][x] + l[2][b] +
			    8) >> 4;
			int v = round + shape[l[1][x] - round + 255];

			o[x] = (uint8_t)(v < 0 ? 0 : v > 255 ? 255 : v);
		}
	}
	/* the chroma: nine of the 5x5 around, those of nearly the same colour */
	taps_across(t, cw, csw, 2);
	const int near = (int)(6 + 2.0f * j->noise);
	int keep[256];                  /* the part of a pixel's colour that is kept, of 256: a fifth in black, all from 48 on */

	for (int i = 0; i < 256; i++) {
		keep[i] = !j->dark || i >= 48 ? 256 : i <= 12 ? 51 : 51 + (i - 12) * 205 / 36;
	}

	for (int64_t row = first_row / 2; row < (int64_t)((end_row + 1) / 2); row++) {
		for (int i = 0; i < 5; i++) {
			int64_t r = row - 2 + i;
			uint8_t *at = ring + (size_t)((r + 5) % 5) * (W + 2);

			if (i == 4 || row == first_row / 2) {
				scaled_line(j->uv, j->uv_stride, csw, csh, cw, ch, (int)r, t, 2, mixed, at);
			}
			l[i] = at;
		}
		uint8_t *o = uv + (size_t)row * uv_stride;
		const uint32_t at_y = (uint32_t)((uint64_t)row * j->sh / ch);
		const uint8_t *y0 = j->y + (size_t)(at_y < j->sh ? at_y : j->sh - 1) * j->y_stride;
		const uint8_t *y1 = j->y + (size_t)(at_y + 1 < j->sh ? at_y + 1 : j->sh - 1) * j->y_stride;

		for (uint32_t x = 0; x < cw; x++) {
			int u = l[2][2 * x], v = l[2][2 * x + 1], su = 0, sv = 0, n = 0;
			uint32_t across[3] = { x >= 2 ? x - 2 : 0, x, x + 2 < cw ? x + 2 : cw - 1 };

			for (int dy = 0; dy < 5; dy += 2) {
				for (int dx = 0; dx < 3; dx++) {
					int a = l[dy][2 * across[dx]], b = l[dy][2 * across[dx] + 1];
					int same = abs(a - u) + abs(b - v) <= near;

					su += same * a;
					sv += same * b;
					n += same;
				}
			}
			su = (su + n / 2) / n;
			sv = (sv + n / 2) / n;
			if (j->dark) {
				uint32_t a = (uint32_t)((uint64_t)x * j->sw / cw), b;

				a = a < j->sw ? a : j->sw - 1;
				b = a + 1 < j->sw ? a + 1 : a;
				int k = keep[(y0[a] + y0[b] + y1[a] + y1[b] + 2) / 4];

				su = 128 + (su - 128) * k / 256;
				sv = 128 + (sv - 128) * k / 256;
			}
			o[2 * x] = (uint8_t)su;
			o[2 * x + 1] = (uint8_t)sv;
		}
	}
out:
	free(ring);
	free(mixed);
	free(t);
}
