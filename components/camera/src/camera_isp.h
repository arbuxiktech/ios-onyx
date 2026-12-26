/*
 * What the phone's ISP would do with the cameras' RAW10 frames, done by the processor instead
 * (src/camera_isp.c): the levels of a frame, the exposure for the next ones (AE), the white balance
 * (AWB), and a picture: each 2x2 Bayer cell one pixel of colour, scaled to the size asked for, or
 * every pixel (bilinear demosaic) at the sensor's own size; lens shading (a grid of gains per
 * colour), the white balance's and AE's gains, a colour matrix, a gamma; as 8-bit YCbCr 4:2:0 (NV12,
 * full range: CoreVideo's 420f, or video range: 420v) or BGRA.
 */
#ifndef CAMERA_ISP_H
#define CAMERA_ISP_H

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include "../../../userland/userland/src/board/camera.h"

struct isp_stats {
	double          mean[3];        /* R, G, B above black, in 10-bit steps */
	double          bright;         /* the level of green that 1 % of the cells are above */
	uint32_t        hist[64];       /* green above black, 16 steps a bin */
	uint32_t        cells;
	/*
	 * Red over green and blue over green, lens-shaded, each cell's counted once however bright it is:
	 * the mean of the cells none of whose colours is near white or near black, and of those of them
	 * that are grey or nearly with the white balance as it is.
	 */
	double          grey[2], neutral[2];
	uint32_t        grey_cells, neutral_cells;
};

/*
 * Lens shading: a gain for each colour at each point of a grid laid over the sensor (corners on its
 * corners), between the points bilinear. Off until it is given one (isp_lsc_from_flat(), isp_tune()).
 */
#define LSC_W           17
#define LSC_H           13
struct isp_lsc {
	bool            on;
	float           gain[3][LSC_H][LSC_W];
};

/*
 * A camera's colour tuning, as components/camera/tools/camtuning.py makes it out of the camera's tuning file of Android's
 * camera stack: colour matrices and lens shading grids, each per range of the scene's light (a lux
 * index, Qualcomm's measure: higher is darker) and within that per range of the light's colour
 * temperature.
 */
#define TUNE_LIGHTS     10
#define TUNE_CCTS       6
struct isp_tune_set {
	uint32_t        lights;
	struct {
		float           lux_from, lux_to;
		uint32_t        ccts;
		float           cct_from[TUNE_CCTS], cct_to[TUNE_CCTS];
		const float     *v[TUNE_CCTS];  /* a matrix by rows (9), or R, Gr, Gb and B grids (4 x 13 x 17) */
	} light[TUNE_LIGHTS];
};
struct isp_tuning {
	struct isp_tune_set ccm, lsc;
	/*
	 * The white balance's reference lights, from the bluest to the reddest: each as the sensor sees a
	 * grey under it (red over green, blue over green), and the colour temperature its tables are
	 * picked by (components/camera/tools/camtuning.py). Between them, the line the white balance keeps to.
	 */
	uint32_t        refs;
	float           ref[16][3];
	void            *file;
};

struct isp {
	float           wb[3];          /* the white balance's gains, green 1 */
	bool            wb_started;     /* they have been a picture's: from then on a little of the way at a time */
	uint64_t        wb_sequence;    /* the frame they were last changed with */
	float           wb_to[2];       /* what they are on their way to (red, blue) ... */
	float           wb_neutral;     /* ... and how much of that is the nearly grey cells' (0 to 1) */
	float           digital;        /* more gain, for what AE cannot reach with the sensor's */
	float           zoom;           /* the picture is the middle 1/zoom of the sensor each way (1: the whole of it) */
	float           asked_zoom;     /* the graph's ZoomFactor this zoom stands for (0: zoom itself): the metadata's */
	bool            turned;         /* the picture turned half round (a sensor mounted the other way up) */
	float           ccm[3][3];      /* the colour matrix, camera RGB (white balanced) to linear sRGB; rows sum to 1 */
	struct isp_lsc  lsc;
	uint8_t         gamma[4096];    /* linear (959 above black is 3836) to 8 bits, sRGB's curve */
	uint32_t        asked_lines, asked_gain, asked_frame_lines;     /* what AE asked for last */
	bool            asked;
	unsigned        asked_wait;     /* (12-03) frames since the last ask without it in them: after 15, AE goes on anyway */
	/*
	 * (2026-12-23) AE without swings, for a kernel whose frames say what they were really taken with (boot-arg cam_ae, 0: as
	 * before): the digital gain changes with the frame that has the exposure it was worked out for, exposures of 10 ms and more
	 * are whole flickers of the mains (hz; 0: any), and it only starts for a plain difference and then goes all the way.
	 */
	bool            steady, moving;
	bool            on_gpu;         /* the moving pictures by the GPU's kernel: boot-arg cam_gpu=1 */
	/*
	 * (2026-12-23) In the dark: the white balance begins at the middle one of the tuning's lights instead of the sensor's own green,
	 * stays where it is while there is too little light to tell, and the darkest parts of the picture lose their colour
	 * (isp_finish_nv12(); boot-arg cam_dark=0: as before). light: green's mean above black, eased.
	 */
	bool            dark, wb_from_ref;
	float           light;
	bool            finish;         /* the pictures finished (isp_finish_nv12()): boot-arg cam_nr, 0: as they are made */
	float           asked_digital;
	uint32_t        hz;
	float           lsc_part;       /* the part of the sensor's lines the frame has (its middle; 0 or 1: all): the shading's */
	uint32_t        max_frame_lines;        /* the longest frame AE may ask for (0: twice the shortest) */
	struct isp_tuning *tuning;              /* isp_load_tuning()'s, or none */
};

void isp_init(struct isp *isp);
/*
 * Whether a frame's header is one these functions can read within its lines: RAW10 (format 1), at least 4x4
 * pixels, and each line at least the five bytes of every four pixels long. What the kernel's header says is to
 * be checked with this before a frame is handed to any of them.
 */
bool isp_frame_readable(const struct hakios_camera_frame *f);
/*
 * How sharp the picture is in a part of the frame (fractions of it, x0 < x1, y0 < y1): the squares of
 * green's steps between neighbouring blocks of 4x4 cells, over green's level squared -- higher is sharper,
 * the same scene at any exposure the same; and green's mean level there (level, may be NULL).
 */
float isp_sharpness(const struct hakios_camera_frame *f, const uint8_t *raw, float x0, float y0, float x1, float y1, float *level);
/* the part of the frame a picture of this size is made of, in 2x2 cells */
void isp_crop(const struct isp *isp, const struct hakios_camera_frame *f, uint32_t width, uint32_t height, uint32_t *x0, uint32_t *y0,
    uint32_t *cw, uint32_t *ch);
/* the levels, from every 4th cell of every 4th pair of lines (with the processor's lens shading and white balance, if isp) */
void isp_measure(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, struct isp_stats *s);
/* the exposure for the frames to come: true, and the command filled in, when it should change */
bool isp_ae(struct isp *isp, const struct hakios_camera_frame *f, const struct isp_stats *s, struct hakios_camera_command *c);
/*
 * The white balance: grey world -- of the nearly grey, when enough is -- kept to the line of the
 * tuning's reference lights when there is one, a little of the way at a time.
 */
void isp_awb(struct isp *isp, const struct hakios_camera_frame *f, const struct isp_stats *s);
/*
 * A picture of the frame, width x height, of the sensor's middle part with the picture's proportions
 * (rows from first_row to end_row only, for doing it in pieces). NV12: y and uv planes, full range (420f) or video
 * range (420v); BGRA: y only.
 */
void isp_render_nv12(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, uint8_t *y, size_t y_stride,
    uint8_t *uv, size_t uv_stride, uint32_t width, uint32_t height, uint32_t first_row, uint32_t end_row, bool video_range);
void isp_render_bgra(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, uint8_t *out, size_t stride,
    uint32_t width, uint32_t height, uint32_t first_row, uint32_t end_row);
/* (2026-12-01) isp_render_nv12()'s picture on the GPU: the kernel's arguments (src/gpu_isp.h) for this frame */
struct gisp_params;
void isp_gpu_params(const struct isp *isp, const struct hakios_camera_frame *f, uint32_t width, uint32_t height, bool video_range,
    struct gisp_params *P);
/*
 * Every pixel at the sensor's own size (f->width x f->height): the two colours a site does not have
 * from the same colour's sites around it (bilinear); rows from first_row to end_row (even), NV12.
 */
/*
 * A photograph, width x height: every pixel of the sensor's part the picture shows (the zoom's, turned as the
 * moving pictures are) demosaiced as isp_render_full_nv12() does, and scaled to the picture between the
 * two nearest lines and pixels; rows from first_row to end_row (even), NV12.
 */
void isp_render_still_nv12(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, uint8_t *y,
    size_t y_stride, uint8_t *uv, size_t uv_stride, uint32_t width, uint32_t height, uint32_t first_row, uint32_t end_row,
    bool video_range);
void isp_render_full_nv12(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, uint8_t *y, size_t y_stride,
    uint8_t *uv, size_t uv_stride, uint32_t first_row, uint32_t end_row, bool video_range);
/*
 * Lens shading measured from a frame of a flat field (a white sheet held over the lens, evenly lit):
 * each colour's level at each grid point (a block's mean) over the brightest of its own; false if
 * the frame is too dark or clipped for it. min_ratio: the darkest point's level over the brightest's.
 */
bool isp_lsc_from_flat(struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, float *min_ratio);
/*
 * (2026-12-23) A pixel of each cell of a part of the sensor (every skip-th one), NV12: what isp_render_nv12() makes at the cells'
 * own size, within a step, in a fraction of the time. Rows first_row to end_row (even); width and height even.
 */
struct isp_cells {
	uint32_t        x0, y0, width, height, skip;
};
/* the cells a picture of this size is made of (isp_finish_nv12() then scales them to it) */
void isp_cells_for(const struct isp *isp, const struct hakios_camera_frame *f, uint32_t width, uint32_t height, struct isp_cells *c);
bool isp_render_cells(const struct isp *isp, const struct hakios_camera_frame *f, const uint8_t *raw, const struct isp_cells *part,
    uint8_t *y, size_t y_stride, uint8_t *uv, size_t uv_stride, uint32_t first_row, uint32_t end_row, bool video_range);
/* (2026-12-23) contrast on top of sRGB's curve: 0 none, 1 all of a smooth step */
void isp_contrast(struct isp *isp, float amount);
/*
 * (2026-12-23) A made picture finished: NV12 from (sw x sh) to (width x height, no larger), each pixel the mean of what it covers;
 * fine grain below what `noise' says (in steps of 8 bits) taken out of the luma, edges above it sharpened (sharpen, 0.6: a
 * phone's); the chroma's blotches smoothed where its neighbours are nearly its colour. Rows first_row to end_row (even).
 */
struct isp_finish {
	const uint8_t   *y, *uv;
	size_t          y_stride, uv_stride;
	uint32_t        sw, sh, width, height;
	float           noise, sharpen;
	bool            dark;           /* the colours of the darkest parts fade: noise and the black level are all there is of them */
};
void isp_finish_nv12(const struct isp_finish *j, uint8_t *y, size_t y_stride, uint8_t *uv, size_t uv_stride, uint32_t first_row,
    uint32_t end_row);
/* the noise and the sharpening for a frame, by the gain it was taken with */
void isp_finish_for(const struct isp *isp, const struct hakios_camera_frame *f, struct isp_finish *j);
void isp_set_ccm(struct isp *isp, const float m[9]);
/* the tuning in PATH (components/camera/tools/camtuning.py's) in place of the one there was: false, and none, if it is not one */
bool isp_load_tuning(struct isp *isp, const char *path);
/* the colour matrix and lens shading for a scene of this lux index and colour temperature, from the tuning */
void isp_tune(struct isp *isp, float lux_index, float cct);
/* the colour temperature the white balance is at, by the tuning's reference lights (0: there are none) */
float isp_cct(const struct isp *isp);

#endif
