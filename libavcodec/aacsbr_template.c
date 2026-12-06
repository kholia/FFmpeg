/*
 * AAC Spectral Band Replication decoding functions
 * Copyright (c) 2008-2009 Robert Swain ( rob opendot cl )
 * Copyright (c) 2009-2010 Alex Converse <alex.converse@gmail.com>
 *
 * Fixed point code
 * Copyright (c) 2013
 *      MIPS Technologies, Inc., California.
 *
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * FFmpeg is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with FFmpeg; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

/**
 * @file
 * AAC Spectral Band Replication decoding functions
 * @author Robert Swain ( rob opendot cl )
 * @author Stanislav Ocovaj ( stanislav.ocovaj@imgtec.com )
 * @author Zoran Basaric ( zoran.basaric@imgtec.com )
 */

#include "aac/aacdec.h"
#include "avcodec.h"
#include "libavutil/qsort.h"
#include "libavutil/mem.h"
#include "libavutil/thread.h"

#if defined(__riscv) && defined(FFMPEG_MCU_DRM_MONO) && !USE_FIXED
/* QMF synthesis reads these coefficients in every output accumulation. Keep
 * both windows in V5F ITCM; the linker moves the less-hot modulation table
 * out of ITCM to make room. The NOLOAD range is cleared at decoder startup. */
static INTFLOAT ffmpeg_ch32_qmf_window_fast[960]
    __attribute__((section(".ffmpeg_itcm_qmf_window"), aligned(32)));
static int ffmpeg_ch32_qmf_window_fast_ready;

static const INTFLOAT *ffmpeg_ch32_qmf_window(int downsampled)
{
    if (!ffmpeg_ch32_qmf_window_fast_ready) {
        memcpy(ffmpeg_ch32_qmf_window_fast, sbr_qmf_window_us,
               sizeof(sbr_qmf_window_us));
        memcpy(ffmpeg_ch32_qmf_window_fast + 640, sbr_qmf_window_ds,
               sizeof(sbr_qmf_window_ds));
        ffmpeg_ch32_qmf_window_fast_ready = 1;
    }
    return ffmpeg_ch32_qmf_window_fast + (downsampled ? 640 : 0);
}
#endif

typedef struct ExtChannelElement {
    ChannelElement ch;
#if defined(FFMPEG_STM32H743_DRM_MONO)
    PredictorState predictor_state[1][1];
    SpectralBandReplication *sbr;
#else
    PredictorState predictor_state[2][MAX_PREDICTORS];
    SpectralBandReplication sbr;
#endif
} ExtChannelElement;

static inline SpectralBandReplication *get_sbr(ChannelElement *ch)
{
#if defined(FFMPEG_STM32H743_DRM_MONO)
    return ((ExtChannelElement*)ch)->sbr;
#else
    return &((ExtChannelElement*)ch)->sbr;
#endif
}

#if defined(FFMPEG_STM32H743_DRM_MONO)
/* Supplied by the bare-metal application.  The SBR object has a dedicated,
 * deterministic arena because it is larger than any ordinary heap block. */
void *ffmpeg_stm32_sbr_alloc(size_t bytes);
void ffmpeg_stm32_sbr_free(void *pointer);
#endif

#if !USE_FIXED
#if !defined(FFMPEG_MCU_DRM_MONO)
/* 24-band eSBR analysis prototype from libxaac's Apache-2.0 reference
 * implementation, converted from Q31 at use time.  The second 240-entry
 * half in the reference table is an identical wraparound copy, so only one
 * period is retained here. */
static const int32_t sbr_qmf_window_24[240] = {
           0,   -1110444,   -1061450,   -1173936,   -1298255,   -1421516,   -1537112,   -1605039,
    -1666735,   -1675824,   -1647804,   -1564377,   -1428165,   -1222295,    -952607,    -622121,
     -191917,     302922,     864692,    1514364,    2220650,    2985538,    3834304,    4720199,
     5626784,    6565594,    7505170,    8419731,    9286127,   10103587,   10821819,   11410620,
    11827466,   12073291,   12091866,   11851426,   11320622,   10455283,    9223826,    7602359,
     5545077,    3040242,      59280,   -3410710,   -7392260,  -11883575,  -16908733,  -22449506,
    28501020,   35079501,   42110483,   49538189,   57380384,   65571474,   74006785,   82672408,
    91439548,  100253776,  108984656,  117544606,  125824434,  133657291,  140936611,  147541538,
   153304137,  158072273,  161735011,  164066091,  164968116,  164293390,  161809905,  157452545,
   151082577,  142443045,  131524220,  118210392,  102262118,   83704236,   62453979,   38325395,
    11384478,  -18406457,  -51202360,  -86855689, -125349764, -166765646, -210911257, -257714784,
  -307167810, -359039643, -413168712, -469514460, -527745114, -587687684, -649178140, -711887260,
   775583025,  840007809,  904843216,  969802871, 1034583131, 1098858074, 1162337001, 1224626701,
  1285485837, 1344591629, 1401541050, 1456114148, 1508046493, 1556879862, 1602509075, 1644687903,
  1682982487, 1717372635, 1747663266, 1773461472, 1794837630, 1811668375, 1823637828, 1830881208,
  1833389596, 1830881208, 1823637828, 1811668375, 1794837630, 1773461472, 1747663266, 1717372635,
  1682982487, 1644687903, 1602509075, 1556879862, 1508046493, 1456114148, 1401541050, 1344591629,
  1285485837, 1224626701, 1162337001, 1098858074, 1034583131,  969802871,  904843216,  840007809,
  -775583025, -711887260, -649178140, -587687684, -527745114, -469514460, -413168712, -359039643,
  -307167810, -257714784, -210911257, -166765646, -125349764,  -86855689,  -51202360,  -18406457,
    11384478,   38325395,   62453979,   83704236,  102262118,  118210392,  131524220,  142443045,
   151082577,  157452545,  161809905,  164293390,  164968116,  164066091,  161735011,  158072273,
   153304137,  147541538,  140936611,  133657291,  125824434,  117544606,  108984656,  100253776,
    91439548,   82672408,   74006785,   65571474,   57380384,   49538189,   42110483,   35079501,
   -28501020,  -22449506,  -16908733,  -11883575,   -7392260,   -3410710,      59280,    3040242,
     5545077,    7602359,    9223826,   10455283,   11320622,   11851426,   12091866,   12073291,
    11827466,   11410620,   10821819,   10103587,    9286127,    8419731,    7505170,    6565594,
     5626784,    4720199,    3834304,    2985538,    2220650,    1514364,     864692,     302922,
     -191917,    -622121,    -952607,   -1222295,   -1428165,   -1564377,   -1647804,   -1675824,
    -1666735,   -1605039,   -1537112,   -1421516,   -1298255,   -1173936,   -1061450,   -1110444,
};

static float sbr_qmf_mod_24[24][48][2];
#endif

static float sbr_qmf16_phasor[32][2];
static float sbr_qmf16_rotation[16][2];
#endif

static av_cold void sbr_init_tables(void)
{
#if !defined(FFMPEG_STM32H743_DRM_MONO)
    AAC_RENAME(ff_ps_init)();
#endif
#if !USE_FIXED
#if !defined(FFMPEG_MCU_DRM_MONO)
    /* Equivalent to libxaac's 24-point forward modulation.  Precomputing the
     * dense matrix keeps the uncommon 8:3 mode simple and deterministic; a
     * mixed-radix 3x4 kernel can replace it without changing the QMF state. */
    for (int k = 0; k < 24; k++) {
        for (int n = 0; n < 48; n++) {
            const double phase = (2*k + 1) * M_PI * (n - 3.0/16.0) / 48.0;
            sbr_qmf_mod_24[k][n][0] = cos(phase) * (8.0/3.0) * 32768.0;
            sbr_qmf_mod_24[k][n][1] = sin(phase) * (8.0/3.0) * 32768.0;
        }
    }
#endif

    for (int i = 0; i < 32; i++) {
        const double phase = M_PI * i / 32.0;
        sbr_qmf16_phasor[i][0] = cos(phase);
        sbr_qmf16_phasor[i][1] = sin(phase);
    }
    for (int k = 0; k < 16; k++) {
        const double phase = -(2*k + 1) * M_PI / 256.0;
        sbr_qmf16_rotation[k][0] = cos(phase) * 131072.0;
        sbr_qmf16_rotation[k][1] = sin(phase) * 131072.0;
    }
#endif
}

av_cold void AAC_RENAME(ff_aac_sbr_init)(void)
{
    static AVOnce init_static_once = AV_ONCE_INIT;

    ff_aac_sbr_common_init_once();
    ff_thread_once(&init_static_once, sbr_init_tables);
}

/** Places SBR in pure upsampling mode. */
static void sbr_turnoff(SpectralBandReplication *sbr) {
    sbr->start = 0;
    sbr->usac = 0;
    sbr->ready_for_dequant = 0;
    sbr->time_step = sbr->analysis_bands == 16 ? 4 : 2;
    // In pure upsampling mode retain all bands of the core analysis bank.
    sbr->kx[1] = sbr->analysis_bands ? sbr->analysis_bands : 32;
    sbr->m[1] = 0;
    // Reset values for first SBR header
    sbr->data[0].e_a[1] = -1;
#if !defined(FFMPEG_STM32H743_DRM_MONO)
    sbr->data[1].e_a[1] = -1;
#endif
    memset(&sbr->spectrum_params, -1, sizeof(SpectrumParameters));
}

av_cold int AAC_RENAME(ff_sbr_ctx_init)(SpectralBandReplication *sbr,
                                      void *logctx, int id_aac)
{
    int ret;
    float scale;

    AAC_RENAME(ff_aac_sbr_init)();
    sbr->logctx = logctx;
    sbr->kx[0] = sbr->kx[1];
    sbr->id_aac = id_aac;
    sbr_turnoff(sbr);
    sbr->data[0].synthesis_filterbank_samples_offset = SBR_SYNTHESIS_BUF_SIZE - (1280 - 128);
#if !defined(FFMPEG_STM32H743_DRM_MONO)
    sbr->data[1].synthesis_filterbank_samples_offset = SBR_SYNTHESIS_BUF_SIZE - (1280 - 128);
#endif
    /* SBR requires samples to be scaled to +/-32768.0 to work correctly.
     * mdct scale factors are adjusted to scale up from +/-1.0 at analysis
     * and scale back down at synthesis. */

    scale = USE_FIXED ? 1 : 1.0 / (64 * 32768);
    ret = av_tx_init(&sbr->mdct, &sbr->mdct_fn,
                     USE_FIXED ? AV_TX_INT32_MDCT : AV_TX_FLOAT_MDCT,
                     1, 64, &scale, 0);
    if (ret < 0)
        goto fail;

    scale = USE_FIXED ? -1.0 : -2.0 * 32768;
    ret = av_tx_init(&sbr->mdct_ana, &sbr->mdct_ana_fn,
                     USE_FIXED ? AV_TX_INT32_MDCT : AV_TX_FLOAT_MDCT,
                     1, 64, &scale, 0);
    if (ret < 0)
        goto fail;

#if !defined(FFMPEG_STM32H743_DRM_MONO)
    AAC_RENAME(ff_ps_ctx_init)(&sbr->ps);
#endif
    AAC_RENAME(ff_sbrdsp_init)(&sbr->dsp);
    aacsbr_func_ptr_init(&sbr->c);

    return 0;
fail:
    av_tx_uninit(&sbr->mdct);
    return ret;
}

av_cold void AAC_RENAME(ff_sbr_ctx_close)(SpectralBandReplication *sbr)
{
    av_tx_uninit(&sbr->mdct);
    av_tx_uninit(&sbr->mdct_ana);
}

av_cold int AAC_RENAME(ff_aac_sbr_ctx_alloc_init)(AACDecContext *ac,
                                                  ChannelElement **che, int id_aac)
{
    SpectralBandReplication *sbr;
    ExtChannelElement *ext = av_mallocz(sizeof(*ext));
    int ret;

    if (!ext)
        return AVERROR(ENOMEM);
#if defined(FFMPEG_STM32H743_DRM_MONO)
    sbr = ext->sbr = ffmpeg_stm32_sbr_alloc(sizeof(*sbr));
    if (!sbr) {
        av_free(ext);
        return AVERROR(ENOMEM);
    }
#else
    sbr = &ext->sbr;
#endif
    ext->ch.ch[0].AAC_RENAME(predictor_state) = ext->predictor_state[0];
#if !defined(FFMPEG_STM32H743_DRM_MONO)
    ext->ch.ch[1].AAC_RENAME(predictor_state) = ext->predictor_state[1];
#endif

    ret = AAC_RENAME(ff_sbr_ctx_init)(sbr, ac->avctx, id_aac);
    if (ret < 0) {
#if defined(FFMPEG_STM32H743_DRM_MONO)
        ffmpeg_stm32_sbr_free(sbr);
#endif
        av_free(ext);
        return ret;
    }

    *che = &ext->ch;
    return 0;
}

av_cold void AAC_RENAME(ff_aac_sbr_ctx_close)(ChannelElement *che)
{
    SpectralBandReplication *sbr = get_sbr(che);
    AAC_RENAME(ff_sbr_ctx_close)(sbr);
#if defined(FFMPEG_STM32H743_DRM_MONO)
    ffmpeg_stm32_sbr_free(sbr);
    ((ExtChannelElement *)che)->sbr = NULL;
#endif
}

av_cold void AAC_RENAME(ff_aac_sbr_ctx_reset)(AACDecContext *ac, ChannelElement *che)
{
    SpectralBandReplication *sbr = get_sbr(che);
    int id_aac = sbr->id_aac;

    /* Discard all inter-frame state. The transform contexts (mdct_ana,
     * mdct), the function pointer tables (dsp, c) and logctx are set up
     * once in ff_sbr_ctx_init() and are deliberately left untouched. */
    memset(sbr, 0, offsetof(SpectralBandReplication, mdct_ana));

    sbr->id_aac = id_aac;
    sbr_turnoff(sbr);
    sbr->data[0].synthesis_filterbank_samples_offset = SBR_SYNTHESIS_BUF_SIZE - (1280 - 128);
#if !defined(FFMPEG_STM32H743_DRM_MONO)
    sbr->data[1].synthesis_filterbank_samples_offset = SBR_SYNTHESIS_BUF_SIZE - (1280 - 128);
    AAC_RENAME(ff_ps_ctx_init)(&sbr->ps);
#endif
}

static int qsort_comparison_function_int16(const void *a, const void *b)
{
    return *(const int16_t *)a - *(const int16_t *)b;
}

static inline int in_table_int16(const int16_t *table, int last_el, int16_t needle)
{
    int i;
    for (i = 0; i <= last_el; i++)
        if (table[i] == needle)
            return 1;
    return 0;
}

/// Limiter Frequency Band Table (14496-3 sp04 p198)
static void sbr_make_f_tablelim(SpectralBandReplication *sbr)
{
    int k;
    if (sbr->bs_limiter_bands > 0) {
        static const INTFLOAT bands_warped[3] = { Q23(1.32715174233856803909f),   //2^(0.49/1.2)
                                               Q23(1.18509277094158210129f),   //2^(0.49/2)
                                               Q23(1.11987160404675912501f) }; //2^(0.49/3)
        const INTFLOAT lim_bands_per_octave_warped = bands_warped[sbr->bs_limiter_bands - 1];
        int16_t patch_borders[7];
        uint16_t *in = sbr->f_tablelim + 1, *out = sbr->f_tablelim;

        patch_borders[0] = sbr->kx[1];
        for (k = 1; k <= sbr->num_patches; k++)
            patch_borders[k] = patch_borders[k-1] + sbr->patch_num_subbands[k-1];

        memcpy(sbr->f_tablelim, sbr->f_tablelow,
               (sbr->n[0] + 1) * sizeof(sbr->f_tablelow[0]));
        if (sbr->num_patches > 1)
            memcpy(sbr->f_tablelim + sbr->n[0] + 1, patch_borders + 1,
                   (sbr->num_patches - 1) * sizeof(patch_borders[0]));

        AV_QSORT(sbr->f_tablelim, sbr->num_patches + sbr->n[0],
              uint16_t,
              qsort_comparison_function_int16);

        sbr->n_lim = sbr->n[0] + sbr->num_patches - 1;
        while (out < sbr->f_tablelim + sbr->n_lim) {
#if USE_FIXED
            if ((*in << 23) >= *out * lim_bands_per_octave_warped) {
#else
            if (*in >= *out * lim_bands_per_octave_warped) {
#endif /* USE_FIXED */
                *++out = *in++;
            } else if (*in == *out ||
                !in_table_int16(patch_borders, sbr->num_patches, *in)) {
                in++;
                sbr->n_lim--;
            } else if (!in_table_int16(patch_borders, sbr->num_patches, *out)) {
                *out = *in++;
                sbr->n_lim--;
            } else {
                *++out = *in++;
            }
        }
    } else {
        sbr->f_tablelim[0] = sbr->f_tablelow[0];
        sbr->f_tablelim[1] = sbr->f_tablelow[sbr->n[0]];
        sbr->n_lim = 1;
    }
}

static unsigned int read_sbr_header(SpectralBandReplication *sbr,
                                    GetBitContext *gb, int is_usac)
{
    unsigned int cnt = get_bits_count(gb);
    uint8_t bs_header_extra_1;
    uint8_t bs_header_extra_2;
    int old_bs_limiter_bands = sbr->bs_limiter_bands;
    SpectrumParameters old_spectrum_params;

    sbr->start = 1;
    sbr->ready_for_dequant = 0;
    sbr->usac = is_usac;

    // Save last spectrum parameters variables to compare to new ones
    memcpy(&old_spectrum_params, &sbr->spectrum_params, sizeof(SpectrumParameters));

    if (!is_usac)
        sbr->bs_amp_res_header          = get_bits1(gb);

    sbr->spectrum_params.bs_start_freq  = get_bits(gb, 4);
    sbr->spectrum_params.bs_stop_freq   = get_bits(gb, 4);

    if (!is_usac) {
        sbr->spectrum_params.bs_xover_band = get_bits(gb, 3);
        skip_bits(gb, 2); // bs_reserved
    }

    bs_header_extra_1 = get_bits1(gb);
    bs_header_extra_2 = get_bits1(gb);

    if (bs_header_extra_1) {
        sbr->spectrum_params.bs_freq_scale  = get_bits(gb, 2);
        sbr->spectrum_params.bs_alter_scale = get_bits1(gb);
        sbr->spectrum_params.bs_noise_bands = get_bits(gb, 2);
    } else {
        sbr->spectrum_params.bs_freq_scale  = 2;
        sbr->spectrum_params.bs_alter_scale = 1;
        sbr->spectrum_params.bs_noise_bands = 2;
    }

    // Check if spectrum parameters changed
    if (memcmp(&old_spectrum_params, &sbr->spectrum_params, sizeof(SpectrumParameters)))
        sbr->reset = 1;

    if (bs_header_extra_2) {
        sbr->bs_limiter_bands  = get_bits(gb, 2);
        sbr->bs_limiter_gains  = get_bits(gb, 2);
        sbr->bs_interpol_freq  = get_bits1(gb);
        sbr->bs_smoothing_mode = get_bits1(gb);
    } else {
        sbr->bs_limiter_bands  = 2;
        sbr->bs_limiter_gains  = 2;
        sbr->bs_interpol_freq  = 1;
        sbr->bs_smoothing_mode = 1;
    }

    if (sbr->bs_limiter_bands != old_bs_limiter_bands && !sbr->reset)
        sbr_make_f_tablelim(sbr);

    return get_bits_count(gb) - cnt;
}

static int array_min_int16(const int16_t *array, int nel)
{
    int i, min = array[0];
    for (i = 1; i < nel; i++)
        min = FFMIN(array[i], min);
    return min;
}

static int check_n_master(void *logctx, int n_master, int bs_xover_band)
{
    // Requirements (14496-3 sp04 p205)
    if (n_master <= 0 || n_master > 48) {
        av_log(logctx, AV_LOG_ERROR, "Invalid n_master: %d\n", n_master);
        return -1;
    }
    if (bs_xover_band >= n_master) {
        av_log(logctx, AV_LOG_ERROR,
               "Invalid bitstream, crossover band index beyond array bounds: %d\n",
               bs_xover_band);
        return -1;
    }
    return 0;
}

/// Master Frequency Band Table (14496-3 sp04 p194)
static int sbr_make_f_master(SpectralBandReplication *sbr,
                             SpectrumParameters *spectrum)
{
    unsigned int max_qmf_subbands = 0;
    unsigned int stop_min;
    int k;
    const int8_t *sbr_offset_ptr;
    int16_t stop_dk[13];

    const int quad_usac = sbr->usac && sbr->analysis_bands == 16;
    const int table_rate = quad_usac ? sbr->sample_rate / 2 : sbr->sample_rate;
    const unsigned int base_freq = table_rate < 32000 ? 3000 :
                                   table_rate < 64000 ? 4000 : 5000;

    if (quad_usac) {
        /* ISO/IEC 23003-3 uses the nominal half-rate for the start
         * subband, and the actual half-rate for the stop subband. */
        static const struct {
            int min_rate;
            uint8_t start[16];
        } quad_start[] = {
            {    0, {4, 5, 6, 7,  8,  9, 10, 11, 12, 13, 14, 15, 16, 17, 18, 19}},
            {18783, {4, 5, 6, 7,  8,  9, 10, 11, 12, 13, 14, 15, 16, 18, 20, 22}},
            {23004, {3, 5, 6, 7,  8,  9, 10, 11, 12, 13, 14, 15, 17, 19, 21, 24}},
            {27713, {2, 4, 6, 7,  8,  9, 10, 11, 12, 13, 14, 15, 17, 19, 21, 24}},
            {35777, {5, 6, 7, 8,  9, 10, 11, 12, 13, 14, 15, 17, 19, 21, 23, 25}},
            {42000, {2, 4, 5, 6,  7,  8,  9, 10, 11, 12, 13, 15, 17, 19, 22, 26}},
            {46009, {1, 3, 4, 5,  6,  7,  8,  9, 10, 11, 12, 14, 16, 18, 21, 25}},
            {75132, {2, 3, 4, 5,  6,  7,  8,  9, 10, 11, 13, 15, 17, 20, 24, 28}},
        };
        int i = FF_ARRAY_ELEMS(quad_start) - 1;

        if (!table_rate)
            return AVERROR_INVALIDDATA;
        while (table_rate < quad_start[i].min_rate)
            i--;
        sbr->k[0] = quad_start[i].start[spectrum->bs_start_freq];
    } else {
        switch (table_rate) {
        case 16000:
            sbr_offset_ptr = sbr_offset[0];
            break;
        case 22050:
            sbr_offset_ptr = sbr_offset[1];
            break;
        case 24000:
            sbr_offset_ptr = sbr_offset[2];
            break;
        case 32000:
            sbr_offset_ptr = sbr_offset[3];
            break;
        case 44100: case 48000: case 64000:
            sbr_offset_ptr = sbr_offset[4];
            break;
        case 88200: case 96000: case 128000: case 176400: case 192000:
            sbr_offset_ptr = sbr_offset[5];
            break;
        default:
            av_log(sbr->logctx, AV_LOG_ERROR,
                   "Unsupported sample rate for SBR: %d\n", sbr->sample_rate);
            return -1;
        }

        sbr->k[0] = ((base_freq << 7) + (table_rate >> 1)) / table_rate +
                     sbr_offset_ptr[spectrum->bs_start_freq];
    }

    stop_min = FFMIN(64, ((base_freq << (quad_usac ? 7 : 8)) +
                         (table_rate >> 1)) / table_rate);

    if (spectrum->bs_stop_freq < 14) {
        sbr->k[2] = stop_min;
        make_bands(stop_dk, stop_min, 64, 13);
        AV_QSORT(stop_dk, 13, int16_t, qsort_comparison_function_int16);
        for (k = 0; k < spectrum->bs_stop_freq; k++)
            sbr->k[2] += stop_dk[k];
    } else if (spectrum->bs_stop_freq == 14) {
        sbr->k[2] = 2*sbr->k[0];
    } else if (spectrum->bs_stop_freq == 15) {
        sbr->k[2] = 3*sbr->k[0];
    } else {
        av_log(sbr->logctx, AV_LOG_ERROR,
               "Invalid bs_stop_freq: %d\n", spectrum->bs_stop_freq);
        return -1;
    }
    sbr->k[2] = FFMIN(64, sbr->k[2]);

    // Requirements (14496-3 sp04 p205)
    if (quad_usac) {
        max_qmf_subbands = 56;
    } else if (table_rate <= 32000) {
        max_qmf_subbands = 48;
    } else if (sbr->sample_rate == 44100) {
        max_qmf_subbands = 35;
    } else if (sbr->sample_rate >= 48000)
        max_qmf_subbands = 32;
    else
        av_assert0(0);

    if (sbr->k[2] - sbr->k[0] > max_qmf_subbands) {
        av_log(sbr->logctx, AV_LOG_ERROR,
               "Invalid bitstream, too many QMF subbands: %d\n", sbr->k[2] - sbr->k[0]);
        return -1;
    }

    if (!spectrum->bs_freq_scale) {
        int dk, k2diff;

        dk = spectrum->bs_alter_scale + 1;
        sbr->n_master = ((sbr->k[2] - sbr->k[0] + (dk&2)) >> dk) << 1;
        if (check_n_master(sbr->logctx, sbr->n_master, sbr->spectrum_params.bs_xover_band))
            return -1;

        for (k = 1; k <= sbr->n_master; k++)
            sbr->f_master[k] = dk;

        k2diff = sbr->k[2] - sbr->k[0] - sbr->n_master * dk;
        if (k2diff < 0) {
            sbr->f_master[1]--;
            sbr->f_master[2]-= (k2diff < -1);
        } else if (k2diff) {
            sbr->f_master[sbr->n_master]++;
        }

        sbr->f_master[0] = sbr->k[0];
        for (k = 1; k <= sbr->n_master; k++)
            sbr->f_master[k] += sbr->f_master[k - 1];

    } else {
        int half_bands = 7 - spectrum->bs_freq_scale;      // bs_freq_scale  = {1,2,3}
        int two_regions, num_bands_0;
        int vdk0_max, vdk1_min;
        int16_t vk0[49];
#if USE_FIXED
        int tmp, nz = 0;
#endif /* USE_FIXED */

        if (quad_usac)
            half_bands = FFMIN(half_bands, sbr->k[0] / 2);

        if (49 * sbr->k[2] > 110 * sbr->k[0]) {
            two_regions = 1;
            sbr->k[1] = 2 * sbr->k[0];
        } else {
            two_regions = 0;
            sbr->k[1] = sbr->k[2];
        }

#if USE_FIXED
        tmp = (sbr->k[1] << 23) / sbr->k[0];
        while (tmp < 0x40000000) {
          tmp <<= 1;
          nz++;
        }
        tmp = fixed_log(tmp - 0x80000000);
        tmp = (int)(((int64_t)tmp * CONST_RECIP_LN2 + 0x20000000) >> 30);
        tmp = (((tmp + 0x80) >> 8) + ((8 - nz) << 23)) * half_bands;
        num_bands_0 = ((tmp + 0x400000) >> 23) * 2;
#else
        num_bands_0 = lrintf(half_bands * log2f(sbr->k[1] / (float)sbr->k[0])) * 2;
#endif /* USE_FIXED */

        if (num_bands_0 <= 0) { // Requirements (14496-3 sp04 p205)
            av_log(sbr->logctx, AV_LOG_ERROR, "Invalid num_bands_0: %d\n", num_bands_0);
            return -1;
        }

        vk0[0] = 0;

        make_bands(vk0+1, sbr->k[0], sbr->k[1], num_bands_0);

        AV_QSORT(vk0 + 1, num_bands_0, int16_t, qsort_comparison_function_int16);
        vdk0_max = vk0[num_bands_0];

        vk0[0] = sbr->k[0];
        for (k = 1; k <= num_bands_0; k++) {
            if (vk0[k] <= 0) { // Requirements (14496-3 sp04 p205)
                av_log(sbr->logctx, AV_LOG_ERROR, "Invalid vDk0[%d]: %d\n", k, vk0[k]);
                return -1;
            }
            vk0[k] += vk0[k-1];
        }

        if (two_regions) {
            int16_t vk1[49];
#if USE_FIXED
            int num_bands_1;

            tmp = (sbr->k[2] << 23) / sbr->k[1];
            nz = 0;
            while (tmp < 0x40000000) {
              tmp <<= 1;
              nz++;
            }
            tmp = fixed_log(tmp - 0x80000000);
            tmp = (int)(((int64_t)tmp * CONST_RECIP_LN2 + 0x20000000) >> 30);
            tmp = (((tmp + 0x80) >> 8) + ((8 - nz) << 23)) * half_bands;
            if (spectrum->bs_alter_scale)
                tmp = (int)(((int64_t)tmp * CONST_076923 + 0x40000000) >> 31);
            num_bands_1 = ((tmp + 0x400000) >> 23) * 2;
#else
            float invwarp = spectrum->bs_alter_scale ? 0.76923076923076923077f
                                                     : 1.0f; // bs_alter_scale = {0,1}
            int num_bands_1 = lrintf(half_bands * invwarp *
                                     log2f(sbr->k[2] / (float)sbr->k[1])) * 2;
#endif /* USE_FIXED */
            make_bands(vk1+1, sbr->k[1], sbr->k[2], num_bands_1);

            vdk1_min = array_min_int16(vk1 + 1, num_bands_1);

            if (vdk1_min < vdk0_max) {
                int change;
                AV_QSORT(vk1 + 1, num_bands_1, int16_t, qsort_comparison_function_int16);
                change = FFMIN(vdk0_max - vk1[1], (vk1[num_bands_1] - vk1[1]) >> 1);
                vk1[1]           += change;
                vk1[num_bands_1] -= change;
            }

            AV_QSORT(vk1 + 1, num_bands_1, int16_t, qsort_comparison_function_int16);

            vk1[0] = sbr->k[1];
            for (k = 1; k <= num_bands_1; k++) {
                if (vk1[k] <= 0) { // Requirements (14496-3 sp04 p205)
                    av_log(sbr->logctx, AV_LOG_ERROR, "Invalid vDk1[%d]: %d\n", k, vk1[k]);
                    return -1;
                }
                vk1[k] += vk1[k-1];
            }

            sbr->n_master = num_bands_0 + num_bands_1;
            if (check_n_master(sbr->logctx, sbr->n_master, sbr->spectrum_params.bs_xover_band))
                return -1;
            memcpy(&sbr->f_master[0],               vk0,
                   (num_bands_0 + 1) * sizeof(sbr->f_master[0]));
            memcpy(&sbr->f_master[num_bands_0 + 1], vk1 + 1,
                    num_bands_1      * sizeof(sbr->f_master[0]));

        } else {
            sbr->n_master = num_bands_0;
            if (check_n_master(sbr->logctx, sbr->n_master, sbr->spectrum_params.bs_xover_band))
                return -1;
            memcpy(sbr->f_master, vk0, (num_bands_0 + 1) * sizeof(sbr->f_master[0]));
        }
    }

    return 0;
}

/// High Frequency Generation - Patch Construction (14496-3 sp04 p216 fig. 4.46)
static int sbr_hf_calc_npatches(SpectralBandReplication *sbr)
{
    int i, k, last_k = -1, last_msb = -1, sb = 0;
    int msb = sbr->k[0];
    int usb = sbr->kx[1];
    int goal_sb = ((1000 << 11) + (sbr->sample_rate >> 1)) / sbr->sample_rate;

    sbr->num_patches = 0;

    if (goal_sb < sbr->kx[1] + sbr->m[1]) {
        for (k = 0; sbr->f_master[k] < goal_sb; k++) ;
    } else
        k = sbr->n_master;

    do {
        int odd = 0;
        if (k == last_k && msb == last_msb) {
            av_log(sbr->logctx, AV_LOG_ERROR, "patch construction failed\n");
            return AVERROR_INVALIDDATA;
        }
        last_k = k;
        last_msb = msb;
        for (i = k; i == k || sb > (sbr->k[0] - 1 + msb - odd); i--) {
            sb = sbr->f_master[i];
            odd = (sb + sbr->k[0]) & 1;
        }

        // Requirements (14496-3 sp04 p205) sets the maximum number of patches to 5.
        // After this check the final number of patches can still be six which is
        // illegal however the Coding Technologies decoder check stream has a final
        // count of 6 patches
        if (sbr->num_patches > 5) {
            av_log(sbr->logctx, AV_LOG_ERROR, "Too many patches: %d\n", sbr->num_patches);
            return -1;
        }

        sbr->patch_num_subbands[sbr->num_patches]  = FFMAX(sb - usb, 0);
        sbr->patch_start_subband[sbr->num_patches] = sbr->k[0] - odd - sbr->patch_num_subbands[sbr->num_patches];

        if (sbr->patch_num_subbands[sbr->num_patches] > 0) {
            usb = sb;
            msb = sb;
            sbr->num_patches++;
        } else
            msb = sbr->kx[1];

        if (sbr->f_master[k] - sb < 3)
            k = sbr->n_master;
    } while (sb != sbr->kx[1] + sbr->m[1]);

    if (sbr->num_patches > 1 &&
        sbr->patch_num_subbands[sbr->num_patches - 1] < 3)
        sbr->num_patches--;

    return 0;
}

/// Derived Frequency Band Tables (14496-3 sp04 p197)
static int sbr_make_f_derived(SpectralBandReplication *sbr)
{
    int k, temp;
#if USE_FIXED
    int nz = 0;
#endif /* USE_FIXED */

    sbr->n[1] = sbr->n_master - sbr->spectrum_params.bs_xover_band;
    sbr->n[0] = (sbr->n[1] + 1) >> 1;

    memcpy(sbr->f_tablehigh, &sbr->f_master[sbr->spectrum_params.bs_xover_band],
           (sbr->n[1] + 1) * sizeof(sbr->f_master[0]));
    sbr->m[1] = sbr->f_tablehigh[sbr->n[1]] - sbr->f_tablehigh[0];
    sbr->kx[1] = sbr->f_tablehigh[0];

    // Requirements (14496-3 sp04 p205)
    if (sbr->kx[1] + sbr->m[1] > 64) {
        av_log(sbr->logctx, AV_LOG_ERROR,
               "Stop frequency border too high: %d\n", sbr->kx[1] + sbr->m[1]);
        return -1;
    }
    if (sbr->kx[1] > (sbr->analysis_bands == 16 ? 16 : 32)) {
        av_log(sbr->logctx, AV_LOG_ERROR, "Start frequency border too high: %d\n", sbr->kx[1]);
        return -1;
    }

    sbr->f_tablelow[0] = sbr->f_tablehigh[0];
    temp = sbr->n[1] & 1;
    for (k = 1; k <= sbr->n[0]; k++)
        sbr->f_tablelow[k] = sbr->f_tablehigh[2 * k - temp];
#if USE_FIXED
    temp = (sbr->k[2] << 23) / sbr->kx[1];
    while (temp < 0x40000000) {
        temp <<= 1;
        nz++;
    }
    temp = fixed_log(temp - 0x80000000);
    temp = (int)(((int64_t)temp * CONST_RECIP_LN2 + 0x20000000) >> 30);
    temp = (((temp + 0x80) >> 8) + ((8 - nz) << 23)) * sbr->spectrum_params.bs_noise_bands;

    sbr->n_q = (temp + 0x400000) >> 23;
    if (sbr->n_q < 1)
        sbr->n_q = 1;
#else
    sbr->n_q = FFMAX(1, lrintf(sbr->spectrum_params.bs_noise_bands *
                               log2f(sbr->k[2] / (float)sbr->kx[1]))); // 0 <= bs_noise_bands <= 3
#endif /* USE_FIXED */

    if (sbr->n_q > 5) {
        av_log(sbr->logctx, AV_LOG_ERROR, "Too many noise floor scale factors: %d\n", sbr->n_q);
        sbr->n_q = 1;
        return -1;
    }

    sbr->f_tablenoise[0] = sbr->f_tablelow[0];
    temp = 0;
    for (k = 1; k <= sbr->n_q; k++) {
        temp += (sbr->n[0] - temp) / (sbr->n_q + 1 - k);
        sbr->f_tablenoise[k] = sbr->f_tablelow[temp];
    }

    if (sbr_hf_calc_npatches(sbr) < 0)
        return -1;

    sbr_make_f_tablelim(sbr);

    sbr->data[0].f_indexnoise = 0;
#if !defined(FFMPEG_STM32H743_DRM_MONO)
    sbr->data[1].f_indexnoise = 0;
#endif

    return 0;
}

static av_always_inline void get_bits1_vector(GetBitContext *gb, uint8_t *vec,
                                              int elements)
{
    int i;
    for (i = 0; i < elements; i++) {
        vec[i] = get_bits1(gb);
    }
}

/** ceil(log2(index+1)) */
static const int8_t ceil_log2[] = {
    0, 1, 2, 2, 3, 3,
};

static int read_sbr_grid(SpectralBandReplication *sbr,
                         GetBitContext *gb, SBRData *ch_data, int numTimeSlots)
{
    int i;
    int bs_pointer = 0;
    int abs_bord_trail = numTimeSlots;
    int num_rel_lead, num_rel_trail;
    unsigned bs_num_env_old = ch_data->bs_num_env;
    int bs_frame_class, bs_num_env;

    ch_data->bs_freq_res[0] = ch_data->bs_freq_res[ch_data->bs_num_env];
    ch_data->bs_amp_res = sbr->bs_amp_res_header;
    ch_data->t_env_num_env_old = ch_data->t_env[bs_num_env_old];

    switch (bs_frame_class = get_bits(gb, 2)) {
    case FIXFIX:
        bs_num_env = 1 << get_bits(gb, 2);
        if (bs_num_env > (sbr->usac ? 8 : 5)) {
            av_log(sbr->logctx, AV_LOG_ERROR,
                   "Invalid bitstream, too many SBR envelopes in FIXFIX type SBR frame: %d\n",
                   bs_num_env);
            return -1;
        }
        ch_data->bs_num_env = bs_num_env;
        num_rel_lead                        = ch_data->bs_num_env - 1;
        if (ch_data->bs_num_env == 1)
            ch_data->bs_amp_res = 0;


        ch_data->t_env[0]                   = 0;
        ch_data->t_env[ch_data->bs_num_env] = abs_bord_trail;

        abs_bord_trail = (abs_bord_trail + (ch_data->bs_num_env >> 1)) /
                   ch_data->bs_num_env;
        for (i = 0; i < num_rel_lead; i++)
            ch_data->t_env[i + 1] = ch_data->t_env[i] + abs_bord_trail;

        ch_data->bs_freq_res[1] = get_bits1(gb);
        for (i = 1; i < ch_data->bs_num_env; i++)
            ch_data->bs_freq_res[i + 1] = ch_data->bs_freq_res[1];
        break;
    case FIXVAR:
        abs_bord_trail                     += get_bits(gb, 2);
        num_rel_trail                       = get_bits(gb, 2);
        ch_data->bs_num_env                 = num_rel_trail + 1;
        ch_data->t_env[0]                   = 0;
        ch_data->t_env[ch_data->bs_num_env] = abs_bord_trail;

        for (i = num_rel_trail; i > 0; i--)
            ch_data->t_env[i] = ch_data->t_env[i + 1] - 2 * get_bits(gb, 2) - 2;

        bs_pointer = get_bits(gb, ceil_log2[ch_data->bs_num_env]);

        for (i = 0; i < ch_data->bs_num_env; i++)
            ch_data->bs_freq_res[ch_data->bs_num_env - i] = get_bits1(gb);
        break;
    case VARFIX:
        ch_data->t_env[0]                   = get_bits(gb, 2);
        num_rel_lead                        = get_bits(gb, 2);
        ch_data->bs_num_env                 = num_rel_lead + 1;
        ch_data->t_env[ch_data->bs_num_env] = abs_bord_trail;

        for (i = 0; i < num_rel_lead; i++)
            ch_data->t_env[i + 1] = ch_data->t_env[i] + 2 * get_bits(gb, 2) + 2;

        bs_pointer = get_bits(gb, ceil_log2[ch_data->bs_num_env]);

        get_bits1_vector(gb, ch_data->bs_freq_res + 1, ch_data->bs_num_env);
        break;
    case VARVAR:
        ch_data->t_env[0]                   = get_bits(gb, 2);
        abs_bord_trail                     += get_bits(gb, 2);
        num_rel_lead                        = get_bits(gb, 2);
        num_rel_trail                       = get_bits(gb, 2);
        bs_num_env                          = num_rel_lead + num_rel_trail + 1;

        if (bs_num_env > 5) {
            av_log(sbr->logctx, AV_LOG_ERROR,
                   "Invalid bitstream, too many SBR envelopes in VARVAR type SBR frame: %d\n",
                   bs_num_env);
            return -1;
        }
        /* Make the bounds implied by the two-bit counts explicit for GCC. */
        if (bs_num_env < 1 || num_rel_trail < 0 || num_rel_trail >= bs_num_env)
            return AVERROR_INVALIDDATA;
        ch_data->bs_num_env = bs_num_env;

        ch_data->t_env[ch_data->bs_num_env] = abs_bord_trail;

        for (i = 0; i < num_rel_lead; i++)
            ch_data->t_env[i + 1] = ch_data->t_env[i] + 2 * get_bits(gb, 2) + 2;
        for (i = bs_num_env - 1; i >= bs_num_env - num_rel_trail; i--)
            ch_data->t_env[i] = ch_data->t_env[i + 1] - 2 * get_bits(gb, 2) - 2;

        bs_pointer = get_bits(gb, ceil_log2[ch_data->bs_num_env]);

        get_bits1_vector(gb, ch_data->bs_freq_res + 1, ch_data->bs_num_env);
        break;
    }
    ch_data->bs_frame_class = bs_frame_class;

    av_assert0(bs_pointer >= 0);
    if (bs_pointer > ch_data->bs_num_env + 1) {
        av_log(sbr->logctx, AV_LOG_ERROR,
               "Invalid bitstream, bs_pointer points to a middle noise border outside the time borders table: %d\n",
               bs_pointer);
        return -1;
    }

    for (i = 1; i <= ch_data->bs_num_env; i++) {
        if (ch_data->t_env[i-1] >= ch_data->t_env[i]) {
            av_log(sbr->logctx, AV_LOG_ERROR, "Not strictly monotone time borders\n");
            return -1;
        }
    }

    ch_data->bs_num_noise = (ch_data->bs_num_env > 1) + 1;

    ch_data->t_q[0]                     = ch_data->t_env[0];
    ch_data->t_q[ch_data->bs_num_noise] = ch_data->t_env[ch_data->bs_num_env];
    if (ch_data->bs_num_noise > 1) {
        int idx;
        if (ch_data->bs_frame_class == FIXFIX) {
            idx = ch_data->bs_num_env >> 1;
        } else if (ch_data->bs_frame_class & 1) { // FIXVAR or VARVAR
            idx = ch_data->bs_num_env - FFMAX(bs_pointer - 1, 1);
        } else { // VARFIX
            if (!bs_pointer)
                idx = 1;
            else if (bs_pointer == 1)
                idx = ch_data->bs_num_env - 1;
            else // bs_pointer > 1
                idx = bs_pointer - 1;
        }
        ch_data->t_q[1] = ch_data->t_env[idx];
    }

    ch_data->e_a[0] = -(ch_data->e_a[1] != bs_num_env_old); // l_APrev
    ch_data->e_a[1] = -1;
    if ((ch_data->bs_frame_class & 1) && bs_pointer) { // FIXVAR or VARVAR and bs_pointer != 0
        ch_data->e_a[1] = ch_data->bs_num_env + 1 - bs_pointer;
    } else if ((ch_data->bs_frame_class == 2) && (bs_pointer > 1)) // VARFIX and bs_pointer > 1
        ch_data->e_a[1] = bs_pointer - 1;

    return 0;
}

#if !defined(FFMPEG_STM32H743_DRM_MONO)
static void copy_sbr_grid(SBRData *dst, const SBRData *src) {
    //These variables are saved from the previous frame rather than copied
    dst->bs_freq_res[0]    = dst->bs_freq_res[dst->bs_num_env];
    dst->t_env_num_env_old = dst->t_env[dst->bs_num_env];
    dst->e_a[0]            = -(dst->e_a[1] != dst->bs_num_env);

    //These variables are read from the bitstream and therefore copied
    memcpy(dst->bs_freq_res+1, src->bs_freq_res+1, sizeof(dst->bs_freq_res)-sizeof(*dst->bs_freq_res));
    memcpy(dst->t_env,         src->t_env,         sizeof(dst->t_env));
    memcpy(dst->t_q,           src->t_q,           sizeof(dst->t_q));
    dst->bs_num_env        = src->bs_num_env;
    dst->bs_amp_res        = src->bs_amp_res;
    dst->bs_num_noise      = src->bs_num_noise;
    dst->bs_frame_class    = src->bs_frame_class;
    dst->e_a[1]            = src->e_a[1];
}
#endif

/// Read how the envelope and noise floor data is delta coded
static void read_sbr_dtdf(SpectralBandReplication *sbr, GetBitContext *gb,
                          SBRData *ch_data, int indep_flag)
{
    if (sbr->usac) {
        if (indep_flag) {
            ch_data->bs_df_env[0] = 0;
            get_bits1_vector(gb, &ch_data->bs_df_env[1], ch_data->bs_num_env - 1);
        } else {
            get_bits1_vector(gb, ch_data->bs_df_env, ch_data->bs_num_env);
        }

        if (indep_flag) {
            ch_data->bs_df_noise[0] = 0;
            get_bits1_vector(gb, &ch_data->bs_df_noise[1], ch_data->bs_num_noise - 1);
        } else {
            get_bits1_vector(gb, ch_data->bs_df_noise, ch_data->bs_num_noise);
        }
    } else {
        get_bits1_vector(gb, ch_data->bs_df_env,   ch_data->bs_num_env);
        get_bits1_vector(gb, ch_data->bs_df_noise, ch_data->bs_num_noise);
    }
}

/// Read inverse filtering data
static void read_sbr_invf(SpectralBandReplication *sbr, GetBitContext *gb,
                          SBRData *ch_data)
{
    int i;

    memcpy(ch_data->bs_invf_mode[1], ch_data->bs_invf_mode[0], 5 * sizeof(uint8_t));
    for (i = 0; i < sbr->n_q; i++)
        ch_data->bs_invf_mode[0][i] = get_bits(gb, 2);
}

static int read_sbr_envelope(SpectralBandReplication *sbr, GetBitContext *gb,
                             SBRData *ch_data, int ch)
{
    int bits;
    int i, j, k;
    int envelope_error = sbr->frame_error ||
                         (sbr->frame_error_prev && ch_data->bs_df_env[0]);
    const VLCElem *t_huff, *f_huff;
    const int delta = (ch == 1 && sbr->bs_coupling == 1) + 1;
    const int odd = sbr->n[1] & 1;
    const unsigned max_energy = ch_data->bs_amp_res ? 35 : 70;

    if (sbr->bs_coupling && ch) {
        if (ch_data->bs_amp_res) {
            bits   = 5;
            t_huff = ff_aac_sbr_vlc[T_HUFFMAN_ENV_BAL_3_0DB];
            f_huff = ff_aac_sbr_vlc[F_HUFFMAN_ENV_BAL_3_0DB];
        } else {
            bits   = 6;
            t_huff = ff_aac_sbr_vlc[T_HUFFMAN_ENV_BAL_1_5DB];
            f_huff = ff_aac_sbr_vlc[F_HUFFMAN_ENV_BAL_1_5DB];
        }
    } else {
        if (ch_data->bs_amp_res) {
            bits   = 6;
            t_huff = ff_aac_sbr_vlc[T_HUFFMAN_ENV_3_0DB];
            f_huff = ff_aac_sbr_vlc[F_HUFFMAN_ENV_3_0DB];
        } else {
            bits   = 7;
            t_huff = ff_aac_sbr_vlc[T_HUFFMAN_ENV_1_5DB];
            f_huff = ff_aac_sbr_vlc[F_HUFFMAN_ENV_1_5DB];
        }
    }

    for (i = 0; i < ch_data->bs_num_env; i++) {
        if (ch_data->bs_df_env[i]) {
            // bs_freq_res[0] == bs_freq_res[bs_num_env] from prev frame
            if (ch_data->bs_freq_res[i + 1] == ch_data->bs_freq_res[i]) {
                for (j = 0; j < sbr->n[ch_data->bs_freq_res[i + 1]]; j++) {
                    ch_data->env_facs_q[i + 1][j] = ch_data->env_facs_q[i][j] + delta * get_vlc2(gb, t_huff, 9, 3);
                }
            } else if (ch_data->bs_freq_res[i + 1]) {
                for (j = 0; j < sbr->n[ch_data->bs_freq_res[i + 1]]; j++) {
                    k = (j + odd) >> 1; // find k such that f_tablelow[k] <= f_tablehigh[j] < f_tablelow[k + 1]
                    ch_data->env_facs_q[i + 1][j] = ch_data->env_facs_q[i][k] + delta * get_vlc2(gb, t_huff, 9, 3);
                }
            } else {
                for (j = 0; j < sbr->n[ch_data->bs_freq_res[i + 1]]; j++) {
                    k = j ? 2*j - odd : 0; // find k such that f_tablehigh[k] == f_tablelow[j]
                    ch_data->env_facs_q[i + 1][j] = ch_data->env_facs_q[i][k] + delta * get_vlc2(gb, t_huff, 9, 3);
                }
            }
        } else {
            ch_data->env_facs_q[i + 1][0] = delta * get_bits(gb, bits); // bs_env_start_value_balance
            for (j = 1; j < sbr->n[ch_data->bs_freq_res[i + 1]]; j++) {
                ch_data->env_facs_q[i + 1][j] = ch_data->env_facs_q[i + 1][j - 1] + delta * get_vlc2(gb, f_huff, 9, 3);
            }
        }
        if (sbr->usac) {
            if (sbr->inter_tes) {
                ch_data->temp_shape[i] = get_bits(gb, 1);
                if (ch_data->temp_shape[i])
                    ch_data->temp_shape_mode[i] = get_bits(gb, 2);
            }
        }
    }

    /* FDK validates every reconstructed factor, notably the initial
     * absolute value of a frequency-coded envelope. */
    for (i = 0; i < ch_data->bs_num_env; i++)
        for (j = 0; j < sbr->n[ch_data->bs_freq_res[i + 1]]; j++)
            envelope_error |= ch_data->env_facs_q[i + 1][j] > max_energy;

    if (envelope_error) {
        sbr->frame_error = 1;
        av_log(sbr->logctx, AV_LOG_WARNING,
               "Invalid SBR envelope energy; concealing high band\n");
    } else {
        //assign 0th elements of env_facs_q from last elements
        memcpy(ch_data->env_facs_q[0], ch_data->env_facs_q[ch_data->bs_num_env],
               sizeof(ch_data->env_facs_q[0]));
    }

    return 0;
}

static int read_sbr_noise(SpectralBandReplication *sbr, GetBitContext *gb,
                           SBRData *ch_data, int ch)
{
    int i, j;
    const VLCElem *t_huff, *f_huff;
    int delta = (ch == 1 && sbr->bs_coupling == 1) + 1;

    if (sbr->bs_coupling && ch) {
        t_huff = ff_aac_sbr_vlc[T_HUFFMAN_NOISE_BAL_3_0DB];
        f_huff = ff_aac_sbr_vlc[F_HUFFMAN_ENV_BAL_3_0DB];
    } else {
        t_huff = ff_aac_sbr_vlc[T_HUFFMAN_NOISE_3_0DB];
        f_huff = ff_aac_sbr_vlc[F_HUFFMAN_ENV_3_0DB];
    }

    if (sbr->usac) {
        int levels[3][5];

        for (j = 0; j < sbr->n_q; j++)
            levels[0][j] = ch_data->noise_facs_q[0][j];

        /* USAC limits noise levels after reconstructing both envelopes.
         * Keep the accumulators signed and unclipped until then so
         * underflow and saturation cannot change subsequent deltas. */
        for (i = 0; i < ch_data->bs_num_noise; i++) {
            if (ch_data->bs_df_noise[i]) {
                for (j = 0; j < sbr->n_q; j++)
                    levels[i + 1][j] = levels[i][j] + delta * get_vlc2(gb, t_huff, 9, 2);
            } else {
                levels[i + 1][0] = delta * get_bits(gb, 5);
                for (j = 1; j < sbr->n_q; j++)
                    levels[i + 1][j] = levels[i + 1][j - 1] + delta * get_vlc2(gb, f_huff, 9, 3);
            }
        }
        for (i = 0; i < ch_data->bs_num_noise; i++)
            for (j = 0; j < sbr->n_q; j++)
                ch_data->noise_facs_q[i + 1][j] = av_clip(levels[i + 1][j], 0, 35);
    } else {
        for (i = 0; i < ch_data->bs_num_noise; i++) {
            if (ch_data->bs_df_noise[i]) {
                for (j = 0; j < sbr->n_q; j++) {
                    ch_data->noise_facs_q[i + 1][j] = ch_data->noise_facs_q[i][j] + delta * get_vlc2(gb, t_huff, 9, 2);
                    if (ch_data->noise_facs_q[i + 1][j] > 30U) {
                        av_log(sbr->logctx, AV_LOG_ERROR, "noise_facs_q %d is invalid\n", ch_data->noise_facs_q[i + 1][j]);
                        return AVERROR_INVALIDDATA;
                    }
                }
            } else {
                ch_data->noise_facs_q[i + 1][0] = delta * get_bits(gb, 5); // bs_noise_start_value_balance or bs_noise_start_value_level
                for (j = 1; j < sbr->n_q; j++) {
                    ch_data->noise_facs_q[i + 1][j] = ch_data->noise_facs_q[i + 1][j - 1] + delta * get_vlc2(gb, f_huff, 9, 3);
                    if (ch_data->noise_facs_q[i + 1][j] > 30U) {
                        av_log(sbr->logctx, AV_LOG_ERROR, "noise_facs_q %d is invalid\n", ch_data->noise_facs_q[i + 1][j]);
                        return AVERROR_INVALIDDATA;
                    }
                }
            }
        }
    }

    //assign 0th elements of noise_facs_q from last elements
    memcpy(ch_data->noise_facs_q[0], ch_data->noise_facs_q[ch_data->bs_num_noise],
           sizeof(ch_data->noise_facs_q[0]));
    return 0;
}

/* FDK's leanSbrConcealment(): replace an invalid delta-decoded envelope with
 * one full-frame, high-resolution envelope that moves the last valid energy
 * one quantizer step toward silence.  Keeping the previous quantized row is
 * essential: accepting the corrupt row as future delta history makes a single
 * bad AU poison every following dependent AU. */
#if !USE_FIXED
static void conceal_sbr_envelope(SpectralBandReplication *sbr,
                                 SBRData *ch_data, int ch,
                                 int previous_amp_res,
                                 const uint8_t previous_noise[5])
{
    const int previous_res = ch_data->bs_freq_res[0];
    const int odd = sbr->n[1] & 1;
    int target = sbr->bs_coupling && ch ? 12 : 0;
    int step = 1;

    if (!sbr->bs_amp_res_header) {
        target <<= 1;
        step <<= 1;
    }

    for (int j = 0; j < sbr->n[1]; j++) {
        const int k = previous_res ? j : (j + odd) >> 1;
        const int previous = ch_data->env_facs_q[0][k];
        ch_data->env_facs_q[1][j] = previous > target
                                  ? FFMAX(previous - step, target)
                                  : FFMIN(previous + step, target);
    }
    memcpy(ch_data->env_facs_q[0], ch_data->env_facs_q[1],
           sizeof(ch_data->env_facs_q[0]));

    memcpy(ch_data->noise_facs_q[0], previous_noise,
           sizeof(ch_data->noise_facs_q[0]));
    memcpy(ch_data->noise_facs_q[1], previous_noise,
           sizeof(ch_data->noise_facs_q[1]));
    memcpy(ch_data->bs_invf_mode[0], ch_data->bs_invf_mode[1],
           sizeof(ch_data->bs_invf_mode[0]));
    memset(ch_data->bs_add_harmonic, 0, sizeof(ch_data->bs_add_harmonic));
    ch_data->bs_add_harmonic_flag = 0;

    ch_data->bs_num_env = 1;
    ch_data->bs_num_noise = 1;
    ch_data->bs_frame_class = FIXFIX;
    ch_data->bs_amp_res = previous_amp_res;
    ch_data->bs_freq_res[1] = 1;
    ch_data->bs_df_env[0] = 1;
    ch_data->bs_df_noise[0] = 1;
    ch_data->t_env[0] = 0;
    ch_data->t_env[1] = 16;
    ch_data->t_q[0] = 0;
    ch_data->t_q[1] = 16;
    ch_data->e_a[0] = -1;
    ch_data->e_a[1] = -1;
}
#endif

static void read_sbr_extension(SpectralBandReplication *sbr, GetBitContext *gb,
                               int bs_extension_id, int *num_bits_left,
                               int ps_allowed, int *ps_found)
{
    switch (bs_extension_id) {
    case EXTENSION_ID_PS:
#if defined(FFMPEG_STM32H743_DRM_MONO)
        av_log(sbr->logctx, AV_LOG_ERROR,
               "Parametric Stereo is disabled by the STM32 DRM mono profile.\n");
        skip_bits_long(gb, *num_bits_left);
        *num_bits_left = 0;
#else
        if (!ps_allowed) {
            av_log(sbr->logctx, AV_LOG_ERROR, "Parametric Stereo signaled to be not-present but was found in the bitstream.\n");
            skip_bits_long(gb, *num_bits_left); // bs_fill_bits
            *num_bits_left = 0;
        } else {
            *num_bits_left -= ff_ps_read_data(sbr->logctx, gb, &sbr->ps.common, *num_bits_left);
            *ps_found = 1;
        }
#endif
        break;
    default:
        // some files contain 0-padding
        if (bs_extension_id || *num_bits_left > 16 || show_bits(gb, *num_bits_left))
            avpriv_request_sample(sbr->logctx, "Reserved SBR extensions");
        skip_bits_long(gb, *num_bits_left); // bs_fill_bits
        *num_bits_left = 0;
        break;
    }
}

static int read_sbr_single_channel_element(SpectralBandReplication *sbr,
                                           GetBitContext *gb, int numTimeSlots,
                                           int indep_flag)
{
    int ret;

    if (!sbr->usac && get_bits1(gb)) // bs_data_extra
        skip_bits(gb, 4); // bs_reserved

    if (read_sbr_grid(sbr, gb, &sbr->data[0], numTimeSlots))
        return -1;
    read_sbr_dtdf(sbr, gb, &sbr->data[0], indep_flag);
    read_sbr_invf(sbr, gb, &sbr->data[0]);
    if((ret = read_sbr_envelope(sbr, gb, &sbr->data[0], 0)) < 0)
        return ret;
    if((ret = read_sbr_noise(sbr, gb, &sbr->data[0], 0)) < 0)
        return ret;

    if ((sbr->data[0].bs_add_harmonic_flag = get_bits1(gb)))
        get_bits1_vector(gb, sbr->data[0].bs_add_harmonic, sbr->n[1]);

    return 0;
}

#if !defined(FFMPEG_STM32H743_DRM_MONO)
static int read_sbr_channel_pair_element(SpectralBandReplication *sbr,
                                         GetBitContext *gb, int numTimeSlots)
{
    int ret;

    if (get_bits1(gb))    // bs_data_extra
        skip_bits(gb, 8); // bs_reserved

    if ((sbr->bs_coupling = get_bits1(gb))) {
        if (read_sbr_grid(sbr, gb, &sbr->data[0], numTimeSlots))
            return -1;
        copy_sbr_grid(&sbr->data[1], &sbr->data[0]);
        read_sbr_dtdf(sbr, gb, &sbr->data[0], 0);
        read_sbr_dtdf(sbr, gb, &sbr->data[1], 0);
        read_sbr_invf(sbr, gb, &sbr->data[0]);
        memcpy(sbr->data[1].bs_invf_mode[1], sbr->data[1].bs_invf_mode[0], sizeof(sbr->data[1].bs_invf_mode[0]));
        memcpy(sbr->data[1].bs_invf_mode[0], sbr->data[0].bs_invf_mode[0], sizeof(sbr->data[1].bs_invf_mode[0]));
        if((ret = read_sbr_envelope(sbr, gb, &sbr->data[0], 0)) < 0)
            return ret;
        if((ret = read_sbr_noise(sbr, gb, &sbr->data[0], 0)) < 0)
            return ret;
        if((ret = read_sbr_envelope(sbr, gb, &sbr->data[1], 1)) < 0)
            return ret;
        if((ret = read_sbr_noise(sbr, gb, &sbr->data[1], 1)) < 0)
            return ret;
    } else {
        if (read_sbr_grid(sbr, gb, &sbr->data[0], numTimeSlots) ||
            read_sbr_grid(sbr, gb, &sbr->data[1], numTimeSlots))
            return -1;
        read_sbr_dtdf(sbr, gb, &sbr->data[0], 0);
        read_sbr_dtdf(sbr, gb, &sbr->data[1], 0);
        read_sbr_invf(sbr, gb, &sbr->data[0]);
        read_sbr_invf(sbr, gb, &sbr->data[1]);
        if((ret = read_sbr_envelope(sbr, gb, &sbr->data[0], 0)) < 0)
            return ret;
        if((ret = read_sbr_envelope(sbr, gb, &sbr->data[1], 1)) < 0)
            return ret;
        if((ret = read_sbr_noise(sbr, gb, &sbr->data[0], 0)) < 0)
            return ret;
        if((ret = read_sbr_noise(sbr, gb, &sbr->data[1], 1)) < 0)
            return ret;
    }

    if ((sbr->data[0].bs_add_harmonic_flag = get_bits1(gb)))
        get_bits1_vector(gb, sbr->data[0].bs_add_harmonic, sbr->n[1]);
    if ((sbr->data[1].bs_add_harmonic_flag = get_bits1(gb)))
        get_bits1_vector(gb, sbr->data[1].bs_add_harmonic, sbr->n[1]);

    return 0;
}
#endif

static unsigned int read_sbr_data(SpectralBandReplication *sbr,
                                  GetBitContext *gb, int id_aac, int numTimeSlots,
                                  int ps_allowed, int *ps_found)
{
    unsigned int cnt = get_bits_count(gb);

    sbr->id_aac = id_aac;
    sbr->ready_for_dequant = 1;

    if (id_aac == TYPE_SCE || id_aac == TYPE_CCE) {
        if (read_sbr_single_channel_element(sbr, gb, numTimeSlots, 0)) {
            sbr_turnoff(sbr);
            return get_bits_count(gb) - cnt;
        }
#if !defined(FFMPEG_STM32H743_DRM_MONO)
    } else if (id_aac == TYPE_CPE) {
        if (read_sbr_channel_pair_element(sbr, gb, numTimeSlots)) {
            sbr_turnoff(sbr);
            return get_bits_count(gb) - cnt;
        }
#endif
    } else {
        av_log(sbr->logctx, AV_LOG_ERROR,
            "Invalid bitstream - cannot apply SBR to element type %d\n", id_aac);
        sbr_turnoff(sbr);
        return get_bits_count(gb) - cnt;
    }
    if (get_bits1(gb)) { // bs_extended_data
        int num_bits_left = get_bits(gb, 4); // bs_extension_size
        if (num_bits_left == 15)
            num_bits_left += get_bits(gb, 8); // bs_esc_count

        num_bits_left <<= 3;
        while (num_bits_left > 7) {
            num_bits_left -= 2;
            read_sbr_extension(sbr, gb, get_bits(gb, 2), &num_bits_left,
                               ps_allowed, ps_found); // bs_extension_id
        }
        if (num_bits_left < 0) {
            av_log(sbr->logctx, AV_LOG_ERROR, "SBR Extension over read.\n");
        }
        if (num_bits_left > 0)
            skip_bits(gb, num_bits_left);
    }

    return get_bits_count(gb) - cnt;
}

#if !USE_FIXED
typedef struct SBRHeaderSnapshot {
    SpectrumParameters spectrum_params;
    int bs_amp_res_header;
    int bs_sbr_preprocessing;
    unsigned bs_limiter_bands;
    unsigned bs_limiter_gains;
    unsigned bs_interpol_freq;
    unsigned bs_smoothing_mode;
    AAC_SIGNE k[5];
    AAC_SIGNE kx[2];
    AAC_SIGNE m[2];
    AAC_SIGNE n_master;
    AAC_SIGNE n[2];
    AAC_SIGNE n_q;
    AAC_SIGNE n_lim;
    AAC_SIGNE num_patches;
    uint16_t f_master[49];
    uint16_t f_tablelow[25];
    uint16_t f_tablehigh[49];
    uint16_t f_tablenoise[6];
    uint16_t f_tablelim[30];
    uint8_t patch_num_subbands[6];
    uint8_t patch_start_subband[6];
} SBRHeaderSnapshot;

static void save_sbr_header(const SpectralBandReplication *sbr,
                            SBRHeaderSnapshot *snapshot)
{
    snapshot->spectrum_params = sbr->spectrum_params;
    snapshot->bs_amp_res_header = sbr->bs_amp_res_header;
    snapshot->bs_sbr_preprocessing = sbr->bs_sbr_preprocessing;
    snapshot->bs_limiter_bands = sbr->bs_limiter_bands;
    snapshot->bs_limiter_gains = sbr->bs_limiter_gains;
    snapshot->bs_interpol_freq = sbr->bs_interpol_freq;
    snapshot->bs_smoothing_mode = sbr->bs_smoothing_mode;
    memcpy(snapshot->k, sbr->k, sizeof(snapshot->k));
    memcpy(snapshot->kx, sbr->kx, sizeof(snapshot->kx));
    memcpy(snapshot->m, sbr->m, sizeof(snapshot->m));
    snapshot->n_master = sbr->n_master;
    memcpy(snapshot->n, sbr->n, sizeof(snapshot->n));
    snapshot->n_q = sbr->n_q;
    snapshot->n_lim = sbr->n_lim;
    snapshot->num_patches = sbr->num_patches;
    memcpy(snapshot->f_master, sbr->f_master, sizeof(snapshot->f_master));
    memcpy(snapshot->f_tablelow, sbr->f_tablelow, sizeof(snapshot->f_tablelow));
    memcpy(snapshot->f_tablehigh, sbr->f_tablehigh, sizeof(snapshot->f_tablehigh));
    memcpy(snapshot->f_tablenoise, sbr->f_tablenoise, sizeof(snapshot->f_tablenoise));
    memcpy(snapshot->f_tablelim, sbr->f_tablelim, sizeof(snapshot->f_tablelim));
    memcpy(snapshot->patch_num_subbands, sbr->patch_num_subbands,
           sizeof(snapshot->patch_num_subbands));
    memcpy(snapshot->patch_start_subband, sbr->patch_start_subband,
           sizeof(snapshot->patch_start_subband));
}

static void restore_sbr_header(SpectralBandReplication *sbr,
                               const SBRHeaderSnapshot *snapshot)
{
    sbr->spectrum_params = snapshot->spectrum_params;
    sbr->bs_amp_res_header = snapshot->bs_amp_res_header;
    sbr->bs_sbr_preprocessing = snapshot->bs_sbr_preprocessing;
    sbr->bs_limiter_bands = snapshot->bs_limiter_bands;
    sbr->bs_limiter_gains = snapshot->bs_limiter_gains;
    sbr->bs_interpol_freq = snapshot->bs_interpol_freq;
    sbr->bs_smoothing_mode = snapshot->bs_smoothing_mode;
    memcpy(sbr->k, snapshot->k, sizeof(snapshot->k));
    memcpy(sbr->kx, snapshot->kx, sizeof(snapshot->kx));
    memcpy(sbr->m, snapshot->m, sizeof(snapshot->m));
    sbr->n_master = snapshot->n_master;
    memcpy(sbr->n, snapshot->n, sizeof(snapshot->n));
    sbr->n_q = snapshot->n_q;
    sbr->n_lim = snapshot->n_lim;
    sbr->num_patches = snapshot->num_patches;
    memcpy(sbr->f_master, snapshot->f_master, sizeof(snapshot->f_master));
    memcpy(sbr->f_tablelow, snapshot->f_tablelow, sizeof(snapshot->f_tablelow));
    memcpy(sbr->f_tablehigh, snapshot->f_tablehigh, sizeof(snapshot->f_tablehigh));
    memcpy(sbr->f_tablenoise, snapshot->f_tablenoise, sizeof(snapshot->f_tablenoise));
    memcpy(sbr->f_tablelim, snapshot->f_tablelim, sizeof(snapshot->f_tablelim));
    memcpy(sbr->patch_num_subbands, snapshot->patch_num_subbands,
           sizeof(snapshot->patch_num_subbands));
    memcpy(sbr->patch_start_subband, snapshot->patch_start_subband,
           sizeof(snapshot->patch_start_subband));
}
#endif

static int sbr_reset(SpectralBandReplication *sbr)
{
    int err;
    err = sbr_make_f_master(sbr, &sbr->spectrum_params);
    if (err >= 0)
        err = sbr_make_f_derived(sbr);
    return err;
}

int AAC_RENAME(ff_sbr_decode_extension)(SpectralBandReplication *sbr,
                                        GetBitContext *gb_host, int crc,
                                        int cnt, int id_aac, int fl960,
                                        int ps_allowed, int *ps_found)
{
    unsigned int num_sbr_bits = 0, num_align_bits;
    unsigned bytes_read;
    GetBitContext gbc = *gb_host, *gb = &gbc;
    int numTimeSlots = fl960 ? 15 : 16;
    skip_bits_long(gb_host, cnt*8 - 4);

    sbr->reset = 0;

    if (crc) {
        skip_bits(gb, 10); // bs_sbr_crc_bits; TODO - implement CRC check
        num_sbr_bits += 10;
    }

    //Save some state from the previous frame.
    sbr->kx[0] = sbr->kx[1];
    sbr->m[0] = sbr->m[1];
    sbr->kx_and_m_pushed = 1;

    num_sbr_bits++;
    if (get_bits1(gb)) // bs_header_flag
        num_sbr_bits += read_sbr_header(sbr, gb, 0);

    if (sbr->reset && sbr_reset(sbr) < 0) {
        av_log(sbr->logctx, AV_LOG_ERROR,
               "SBR reset failed. Switching SBR to pure upsampling mode.\n");
        sbr_turnoff(sbr);
    }

    if (sbr->start)
        num_sbr_bits += read_sbr_data(sbr, gb, id_aac, numTimeSlots,
                                      ps_allowed, ps_found);

    num_align_bits = ((cnt << 3) - 4 - num_sbr_bits) & 7;
    bytes_read = ((num_sbr_bits + num_align_bits + 4) >> 3);

    if (bytes_read > cnt) {
        av_log(sbr->logctx, AV_LOG_ERROR,
               "Expected to read %d SBR bytes actually read %d.\n", cnt, bytes_read);
        sbr_turnoff(sbr);
    }
    return cnt;
}

int AAC_RENAME(ff_aac_sbr_decode_extension)(AACDecContext *ac, ChannelElement *che,
                                            GetBitContext *gb, int crc,
                                            int cnt, int id_aac, int fl960)
{
    SpectralBandReplication *sbr = get_sbr(che);
    int ps_found = 0;
    int ret;

    if (!sbr->sample_rate)
        sbr->sample_rate = 2 * ac->oc[1].m4ac.sample_rate; //TODO use the nominal sample rate for arbitrary sample rate support
    if (!ac->oc[1].m4ac.ext_sample_rate)
        ac->oc[1].m4ac.ext_sample_rate = 2 * ac->oc[1].m4ac.sample_rate;

    ret = AAC_RENAME(ff_sbr_decode_extension)(sbr, gb, crc, cnt, id_aac, fl960,
                                              ac->oc[1].m4ac.ps, &ps_found);
    if (ps_found) {
        ac->avctx->profile = AV_PROFILE_AAC_HE_V2;
        // ensure the warning is not printed if PS extension is present
        ac->warned_he_aac_mono = 1;
    }

    return ret;
}

#if !USE_FIXED
static void copy_usac_default_header(SpectralBandReplication *sbr,
                                     AACUsacElemConfig *ue)
{
    sbr->inter_tes = ue->sbr.bs_intertes;

    sbr->spectrum_params.bs_start_freq = ue->sbr.dflt.start_freq;
    sbr->spectrum_params.bs_stop_freq = ue->sbr.dflt.stop_freq;

    sbr->spectrum_params.bs_freq_scale = ue->sbr.dflt.freq_scale;
    sbr->spectrum_params.bs_alter_scale = ue->sbr.dflt.alter_scale;
    sbr->spectrum_params.bs_noise_bands = ue->sbr.dflt.noise_bands;

    sbr->bs_limiter_bands = ue->sbr.dflt.limiter_bands;
    sbr->bs_limiter_gains = ue->sbr.dflt.limiter_gains;
    sbr->bs_interpol_freq = ue->sbr.dflt.interpol_freq;
    sbr->bs_smoothing_mode = ue->sbr.dflt.smoothing_mode;
}

int ff_aac_sbr_config_usac(AACDecContext *ac, ChannelElement *che,
                           AACUsacElemConfig *ue)
{
    SpectralBandReplication *sbr = get_sbr(che);
    /* coreSbrFrameLengthIndex 2 carries 768 core samples for a 2048-sample
     * output frame.  USAC eSBR analyzes that signal with a 24-band QMF while
     * retaining the normal 32 time slots and 64-band synthesis bank. */
    sbr->analysis_bands = ue->sbr.ratio == 2 ? 24 :
                          ue->sbr.ratio == 4 ? 16 : 32;
    sbr_turnoff(sbr);
    return 0;
}

static int read_usac_sbr_data(AACDecContext *ac, SpectralBandReplication *sbr,
                              AACUsacElemConfig *ue, GetBitContext *gb,
                              int sbr_ch, int indep_flag)
{
    int ret;
    int previous_amp_res[2];
    uint8_t previous_noise[2][5];
    SBRHeaderSnapshot previous_header;
    const int previous_start = sbr->start;
    int info_present = 1;
    int header_present = 1;

    save_sbr_header(sbr, &previous_header);
    sbr->reset = 0;
    sbr->usac = 1;
    sbr->frame_error_prev = sbr->frame_error;
    sbr->frame_error = 0;
    for (int ch = 0; ch < sbr_ch; ch++) {
        previous_amp_res[ch] = sbr->data[ch].bs_amp_res;
        memcpy(previous_noise[ch], sbr->data[ch].noise_facs_q[0],
               sizeof(previous_noise[ch]));
    }

    sbr->sample_rate = ac->oc[1].m4ac.ext_sample_rate;
    sbr->id_aac = sbr_ch == 2 ? TYPE_CPE : TYPE_SCE;

    if (!indep_flag) {
        info_present = get_bits1(gb);
        if (info_present)
            header_present = get_bits1(gb);
        else
            header_present = 0;
    }

    if (info_present) {
        /* SbrInfo() */
        const int old_xover_band = sbr->spectrum_params.bs_xover_band;
        sbr->bs_amp_res_header = get_bits1(gb);
        sbr->spectrum_params.bs_xover_band = get_bits(gb, 4);
        sbr->bs_sbr_preprocessing = get_bits1(gb);
        if (sbr->spectrum_params.bs_xover_band != old_xover_band)
            sbr->reset = 1;
        /* if (bs_pvc) ... */
    }

    if (header_present) {
        if (get_bits1(gb)) {
            int old_bs_limiter_bands = sbr->bs_limiter_bands;
            SpectrumParameters old_spectrum_params;
            memcpy(&old_spectrum_params, &sbr->spectrum_params,
                   sizeof(SpectrumParameters));

            copy_usac_default_header(sbr, ue);
            // Check if spectrum parameters changed
            if (memcmp(&old_spectrum_params, &sbr->spectrum_params,
                       sizeof(SpectrumParameters)))
                sbr->reset = 1;

            if (sbr->bs_limiter_bands != old_bs_limiter_bands && !sbr->reset)
                sbr_make_f_tablelim(sbr);
        } else {
            read_sbr_header(sbr, gb, 1);
        }

        sbr->start = 1;
    }
    //Save some state from the previous frame.
    sbr->kx[0] = sbr->kx[1];
    sbr->m[0] = sbr->m[1];
    sbr->kx_and_m_pushed = 1;

    if (!sbr->start) {
        /* A dependent frame at tune-in has no SBR frequency tables yet.
         * Preserve the core audio by running the QMF in upsampling mode. */
        return 0;
    }

    if (sbr->reset && sbr_reset(sbr) < 0) {
        /* FDK's sbrDecoder_Parse() stops at a failed HeaderUpdate(), restores
         * the previous frame data, and returns SBRDEC_PARSE_ERROR.  Continuing
         * to parse the corrupt remainder with an old header advances unrelated
         * SBR state and can poison otherwise independent following AUs. */
        av_log(sbr->logctx, AV_LOG_WARNING,
               "Invalid USAC SBR header; rejecting access unit\n");
        restore_sbr_header(sbr, &previous_header);
        sbr->start = previous_start;
        sbr->reset = 0;
        sbr->frame_error = 1;
        return AVERROR_INVALIDDATA;
    }
    sbr->ready_for_dequant = 1;

    if (sbr_ch == 1) {
        ret = read_sbr_single_channel_element(sbr, gb, 16, indep_flag);
        if (ret < 0)
            return ret;
#if !defined(FFMPEG_STM32H743_DRM_MONO)
    } else if (get_bits1(gb)) { /* bs_coupling == 1 */
        sbr->bs_coupling = 1;

        /* if (harmonicSBR) ... */

        if (read_sbr_grid(sbr, gb, &sbr->data[0], 16))
            return -1;
        copy_sbr_grid(&sbr->data[1], &sbr->data[0]);

        read_sbr_dtdf(sbr, gb, &sbr->data[0], indep_flag);
        read_sbr_dtdf(sbr, gb, &sbr->data[1], indep_flag);

        read_sbr_invf(sbr, gb, &sbr->data[0]);
        memcpy(sbr->data[1].bs_invf_mode[1], sbr->data[1].bs_invf_mode[0],
               sizeof(sbr->data[1].bs_invf_mode[0]));
        memcpy(sbr->data[1].bs_invf_mode[0], sbr->data[0].bs_invf_mode[0],
               sizeof(sbr->data[1].bs_invf_mode[0]));

        if ((ret = read_sbr_envelope(sbr, gb, &sbr->data[0], 0)) < 0)
            return ret;
        if ((ret = read_sbr_noise(sbr, gb, &sbr->data[0], 0)) < 0)
            return ret;

        if ((ret = read_sbr_envelope(sbr, gb, &sbr->data[1], 1)) < 0)
            return ret;
        if ((ret = read_sbr_noise(sbr, gb, &sbr->data[1], 1)) < 0)
            return ret;

        if ((sbr->data[0].bs_add_harmonic_flag = get_bits1(gb)))
            get_bits1_vector(gb, sbr->data[0].bs_add_harmonic, sbr->n[1]);
        if ((sbr->data[1].bs_add_harmonic_flag = get_bits1(gb)))
            get_bits1_vector(gb, sbr->data[1].bs_add_harmonic, sbr->n[1]);
    } else { /* bs_coupling == 0 */
        sbr->bs_coupling = 0;

        /* if (harmonicSBR) ... */

        if (read_sbr_grid(sbr, gb, &sbr->data[0], 16))
            return -1;
        if (read_sbr_grid(sbr, gb, &sbr->data[1], 16))
            return -1;

        read_sbr_dtdf(sbr, gb, &sbr->data[0], indep_flag);
        read_sbr_dtdf(sbr, gb, &sbr->data[1], indep_flag);

        read_sbr_invf(sbr, gb, &sbr->data[0]);
        read_sbr_invf(sbr, gb, &sbr->data[1]);

        if ((ret = read_sbr_envelope(sbr, gb, &sbr->data[0], 0)) < 0)
            return ret;
        if ((ret = read_sbr_envelope(sbr, gb, &sbr->data[1], 1)) < 0)
            return ret;

        if ((ret = read_sbr_noise(sbr, gb, &sbr->data[0], 0)) < 0)
            return ret;
        if ((ret = read_sbr_noise(sbr, gb, &sbr->data[1], 1)) < 0)
            return ret;

        if ((sbr->data[0].bs_add_harmonic_flag = get_bits1(gb)))
            get_bits1_vector(gb, sbr->data[0].bs_add_harmonic, sbr->n[1]);
        if ((sbr->data[1].bs_add_harmonic_flag = get_bits1(gb)))
            get_bits1_vector(gb, sbr->data[1].bs_add_harmonic, sbr->n[1]);
#endif
    }

    if (sbr->frame_error) {
        ac->sbr_concealed = 1;
        for (int ch = 0; ch < sbr_ch; ch++)
            conceal_sbr_envelope(sbr, &sbr->data[ch], ch,
                                 previous_amp_res[ch], previous_noise[ch]);
    }

    return 0;
}

int ff_aac_sbr_decode_usac_data(AACDecContext *ac, ChannelElement *che,
                                AACUsacElemConfig *ue, GetBitContext *gb,
                                int sbr_ch, int indep_flag)
{
    SpectralBandReplication *sbr = get_sbr(che);
    int ret;

#if defined(FFMPEG_STM32H743_DRM_MONO)
    if (sbr_ch != 1)
        return AVERROR_INVALIDDATA;
#endif
    ret = read_usac_sbr_data(ac, sbr, ue, gb, sbr_ch, indep_flag);

    if (ret < 0)
        sbr_turnoff(sbr);

    return ret;
}
#endif

/**
 * Analysis QMF Bank (14496-3 sp04 p206)
 *
 * @param   x       pointer to the beginning of the first sample window
 * @param   W       array of complex-valued samples split into subbands
 */
#if !USE_FIXED
/* Pair the real input halves x[n] and x[n+16]. At output bin 2r
 * the second half has phase +j, so the even bins are FFT16(x0 + j*x1)
 * after the n*pi/32 rotation. At bin 2r+1 the phase is -j, giving the
 * conjugate of the even transform at index (-r-1) modulo 16. */
static void sbr_qmf_modulate_16(float out[64][2], const float in[32])
{
    static const uint8_t bit_reverse[16] = {
        0, 8, 4, 12, 2, 10, 6, 14, 1, 9, 5, 13, 3, 11, 7, 15,
    };
    float fft[16][2];

    for (int i = 0; i < 16; i++) {
        const int sample = bit_reverse[i];
        const float *phase = sbr_qmf16_phasor[sample];
        const float real = in[sample];
        const float imag = in[sample + 16];
        fft[i][0] = real * phase[0] - imag * phase[1];
        fft[i][1] = real * phase[1] + imag * phase[0];
    }

    /* Combine the first two stages. Their only non-unity twiddle is +j. */
    for (int i = 0; i < 16; i += 4) {
        const float ar = fft[i][0] + fft[i + 1][0];
        const float ai = fft[i][1] + fft[i + 1][1];
        const float br = fft[i][0] - fft[i + 1][0];
        const float bi = fft[i][1] - fft[i + 1][1];
        const float cr = fft[i + 2][0] + fft[i + 3][0];
        const float ci = fft[i + 2][1] + fft[i + 3][1];
        const float dr = fft[i + 2][0] - fft[i + 3][0];
        const float di = fft[i + 2][1] - fft[i + 3][1];

        fft[i    ][0] = ar + cr;
        fft[i    ][1] = ai + ci;
        fft[i + 1][0] = br - di;
        fft[i + 1][1] = bi + dr;
        fft[i + 2][0] = ar - cr;
        fft[i + 2][1] = ai - ci;
        fft[i + 3][0] = br + di;
        fft[i + 3][1] = bi - dr;
    }

    for (int half = 4; half < 16; half *= 2) {
        const int twiddle_step = 32 / half;
        for (int start = 0; start < 16; start += 2 * half) {
            for (int j = 0; j < half; j++) {
                float *even = fft[start + j];
                float *odd = fft[start + j + half];
                const float *phase = sbr_qmf16_phasor[j * twiddle_step];
                const float real = odd[0] * phase[0] - odd[1] * phase[1];
                const float imag = odd[0] * phase[1] + odd[1] * phase[0];
                odd[0] = even[0] - real;
                odd[1] = even[1] - imag;
                even[0] += real;
                even[1] += imag;
            }
        }
    }

    for (int k = 0; k < 16; k++) {
        const float *rotation = sbr_qmf16_rotation[k];
        const float *bin = fft[(k & 1) ? 15 - k / 2 : k / 2];
        const float imag = (k & 1) ? -bin[1] : bin[1];
        out[k][0] = bin[0] * rotation[0] - imag * rotation[1];
        out[k][1] = bin[0] * rotation[1] + imag * rotation[0];
    }
}

static FFMPEG_MCU_ITCM void sbr_qmf_analysis_16(const float *in, SBRData *data, int buf_idx)
{
#if defined(__riscv) && defined(FFMPEG_MCU_DRM_MONO) && !USE_FIXED
    const INTFLOAT *qmf_window = ffmpeg_ch32_qmf_window(0);
#else
    const INTFLOAT *qmf_window = sbr_qmf_window_us;
#endif
    float *state = data->analysis_filterbank_samples;
    float windowed[32];
    float analysis_window[320];
    int state_pos = data->analysis_filterbank_pos_16;
    int coeff_1 = data->analysis_filterbank_coeff_16;
    int coeff_2 = coeff_1 + 64;
    int input_1 = 0;
    int input_2 = 16;

    /* 4:1 analysis reads every fourth prototype coefficient. Mirror the
     * 160-entry phase window to remove wrap tests from the MAC. The
     * prototype already has the signs required by this modulation. */
    for (int i = 0; i < 160; i++)
        analysis_window[i] = analysis_window[i + 160] = qmf_window[4 * i];

    for (int slot = 0; slot < 64; slot++) {
        for (int i = 0; i < 16; i++)
            state[state_pos + 15 - i] = in[slot * 16 + i];

        const float *window_1 = analysis_window + (coeff_1 >> 2);
        const float *window_2 = analysis_window + (coeff_2 >> 2);
        for (int n = 0; n < 16; n++) {
            float sum_1 = 0.0f;
            float sum_2 = 0.0f;
            for (int tap = 0; tap < 5; tap++) {
                const int offset = n + 32 * tap;
                sum_1 += state[input_1 + offset] * window_1[offset];
                sum_2 += state[input_2 + offset] * window_2[offset];
            }
            windowed[n] = sum_1;
            windowed[n + 16] = sum_2;
        }

        sbr_qmf_modulate_16(data->W[buf_idx][slot], windowed);

        state_pos -= 16;
        if (state_pos < 0)
            state_pos = 144;
        FFSWAP(int, input_1, input_2);
        coeff_1 += 64;
        coeff_2 += 64;
        FFSWAP(int, coeff_1, coeff_2);
        if (coeff_2 > 640) {
            coeff_1 = 0;
            coeff_2 = 64;
        }
    }

    data->analysis_filterbank_pos_16 = state_pos;
    data->analysis_filterbank_coeff_16 = coeff_1 % 640;
}

#if !defined(FFMPEG_MCU_DRM_MONO)
static void sbr_qmf_analysis_24(const float *in, SBRData *data, int buf_idx)
{
    float *state = data->analysis_filterbank_samples;
    float windowed[48];
    int state_pos = data->analysis_filterbank_pos_24;
    int coeff_1 = data->analysis_filterbank_coeff_24;
    int coeff_2 = (coeff_1 + 24) % 240;
    int input_1 = 0;
    int input_2 = 24;

    memset(data->W[buf_idx], 0, sizeof(data->W[buf_idx]));
    for (int slot = 0; slot < 32; slot++) {
        for (int i = 0; i < 24; i++)
            state[state_pos + 23 - i] = in[slot * 24 + i];

        for (int n = 0; n < 24; n++) {
            float sum_1 = 0.0f;
            float sum_2 = 0.0f;
            for (int tap = 0; tap < 5; tap++) {
                const int offset = n + 48 * tap;
                sum_1 += state[input_1 + offset] *
                         (sbr_qmf_window_24[(coeff_1 + offset) % 240] /
                          2147483648.0);
                sum_2 += state[input_2 + offset] *
                         (sbr_qmf_window_24[(coeff_2 + offset) % 240] /
                          2147483648.0);
            }
            windowed[n] = sum_1;
            windowed[n + 24] = sum_2;
        }

        for (int k = 0; k < 24; k++) {
            double real = 0.0;
            double imag = 0.0;
            for (int n = 0; n < 48; n++) {
                real += windowed[n] * sbr_qmf_mod_24[k][n][0];
                imag += windowed[n] * sbr_qmf_mod_24[k][n][1];
            }
            data->W[buf_idx][slot][k][0] = real;
            data->W[buf_idx][slot][k][1] = imag;
        }

        state_pos -= 24;
        if (state_pos < 0)
            state_pos = 216;
        FFSWAP(int, input_1, input_2);
        coeff_1 += 24;
        coeff_2 += 24;
        FFSWAP(int, coeff_1, coeff_2);
        if (coeff_2 > 240) {
            coeff_1 = 0;
            coeff_2 = 24;
        }
    }

    data->analysis_filterbank_pos_24 = state_pos;
    data->analysis_filterbank_coeff_24 = coeff_1 % 240;
}

/* MPS212's 20-band OTT mode uses the same 71-hybrid-band mapping and the
 * same fine CLD/ICC quantizers as MPEG-4 Parametric Stereo.  Adapt the
 * already decoded USAC parameters to FFmpeg's mature QMF-domain PS renderer.
 * MPS IPD retains its 16-step resolution and is handled by the MPS-specific
 * complex matrix path in aacps.c. */
static void sbr_mps212_configure_ps(PSContext *ps, AACUsacMPSData *mps)
{
    PSCommonContext *pc = &ps->common;
    int nb_env = mps->nb_param_sets;
    const int extend = mps->param_sets[nb_env - 1] != 31;

    pc->num_env_old = pc->num_env;
    pc->is34bands_old = pc->is34bands;
    pc->start = 1;
    pc->enable_iid = 1;
    pc->iid_quant = 1;
    pc->nr_iid_par = 20;
    pc->enable_icc = 1;
    pc->icc_mode = 0;
    pc->nr_icc_par = 20;
    pc->enable_ipdopd = mps->phase_bands > 0;
    pc->nr_ipdopd_par = mps->phase_bands;
    pc->is34bands = 0;
    pc->border_position[0] = -1;

    for (int env = 0; env < nb_env; env++) {
        pc->border_position[env + 1] = mps->param_sets[env];
        for (int band = 0; band < 20; band++) {
            pc->iid_par[env][band] = mps->ott_idx[MPS_CLD][env][band] - 15;
            pc->icc_par[env][band] = mps->ott_idx[MPS_ICC][env][band];
            pc->ipd_par[env][band] = band < mps->phase_bands ?
                                     mps->ott_idx[MPS_IPD][env][band] : 0;
            pc->opd_par[env][band] = 0;
        }
    }

    if (extend) {
        memcpy(pc->iid_par[nb_env], pc->iid_par[nb_env - 1],
               sizeof(pc->iid_par[0]));
        memcpy(pc->icc_par[nb_env], pc->icc_par[nb_env - 1],
               sizeof(pc->icc_par[0]));
        memcpy(pc->ipd_par[nb_env], pc->ipd_par[nb_env - 1],
               sizeof(pc->ipd_par[0]));
        memcpy(pc->opd_par[nb_env], pc->opd_par[nb_env - 1],
               sizeof(pc->opd_par[0]));
        pc->border_position[++nb_env] = 31;
    }
    pc->num_env = nb_env;
    ps->mps212_phase = pc->enable_ipdopd;
    ps->mps212_tsd = mps->tsd_enable;
    for (int ts = 0; ts < PS_QMF_TIME_SLOTS; ts++) {
        ps->mps212_tsd_sep[ts] = mps->tsd_sep_data[ts];
        ps->mps212_tsd_phase[ts] = mps->tsd_phase_data[ts];
    }
}

#if !defined(FFMPEG_MCU_STREAMING_QMF)
static void sbr_mps212_apply_dmx_gain(SpectralBandReplication *sbr,
                                      int gain_idx)
{
    /* The SBR QMF domain used here has the reciprocal normalization of the
     * MPEG Surround reference input.  Compensate bsFixedGainDMX here, before
     * decorrelation, to preserve headroom and the signalled output level. */
    static const float gain[8] = {
        1.0f, 0.84089642f, 0.70710678f, 0.59460356f,
        0.5f, 0.42044821f, 0.35355339f, 0.25f,
    };

    for (int ri = 0; ri < 2; ri++)
        for (int ts = 0; ts < 38; ts++)
            for (int band = 0; band < 64; band++)
                sbr->X[0][ri][ts][band] *= gain[gain_idx];
}
#endif
#endif

#endif

#if !defined(sbr_qmf_analysis) && !defined(FFMPEG_MCU_DRM_MONO)
#if USE_FIXED
static void sbr_qmf_analysis(AVFixedDSPContext *dsp, AVTXContext *mdct,
                             av_tx_fn mdct_fn,
#else
static void sbr_qmf_analysis(AVFloatDSPContext *dsp, AVTXContext *mdct,
                             av_tx_fn mdct_fn,
#endif /* USE_FIXED */
                             SBRDSPContext *sbrdsp, const INTFLOAT *in, INTFLOAT *x,
                             INTFLOAT z[320], INTFLOAT W[2][64][32][2], int buf_idx,
                             int numTimeSlots)
{
    int i;
#if USE_FIXED
    int j;
#endif
    int nb = numTimeSlots * 64;
    memcpy(x    , x+nb, (320-32)*sizeof(x[0]));
    memcpy(x+288, in,         nb*sizeof(x[0]));
    for (i = 0; i < numTimeSlots*2; i++) { // RATE*numTimeSlots = 2* 16 or 15
        dsp->vector_fmul_reverse(z, sbr_qmf_window_ds, x, 320);
        sbrdsp->sum64x5(z);
        sbrdsp->qmf_pre_shuffle(z);
#if USE_FIXED
        for (j = 64; j < 128; j++) {
            if (z[j] > 1<<24) {
                av_log(NULL, AV_LOG_WARNING,
                       "sbr_qmf_analysis: value %09d too large, setting to %09d\n",
                       z[j], 1<<24);
                z[j] = 1<<24;
            } else if (z[j] < -(1<<24)) {
                av_log(NULL, AV_LOG_WARNING,
                       "sbr_qmf_analysis: value %09d too small, setting to %09d\n",
                       z[j], -(1<<24));
                z[j] = -(1<<24);
            }
        }
#endif
        mdct_fn(mdct, z, z + 64, sizeof(INTFLOAT));
        sbrdsp->qmf_post_shuffle(W[buf_idx][i], z);
        x += 32;
    }
}
#endif

#if defined(FFMPEG_MCU_DRM_MONO) && !USE_FIXED
/* Accumulate four output samples independently to amortize address arithmetic
 * and interleave the MAC chains. Each sample keeps the original tap order. */
static av_always_inline void sbr_qmf_synthesis_window(
    INTFLOAT *out, const INTFLOAT *ring, const INTFLOAT *window,
    int offset, int length)
{
    static const uint8_t tap_offsets[] = { 0, 3, 4, 7, 8, 11, 12, 15, 16, 19 };
    const int ring_length = 20 * length;
    const INTFLOAT *tap_data[10];

    /* A change in output rate can shrink the ring while retaining the
     * previous write offset. Keep tap zero at the just-written samples. */
    tap_data[0] = ring + offset;
    const int phase = offset < ring_length ? offset : offset % ring_length;
    for (int tap = 1; tap < 10; tap++) {
        int pos = phase + length * tap_offsets[tap];
        if (pos >= ring_length)
            pos -= ring_length;
        tap_data[tap] = ring + pos;
    }

    for (int n = 0; n < length; n += 4) {
        INTFLOAT sum[4];
        for (int lane = 0; lane < 4; lane++)
            sum[lane] = tap_data[0][n + lane] * window[n + lane];
#pragma GCC unroll 9
        for (int tap = 1; tap < 10; tap++) {
            for (int lane = 0; lane < 4; lane++)
                sum[lane] += tap_data[tap][n + lane] * window[tap * length + n + lane];
        }
        for (int lane = 0; lane < 4; lane++)
            out[n + lane] = sum[lane];
    }
}
#endif

/**
 * Synthesis QMF Bank (14496-3 sp04 p206) and Downsampled Synthesis QMF Bank
 * (14496-3 sp04 p206)
 */
#if defined(FFMPEG_MCU_STREAMING_QMF)
/* After analysis has read the complete core frame, synthesize any old HF rows
 * before HF assembly replaces them. Current-frame rows can be synthesized
 * directly after assembly. Only one row of MDCT input lives at a time. */
static FFMPEG_MCU_ITCM void sbr_qmf_synthesis_mono(SpectralBandReplication *sbr, INTFLOAT *out,
                                   int first, int end, int hf_offset,
                                   int band_set, unsigned div)
{
    if (first == end)
        return;

    SBRData *data = &sbr->data[0];
    INTFLOAT *v0 = data->synthesis_filterbank_samples;
    int v_off = data->synthesis_filterbank_samples_offset;
    INTFLOAT (*scratch)[64] = sbr->qmf_filter_scratch;
    INTFLOAT *real = scratch[2];
    INTFLOAT *imag = scratch[3];
    const int width = 64 >> div;
    const int low_end = sbr->kx[band_set];
    const int high_end = FFMIN(width, low_end + sbr->m[band_set]);
#if defined(__riscv)
    const INTFLOAT *window = ffmpeg_ch32_qmf_window(div != 0);
#else
    const INTFLOAT *window = div ? sbr_qmf_window_ds : sbr_qmf_window_us;
#endif

    out += first * width;
    for (int i = first; i < end; i++) {
        const INTFLOAT (*hf)[2] = data->Y[i + hf_offset];
        int k;
        for (k = 0; k < low_end; k++) {
            real[k] = sbr->X_low[k][i + ENVELOPE_ADJUSTMENT_OFFSET][0];
            imag[k] = sbr->X_low[k][i + ENVELOPE_ADJUSTMENT_OFFSET][1];
        }
        for (; k < high_end; k++) {
            real[k] = hf[k][0];
            imag[k] = hf[k][1];
        }
        memset(real + k, 0, (width - k) * sizeof(*real));
        memset(imag + k, 0, (width - k) * sizeof(*imag));

        v_off -= 2 * width;
        if (v_off < 0)
            v_off += 20 * width;
        INTFLOAT *v = v0 + v_off;
        if (div) {
            for (int n = 0; n < 32; n++) {
                real[n] = -real[n];
                real[32 + n] = imag[31 - n];
            }
            sbr->mdct_fn(sbr->mdct, scratch[0], real, sizeof(*real));
            sbr->dsp.qmf_deint_neg(v, scratch[0]);
            sbr_qmf_synthesis_window(out, v0, window, v_off, 32);
        } else {
            sbr->dsp.neg_odd_64(imag);
            sbr->mdct_fn(sbr->mdct, scratch[0], real, sizeof(*real));
            sbr->mdct_fn(sbr->mdct, scratch[1], imag, sizeof(*imag));
            sbr->dsp.qmf_deint_bfly(v, scratch[1], scratch[0]);
            sbr_qmf_synthesis_window(out, v0, window, v_off, 64);
        }
        out += width;
    }

    data->synthesis_filterbank_samples_offset = v_off;
}
#elif !defined(sbr_qmf_synthesis)
static void sbr_qmf_synthesis(AVTXContext *mdct, av_tx_fn mdct_fn,
#if USE_FIXED
                              SBRDSPContext *sbrdsp, AVFixedDSPContext *dsp,
#else
                              SBRDSPContext *sbrdsp, AVFloatDSPContext *dsp,
#endif /* USE_FIXED */
                              INTFLOAT *out, INTFLOAT X[2][70][64],
                              INTFLOAT mdct_buf[2][64],
                              INTFLOAT *v0, int *v_off, int numTimeSlots,
                              const unsigned int div)
{
    int i, n;
#if defined(__riscv) && defined(FFMPEG_MCU_DRM_MONO) && !USE_FIXED
    const INTFLOAT *sbr_qmf_window = ffmpeg_ch32_qmf_window(div != 0);
#else
    const INTFLOAT *sbr_qmf_window = div ? sbr_qmf_window_ds : sbr_qmf_window_us;
#endif
    const int step = 128 >> div;
    INTFLOAT *v;
    for (i = 0; i < numTimeSlots; i++) {
#if defined(FFMPEG_STM32H743_DRM_MONO)
        const int ring_size = 1280 >> div;
        *v_off -= step;
        if (*v_off < 0)
            *v_off += ring_size;
#else
        if (*v_off < step) {
            int saved_samples = (1280 - 128) >> div;
            memcpy(&v0[SBR_SYNTHESIS_BUF_SIZE - saved_samples], v0, saved_samples * sizeof(INTFLOAT));
            *v_off = SBR_SYNTHESIS_BUF_SIZE - saved_samples - step;
        } else {
            *v_off -= step;
        }
#endif
        v = v0 + *v_off;
        if (div) {
            for (n = 0; n < 32; n++) {
                X[0][i][   n] = -X[0][i][n];
                X[0][i][32+n] =  X[1][i][31-n];
            }
            mdct_fn(mdct, mdct_buf[0], X[0][i], sizeof(INTFLOAT));
            sbrdsp->qmf_deint_neg(v, mdct_buf[0]);
        } else {
            sbrdsp->neg_odd_64(X[1][i]);
            mdct_fn(mdct, mdct_buf[0], X[0][i], sizeof(INTFLOAT));
            mdct_fn(mdct, mdct_buf[1], X[1][i], sizeof(INTFLOAT));
            sbrdsp->qmf_deint_bfly(v, mdct_buf[1], mdct_buf[0]);
        }
#if defined(FFMPEG_MCU_DRM_MONO) && !USE_FIXED
        if (div)
            sbr_qmf_synthesis_window(out, v0, sbr_qmf_window, *v_off, 32);
        else
            sbr_qmf_synthesis_window(out, v0, sbr_qmf_window, *v_off, 64);
#else
        dsp->vector_fmul    (out, v                , sbr_qmf_window                       , 64 >> div);
        dsp->vector_fmul_add(out, v + ( 192 >> div), sbr_qmf_window + ( 64 >> div), out   , 64 >> div);
        dsp->vector_fmul_add(out, v + ( 256 >> div), sbr_qmf_window + (128 >> div), out   , 64 >> div);
        dsp->vector_fmul_add(out, v + ( 448 >> div), sbr_qmf_window + (192 >> div), out   , 64 >> div);
        dsp->vector_fmul_add(out, v + ( 512 >> div), sbr_qmf_window + (256 >> div), out   , 64 >> div);
        dsp->vector_fmul_add(out, v + ( 704 >> div), sbr_qmf_window + (320 >> div), out   , 64 >> div);
        dsp->vector_fmul_add(out, v + ( 768 >> div), sbr_qmf_window + (384 >> div), out   , 64 >> div);
        dsp->vector_fmul_add(out, v + ( 960 >> div), sbr_qmf_window + (448 >> div), out   , 64 >> div);
        dsp->vector_fmul_add(out, v + (1024 >> div), sbr_qmf_window + (512 >> div), out   , 64 >> div);
        dsp->vector_fmul_add(out, v + (1216 >> div), sbr_qmf_window + (576 >> div), out   , 64 >> div);
#endif
        out += 64 >> div;
    }
}
#endif

/// Generate the subband filtered lowband
#if defined(FFMPEG_STM32H743_DRM_MONO)
static int sbr_lf_gen(SpectralBandReplication *sbr,
                      INTFLOAT X_low[16][78][2], const INTFLOAT W[2][64][16][2],
                      int buf_idx, int numTimeSlots)
#else
static int sbr_lf_gen(SpectralBandReplication *sbr,
                      INTFLOAT X_low[32][78][2], const INTFLOAT W[2][64][32][2],
                      int buf_idx, int numTimeSlots)
#endif
{
    int i, k;
    /* The 4:1 eSBR grid permits a 19-slot terminal border.  Fourteen slots
     * of carried QMF history plus the current 64 slots provide the complete
     * 78-sample predictor/input window (the ordinary 2:1 path uses 8 + 32). */
    const int t_HFGen = sbr->time_step == 4 ? 14 : 8;
    const int i_f = numTimeSlots * sbr->time_step;
#if defined(FFMPEG_STM32H743_DRM_MONO)
    /* Current samples below kx[1] and prior samples below kx[0] are replaced
     * below.  Only the prior-frame transition fringe can be observed without
     * being overwritten; do not clear the complete 9.75 KiB work array. */
    for (k = sbr->kx[0]; k < 16; k++)
        memset(X_low[k], 0, t_HFGen * sizeof(X_low[k][0]));
#else
    memset(X_low, 0, 32*sizeof(*X_low));
#endif
    for (k = 0; k < sbr->kx[1]; k++) {
        for (i = t_HFGen; i < i_f + t_HFGen; i++) {
            X_low[k][i][0] = W[buf_idx][i - t_HFGen][k][0];
            X_low[k][i][1] = W[buf_idx][i - t_HFGen][k][1];
        }
    }
    buf_idx = 1-buf_idx;
    for (k = 0; k < sbr->kx[0]; k++) {
        for (i = 0; i < t_HFGen; i++) {
            X_low[k][i][0] = W[buf_idx][i + i_f - t_HFGen][k][0];
            X_low[k][i][1] = W[buf_idx][i + i_f - t_HFGen][k][1];
        }
    }
    return 0;
}

/// High Frequency Generator (14496-3 sp04 p215)
static int sbr_hf_gen(SpectralBandReplication *sbr,
                      INTFLOAT X_high[64][78][2],
#if defined(FFMPEG_STM32H743_DRM_MONO)
                      const INTFLOAT X_low[16][78][2],
#else
                      const INTFLOAT X_low[32][78][2],
#endif
                      const INTFLOAT (*alpha0)[2], const INTFLOAT (*alpha1)[2],
                      const INTFLOAT bw_array[5], const uint8_t *t_env,
                      int bs_num_env)
{
    int j, x;
    int g = 0;
    int k = sbr->kx[1];
    for (j = 0; j < sbr->num_patches; j++) {
        for (x = 0; x < sbr->patch_num_subbands[j]; x++, k++) {
            const int p = sbr->patch_start_subband[j] + x;
            while (g <= sbr->n_q && k >= sbr->f_tablenoise[g])
                g++;
            g--;

            if (g < 0) {
                av_log(sbr->logctx, AV_LOG_ERROR,
                       "ERROR : no subband found for frequency %d\n", k);
                return -1;
            }

            sbr->dsp.hf_gen(X_high[k] + ENVELOPE_ADJUSTMENT_OFFSET,
                            X_low[p]  + ENVELOPE_ADJUSTMENT_OFFSET,
                            alpha0[p], alpha1[p], bw_array[g],
                            sbr->time_step * t_env[0],
                            sbr->time_step * t_env[bs_num_env]);
        }
    }
    if (k < sbr->m[1] + sbr->kx[1])
        memset(X_high + k, 0, (sbr->m[1] + sbr->kx[1] - k) * sizeof(*X_high));

    return 0;
}

#if !defined(FFMPEG_MCU_STREAMING_QMF)
/// Generate the subband filtered lowband
#if defined(FFMPEG_STM32H743_DRM_MONO)
static int sbr_x_gen(SpectralBandReplication *sbr, INTFLOAT X[2][70][64],
                     const INTFLOAT Y0[12][64][2], const INTFLOAT Y1[76][64][2],
                     const INTFLOAT X_low[16][78][2], int ch, int numTimeSlots)
#else
static int sbr_x_gen(SpectralBandReplication *sbr, INTFLOAT X[2][70][64],
                     const INTFLOAT Y0[76][64][2], const INTFLOAT Y1[76][64][2],
                     const INTFLOAT X_low[32][78][2], int ch, int numTimeSlots)
#endif
{
    int k, i;
    const int i_f = numTimeSlots * sbr->time_step;
    const int i_Temp = FFMAX(sbr->time_step *
                             sbr->data[ch].t_env_num_env_old - i_f, 0);
#if defined(FFMPEG_STM32H743_DRM_MONO)
    /* Every live band below active_end is overwritten below.  Only clear the
     * inactive tail actually read by the 64-slot mono QMF synthesizer; the
     * generic whole-buffer clear also touched six dead rows and every live
     * band, generating avoidable SRAM writes on Cortex-M7. */
    for (i = 0; i < i_f; i++) {
        const int active_end = i < i_Temp ? sbr->kx[0] + sbr->m[0]
                                          : sbr->kx[1] + sbr->m[1];
        memset(X[0][i] + active_end, 0,
               (64 - active_end) * sizeof(X[0][i][0]));
        memset(X[1][i] + active_end, 0,
               (64 - active_end) * sizeof(X[1][i][0]));
    }
#else
    memset(X, 0, 2*sizeof(*X));
#endif
#if !defined(FFMPEG_STM32H743_DRM_MONO)
    for (k = 0; k < sbr->kx[0]; k++) {
        for (i = 0; i < i_Temp; i++) {
            X[0][i][k] = X_low[k][i + ENVELOPE_ADJUSTMENT_OFFSET][0];
            X[1][i][k] = X_low[k][i + ENVELOPE_ADJUSTMENT_OFFSET][1];
        }
    }
    for (; k < sbr->kx[0] + sbr->m[0]; k++) {
        for (i = 0; i < i_Temp; i++) {
            X[0][i][k] = Y0[i + i_f][k][0];
            X[1][i][k] = Y0[i + i_f][k][1];
        }
    }
#endif

    for (k = 0; k < sbr->kx[1]; k++) {
#if defined(FFMPEG_STM32H743_DRM_MONO)
        for (i = i_Temp; i < i_f; i++) {
#else
        for (i = i_Temp; i < i_f + 6; i++) {
#endif
            X[0][i][k] = X_low[k][i + ENVELOPE_ADJUSTMENT_OFFSET][0];
            X[1][i][k] = X_low[k][i + ENVELOPE_ADJUSTMENT_OFFSET][1];
        }
    }
    for (; k < sbr->kx[1] + sbr->m[1]; k++) {
        for (i = i_Temp; i < i_f; i++) {
            X[0][i][k] = Y1[i][k][0];
            X[1][i][k] = Y1[i][k][1];
        }
    }
    return 0;
}

#endif

/** High Frequency Adjustment (14496-3 sp04 p217) and Mapping
 * (14496-3 sp04 p217)
 */
static int sbr_mapping(SpectralBandReplication *sbr,
                        SBRData *ch_data, int e_a[2])
{
    int e, i, m;

    memset(ch_data->s_indexmapped[1], 0, 7*sizeof(ch_data->s_indexmapped[1]));
    for (e = 0; e < ch_data->bs_num_env; e++) {
        const unsigned int ilim = sbr->n[ch_data->bs_freq_res[e + 1]];
        uint16_t *table = ch_data->bs_freq_res[e + 1] ? sbr->f_tablehigh : sbr->f_tablelow;
        int k;

        if (sbr->kx[1] != table[0]) {
            av_log(sbr->logctx, AV_LOG_ERROR, "kx != f_table{high,low}[0]. "
                   "Derived frequency tables were not regenerated.\n");
            sbr_turnoff(sbr);
            return AVERROR_BUG;
        }
        for (i = 0; i < ilim; i++)
            for (m = table[i]; m < table[i + 1]; m++)
                sbr->e_origmapped[e][m - sbr->kx[1]] = ch_data->env_facs[e+1][i];

        // ch_data->bs_num_noise > 1 => 2 noise floors
        k = (ch_data->bs_num_noise > 1) && (ch_data->t_env[e] >= ch_data->t_q[1]);
        for (i = 0; i < sbr->n_q; i++)
            for (m = sbr->f_tablenoise[i]; m < sbr->f_tablenoise[i + 1]; m++)
                sbr->q_mapped[e][m - sbr->kx[1]] = ch_data->noise_facs[k+1][i];

        for (i = 0; i < sbr->n[1]; i++) {
            if (ch_data->bs_add_harmonic_flag) {
                const unsigned int m_midpoint =
                    (sbr->f_tablehigh[i] + sbr->f_tablehigh[i + 1]) >> 1;

                ch_data->s_indexmapped[e + 1][m_midpoint - sbr->kx[1]] = ch_data->bs_add_harmonic[i] *
                    (e >= e_a[1] || (ch_data->s_indexmapped[0][m_midpoint - sbr->kx[1]] == 1));
            }
        }

        for (i = 0; i < ilim; i++) {
            int additional_sinusoid_present = 0;
            for (m = table[i]; m < table[i + 1]; m++) {
                if (ch_data->s_indexmapped[e + 1][m - sbr->kx[1]]) {
                    additional_sinusoid_present = 1;
                    break;
                }
            }
            memset(&sbr->s_mapped[e][table[i] - sbr->kx[1]], additional_sinusoid_present,
                   (table[i + 1] - table[i]) * sizeof(sbr->s_mapped[e][0]));
        }
    }

    memcpy(ch_data->s_indexmapped[0], ch_data->s_indexmapped[ch_data->bs_num_env], sizeof(ch_data->s_indexmapped[0]));
    return 0;
}

/// Estimation of current envelope (14496-3 sp04 p218)
static void sbr_env_estimate(AAC_FLOAT (*e_curr)[48], INTFLOAT X_high[64][78][2],
                             SpectralBandReplication *sbr, SBRData *ch_data)
{
    int e, m;
    int kx1 = sbr->kx[1];

    if (sbr->bs_interpol_freq) {
        for (e = 0; e < ch_data->bs_num_env; e++) {
#if USE_FIXED
            const SoftFloat recip_env_size = av_int2sf(0x20000000 / (ch_data->t_env[e + 1] - ch_data->t_env[e]), 30);
#else
            const float recip_env_size = 1.0f /
                (sbr->time_step * (ch_data->t_env[e + 1] - ch_data->t_env[e]));
#endif /* USE_FIXED */
            int ilb = ch_data->t_env[e]     * sbr->time_step + ENVELOPE_ADJUSTMENT_OFFSET;
            int iub = ch_data->t_env[e + 1] * sbr->time_step + ENVELOPE_ADJUSTMENT_OFFSET;

            if (ilb >= 78 || iub > 78)
                return;

            for (m = 0; m < sbr->m[1]; m++) {
                AAC_FLOAT sum = sbr->dsp.sum_square(X_high[m+kx1] + ilb, iub - ilb);
#if USE_FIXED
                e_curr[e][m] = av_mul_sf(sum, recip_env_size);
#else
                e_curr[e][m] = sum * recip_env_size;
#endif /* USE_FIXED */
            }
        }
    } else {
        int k, p;

        for (e = 0; e < ch_data->bs_num_env; e++) {
            const int env_size = sbr->time_step *
                                 (ch_data->t_env[e + 1] - ch_data->t_env[e]);
            int ilb = ch_data->t_env[e]     * sbr->time_step + ENVELOPE_ADJUSTMENT_OFFSET;
            int iub = ch_data->t_env[e + 1] * sbr->time_step + ENVELOPE_ADJUSTMENT_OFFSET;
            const uint16_t *table = ch_data->bs_freq_res[e + 1] ? sbr->f_tablehigh : sbr->f_tablelow;

            if (ilb >= 78 || iub > 78)
                return;

            for (p = 0; p < sbr->n[ch_data->bs_freq_res[e + 1]]; p++) {
#if USE_FIXED
                SoftFloat sum = FLOAT_0;
                const SoftFloat den = av_int2sf(0x20000000 / (env_size * (table[p + 1] - table[p])), 29);
                for (k = table[p]; k < table[p + 1]; k++) {
                    sum = av_add_sf(sum, sbr->dsp.sum_square(X_high[k] + ilb, iub - ilb));
                }
                sum = av_mul_sf(sum, den);
#else
                float sum = 0.0f;
                const int den = env_size * (table[p + 1] - table[p]);

                for (k = table[p]; k < table[p + 1]; k++) {
                    sum += sbr->dsp.sum_square(X_high[k] + ilb, iub - ilb);
                }
                sum /= den;
#endif /* USE_FIXED */
                for (k = table[p]; k < table[p + 1]; k++) {
                    e_curr[e][k - kx1] = sum;
                }
            }
        }
    }
}

#if USE_FIXED
static void sbr_apply(SpectralBandReplication *sbr, AVFixedDSPContext *fdsp,
#else
static void sbr_apply(SpectralBandReplication *sbr, AVFloatDSPContext *fdsp,
#endif
                      int id_aac, int fl960, int downsampled, int ps,
                      INTFLOAT *L, INTFLOAT *R, AACUsacMPSData *mps)
{
    int ch;
#if defined(FFMPEG_STM32H743_DRM_MONO)
    int nch = 1;
#else
    int nch = (id_aac == TYPE_CPE) ? 2 : 1;
#endif
    int err;
    int numTimeSlots = fl960 ? 15 : 16;

    if (id_aac != sbr->id_aac) {
        av_log(sbr->logctx, id_aac == TYPE_LFE ? AV_LOG_VERBOSE : AV_LOG_WARNING,
            "element type mismatch %d != %d\n", id_aac, sbr->id_aac);
        sbr_turnoff(sbr);
    }

    if (sbr->start && !sbr->ready_for_dequant) {
        av_log(sbr->logctx, AV_LOG_ERROR,
               "No quantized data read for sbr_dequant.\n");
        sbr_turnoff(sbr);
    }

    if (!sbr->kx_and_m_pushed) {
        sbr->kx[0] = sbr->kx[1];
        sbr->m[0] = sbr->m[1];
    } else {
        sbr->kx_and_m_pushed = 0;
    }

    if (sbr->start) {
        sbr_dequant(sbr, id_aac);
        sbr->ready_for_dequant = 0;
    }
    for (ch = 0; ch < nch; ch++) {
        /* decode channel */
#if defined(FFMPEG_STM32H743_DRM_MONO)
        /* The spec initializes the previous border to 32 even for a 16-band
         * eSBR core.  With no previous high bands there is no 32-band history
         * to retain; clamp this bootstrap border to the allocated lowband. */
        if (sbr->analysis_bands == 16 && sbr->kx[0] == 32 &&
            sbr->m[0] == 0)
            sbr->kx[0] = 16;
        if (sbr->analysis_bands != 16 || sbr->kx[0] > 16 || sbr->kx[1] > 16) {
            av_log(sbr->logctx, AV_LOG_ERROR,
                   "unsupported MCU eSBR analysis geometry\n");
            return;
        }
        sbr_qmf_analysis_16(L, &sbr->data[ch], sbr->data[ch].Ypos);
#elif !USE_FIXED
        if (sbr->analysis_bands == 16) {
            sbr_qmf_analysis_16(ch ? R : L, &sbr->data[ch],
                                sbr->data[ch].Ypos);
        } else if (sbr->analysis_bands == 24) {
            sbr_qmf_analysis_24(ch ? R : L, &sbr->data[ch],
                                sbr->data[ch].Ypos);
        } else
#endif
#if !defined(FFMPEG_STM32H743_DRM_MONO)
        sbr_qmf_analysis(fdsp, sbr->mdct_ana, sbr->mdct_ana_fn, &sbr->dsp,
                         ch ? R : L, sbr->data[ch].analysis_filterbank_samples,
                         (INTFLOAT*)sbr->qmf_filter_scratch,
                         sbr->data[ch].W, sbr->data[ch].Ypos, numTimeSlots);
#endif
        sbr->c.sbr_lf_gen(sbr, sbr->X_low,
#if defined(FFMPEG_STM32H743_DRM_MONO)
                          (const INTFLOAT (*)[64][16][2]) sbr->data[ch].W,
#else
                          (const INTFLOAT (*)[64][32][2]) sbr->data[ch].W,
#endif
                          sbr->data[ch].Ypos, numTimeSlots);
#if defined(FFMPEG_MCU_STREAMING_QMF)
        const int slots = numTimeSlots * sbr->time_step;
        const int carry = FFMAX(sbr->time_step * sbr->data[ch].t_env_num_env_old -
                                slots, 0);
        sbr_qmf_synthesis_mono(sbr, L, 0, carry, slots, 0, downsampled);
#elif defined(FFMPEG_STM32H743_DRM_MONO)
        /* Consume the previous frame's terminal HF rows directly into their
         * final synthesis buffer before hf_assemble overwrites Y.  The old
         * path copied all twelve rows to Y_prev and copied the live subset a
         * second time here. */
        {
            const int i_f = numTimeSlots * sbr->time_step;
            const int i_temp = FFMAX(sbr->time_step *
                                     sbr->data[ch].t_env_num_env_old - i_f, 0);
            int i, k;
            for (k = 0; k < sbr->kx[0]; k++) {
                for (i = 0; i < i_temp; i++) {
                    sbr->X[ch][0][i][k] =
                        sbr->X_low[k][i + ENVELOPE_ADJUSTMENT_OFFSET][0];
                    sbr->X[ch][1][i][k] =
                        sbr->X_low[k][i + ENVELOPE_ADJUSTMENT_OFFSET][1];
                }
            }
            for (; k < sbr->kx[0] + sbr->m[0]; k++) {
                for (i = 0; i < i_temp; i++) {
                    sbr->X[ch][0][i][k] = sbr->data[ch].Y[i_f + i][k][0];
                    sbr->X[ch][1][i][k] = sbr->data[ch].Y[i_f + i][k][1];
                }
            }
        }
#endif
        sbr->data[ch].Ypos ^= 1;
        if (sbr->start) {
            sbr->c.sbr_hf_inverse_filter(&sbr->dsp, sbr->alpha0, sbr->alpha1,
                                         (const INTFLOAT (*)[78][2]) sbr->X_low,
                                         sbr->k[0], sbr->time_step);
            sbr_chirp(sbr, &sbr->data[ch]);
            av_assert0(sbr->data[ch].bs_num_env > 0);
            sbr_hf_gen(sbr, sbr->X_high,
                       (const INTFLOAT (*)[78][2]) sbr->X_low,
                       (const INTFLOAT (*)[2]) sbr->alpha0,
                       (const INTFLOAT (*)[2]) sbr->alpha1,
                       sbr->data[ch].bw_array, sbr->data[ch].t_env,
                       sbr->data[ch].bs_num_env);

            // hf_adj
            err = sbr_mapping(sbr, &sbr->data[ch], sbr->data[ch].e_a);
            if (!err) {
                sbr_env_estimate(sbr->e_curr, sbr->X_high, sbr, &sbr->data[ch]);
                sbr_gain_calc(sbr, &sbr->data[ch], sbr->data[ch].e_a);
                sbr->c.sbr_hf_assemble(
#if defined(FFMPEG_STM32H743_DRM_MONO)
                                sbr->data[ch].Y,
#else
                                sbr->data[ch].Y[sbr->data[ch].Ypos],
#endif
                                (const INTFLOAT (*)[78][2]) sbr->X_high,
                                sbr, &sbr->data[ch],
                                sbr->data[ch].e_a);
            }
        }

        /* synthesis */
#if defined(FFMPEG_MCU_STREAMING_QMF)
        sbr_qmf_synthesis_mono(sbr, L, carry, slots, 0, 1, downsampled);
#else
        sbr->c.sbr_x_gen(sbr, sbr->X[ch],
#if defined(FFMPEG_STM32H743_DRM_MONO)
                         (const INTFLOAT (*)[64][2]) (sbr->data[ch].Y +
                                                     numTimeSlots * sbr->time_step),
                         (const INTFLOAT (*)[64][2]) sbr->data[ch].Y,
#else
                         (const INTFLOAT (*)[64][2]) sbr->data[ch].Y[1-sbr->data[ch].Ypos],
                         (const INTFLOAT (*)[64][2]) sbr->data[ch].Y[  sbr->data[ch].Ypos],
#endif
                         (const INTFLOAT (*)[78][2]) sbr->X_low, ch, numTimeSlots);
#endif
    }

#if !defined(FFMPEG_STM32H743_DRM_MONO)
    if (ps) {
        if (sbr->ps.common.start) {
            AAC_RENAME(ff_ps_apply)(&sbr->ps, sbr->X[0], sbr->X[1], sbr->kx[1] + sbr->m[1]);
        } else {
            memcpy(sbr->X[1], sbr->X[0], sizeof(sbr->X[0]));
        }
        nch = 2;
    }
#if !USE_FIXED
    else if (sbr->analysis_bands == 24 && mps && mps->enabled) {
        sbr_mps212_configure_ps(&sbr->ps, mps);
        sbr_mps212_apply_dmx_gain(sbr, mps->fixed_gain);
        AAC_RENAME(ff_ps_apply)(&sbr->ps, sbr->X[0], sbr->X[1],
                                sbr->kx[1] + sbr->m[1]);
        nch = 2;
    }
#endif

#endif /* !FFMPEG_STM32H743_DRM_MONO */

#if !defined(FFMPEG_MCU_STREAMING_QMF)
    sbr_qmf_synthesis(sbr->mdct, sbr->mdct_fn, &sbr->dsp, fdsp,
                      L, sbr->X[0], sbr->qmf_filter_scratch,
                      sbr->data[0].synthesis_filterbank_samples,
                      &sbr->data[0].synthesis_filterbank_samples_offset,
                      numTimeSlots * sbr->time_step, downsampled);
#if !defined(FFMPEG_STM32H743_DRM_MONO)
    if (nch == 2)
        sbr_qmf_synthesis(sbr->mdct, sbr->mdct_fn, &sbr->dsp, fdsp,
                          R, sbr->X[1], sbr->qmf_filter_scratch,
                          sbr->data[1].synthesis_filterbank_samples,
                          &sbr->data[1].synthesis_filterbank_samples_offset,
                          numTimeSlots * sbr->time_step, downsampled);
#endif
#endif
}

#if USE_FIXED
void AAC_RENAME(ff_sbr_apply)(SpectralBandReplication *sbr, AVFixedDSPContext *fdsp,
#else
void AAC_RENAME(ff_sbr_apply)(SpectralBandReplication *sbr, AVFloatDSPContext *fdsp,
#endif
                             int id_aac, int fl960, int downsampled, int ps,
                             INTFLOAT *L, INTFLOAT *R)
{
    sbr_apply(sbr, fdsp, id_aac, fl960, downsampled, ps, L, R, NULL);
}

void AAC_RENAME(ff_aac_sbr_apply)(AACDecContext *ac, ChannelElement *che,
                                 int id_aac, int fl960, void *L, void *R)
{
    SpectralBandReplication *sbr = get_sbr(che);
    int downsampled = ac->oc[1].m4ac.ext_sample_rate < sbr->sample_rate;
#if !USE_FIXED && !defined(FFMPEG_STM32H743_DRM_MONO)
    AACUsacMPSData *mps = sbr->analysis_bands == 24 ? &che->us.mps : NULL;
#else
    AACUsacMPSData *mps = NULL;
#endif

    sbr_apply(sbr, ac->fdsp, id_aac, fl960, downsampled,
              ac->oc[1].m4ac.ps == 1, L, R, mps);
}

static void aacsbr_func_ptr_init(AACSBRContext *c)
{
    c->sbr_lf_gen            = sbr_lf_gen;
    c->sbr_hf_assemble       = sbr_hf_assemble;
#if !defined(FFMPEG_MCU_STREAMING_QMF)
    c->sbr_x_gen             = sbr_x_gen;
#endif
    c->sbr_hf_inverse_filter = sbr_hf_inverse_filter;
}
