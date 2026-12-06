/*
 * Copyright (c) 2024 Lynne <dev@lynne.ee>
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

#include "libavutil/mcu_profile.h"
#include "aacdec_lpd.h"
#include "aacdec_lpd_tables.h"
#include "aacdec_usac.h"
#include "libavcodec/unary.h"
#include "libavcodec/sinewin.h"

#include <float.h>
#include <math.h>
#include <string.h>

static void avq_decode(int qn, uint32_t index, const int32_t kv[8],
                       int32_t out[8]);
static void lsp_to_lpc(const float lsp[16], float lpc[17]);
static void fac_transform(AACDecContext *ac, float *dst,
                          const float *source, int length);

static void parse_qn(GetBitContext *gb, int *qn, int nk_mode, int no_qn)
{
    if (nk_mode == 1) {
        for (int k = 0; k < no_qn; k++) {
            qn[k] = get_unary(gb, 0, 68); // TODO: find proper ranges
            if (qn[k])
                qn[k]++;
        }
        return;
    }

    for (int k = 0; k < no_qn; k++)
        qn[k] = get_bits(gb, 2) + 2;

    if (nk_mode == 2) {
        for (int k = 0; k < no_qn; k++) {
            if (qn[k] > 4) {
                qn[k] = get_unary(gb, 0, 65);
                if (qn[k])
                    qn[k] += 4;
            }
        }
        return;
    }

    for (int k = 0; k < no_qn; k++) {
        if (qn[k] > 4) {
            int qn_ext = get_unary(gb, 0, 65);
            switch (qn_ext) {
            case 0: qn[k] = 5; break;
            case 1: qn[k] = 6; break;
            case 2: qn[k] = 0; break;
            default: qn[k] = qn_ext + 4; break;
            }
        }
    }
}

static int parse_codebook_idx(GetBitContext *gb, uint32_t *kv,
                              int nk_mode, int no_qn,
                              int32_t *indices, int *nb_indices,
                              int max_indices)
{
    int qn[2] = { 0 };
    parse_qn(gb, qn, nk_mode, no_qn);

    if (indices) {
        if (*nb_indices + no_qn > max_indices)
            return AVERROR_INVALIDDATA;
        for (int k = 0; k < no_qn; k++)
            indices[(*nb_indices)++] = qn[k];
    }

    for (int k = 0; k < no_qn; k++) {
        int n, nk;
        uint32_t base;

        if (qn[k] > 4) {
            nk = (qn[k] - 3) / 2;
            n = qn[k] - nk*2;
        } else {
            nk = 0;
            n = qn[k];
        }
        if (nk > 25 || 4*n + 8*nk > get_bits_left(gb))
            return AVERROR_INVALIDDATA;

        if (!qn[k])
            continue;
        if (indices && *nb_indices + 9 > max_indices)
            return AVERROR_INVALIDDATA;
        base = get_bits_long(gb, 4*n);
        if (indices)
            indices[(*nb_indices)++] = base;
        for (int i = 0; i < 8; i++) {
            const uint32_t value = nk ? get_bits(gb, nk) : 0;
            if (kv && !k)
                kv[i] = value;
            if (indices)
                indices[(*nb_indices)++] = value;
        }
    }

    return 0;
}

int ff_aac_parse_fac_data(AACUsacElemData *ce, GetBitContext *gb,
                          int use_gain, int len)
{
    AACUsacFacData *fac = &ce->fac;
    int ret;
    if (use_gain)
        fac->gain = get_bits(gb, 7);

    if (len <= 0 || len > FF_ARRAY_ELEMS(fac->coeffs) || len & 7)
        return AVERROR_INVALIDDATA;

    for (int i = 0; i < len/8; i++) {
        int32_t indices[10], vector[8];
        int nb_indices = 0;

        ret = parse_codebook_idx(gb, NULL, 1, 1, indices, &nb_indices,
                                 FF_ARRAY_ELEMS(indices));
        if (ret < 0)
            return ret;
        if (indices[0]) {
            av_assert0(nb_indices == FF_ARRAY_ELEMS(indices));
            avq_decode(indices[0], indices[1], indices + 2, vector);
        } else {
            av_assert0(nb_indices == 1);
            memset(vector, 0, sizeof(vector));
        }
        for (int j = 0; j < 8; j++) {
            if (vector[j] < INT16_MIN || vector[j] > INT16_MAX)
                return AVERROR_INVALIDDATA;
            fac->coeffs[8 * i + j] = vector[j];
        }
    }
    fac->length = len;

    return 0;
}

static int map_lpd_mode(int lpd_mode, uint8_t mod[4])
{
    if (lpd_mode < 0 || lpd_mode > 25)
        return AVERROR_INVALIDDATA;

    if (lpd_mode == 25) {
        memset(mod, 3, 4);
    } else if (lpd_mode == 24) {
        memset(mod, 2, 4);
    } else if (lpd_mode >= 20) {
        mod[0] = lpd_mode & 1;
        mod[1] = (lpd_mode >> 1) & 1;
        mod[2] = mod[3] = 2;
    } else if (lpd_mode >= 16) {
        mod[0] = mod[1] = 2;
        mod[2] = lpd_mode & 1;
        mod[3] = (lpd_mode >> 1) & 1;
    } else {
        for (int k = 0; k < 4; k++)
            mod[k] = (lpd_mode >> k) & 1;
    }

    return 0;
}

static int parse_fac(AACUsacElemData *ce, GetBitContext *gb, int use_gain,
                     int len, int transition)
{
    int ret = ff_aac_parse_fac_data(ce, gb, use_gain, len);
    if (ret >= 0 && transition >= 0) {
        av_assert0(transition < FF_ARRAY_ELEMS(ce->ldp.fac));
        ce->ldp.fac[transition] = ce->fac;
    }
    return ret;
}

static int parse_acelp(AACUsacElemData *ce, GetBitContext *gb, int division,
                       int core_mode, int core_frame_len)
{
    static const uint8_t fixed_codebook_bits[8][4] = {
        { 5,  5,  5,  5}, { 9,  9,  5,  5},
        { 9,  9,  9,  9}, {13, 13,  9,  9},
        {13, 13, 13, 13}, {16, 16, 16, 16},
        { 1,  5,  1,  5}, { 1,  5,  5,  5},
    };
    static const uint8_t pitch_bits_1024[4] = { 9, 6, 9, 6 };
    static const uint8_t pitch_bits_768[3]  = { 9, 6, 6 };
    const uint8_t *pitch_bits;
    int nb_subframes;

    if (core_mode > 7)
        return AVERROR_INVALIDDATA;
    if (core_frame_len == 1024) {
        nb_subframes = 4;
        pitch_bits = pitch_bits_1024;
    } else if (core_frame_len == 768) {
        nb_subframes = 3;
        pitch_bits = pitch_bits_768;
    } else {
        return AVERROR_PATCHWELCOME;
    }

    if (get_bits_left(gb) < 2)
        return AVERROR_INVALIDDATA;
    ce->ldp.acelp_mean_energy[division] = get_bits(gb, 2);
    for (int sf = 0; sf < nb_subframes; sf++) {
        const int slot = 4 * division + sf;
        const int bits = pitch_bits[sf] + 1 + 7 +
                         fixed_codebook_bits[core_mode][0] +
                         fixed_codebook_bits[core_mode][1] +
                         fixed_codebook_bits[core_mode][2] +
                         fixed_codebook_bits[core_mode][3];
        if (bits > get_bits_left(gb))
            return AVERROR_INVALIDDATA;
        ce->ldp.acelp_pitch[slot] = get_bits(gb, pitch_bits[sf]);
        ce->ldp.acelp_ltp_filtering[slot] = get_bits1(gb);
        if (core_mode == 5) {
            for (int track = 0; track < 4; track++)
                ce->ldp.acelp_codebook[slot][track] = get_bits(gb, 2);
            for (int track = 4; track < 8; track++)
                ce->ldp.acelp_codebook[slot][track] = get_bits(gb, 14);
        } else {
            for (int track = 0; track < 4; track++)
                ce->ldp.acelp_codebook[slot][track] =
                    get_bits(gb, fixed_codebook_bits[core_mode][track]);
        }
        ce->ldp.acelp_gain[slot] = get_bits(gb, 7);
    }

    return 0;
}

static int get_lpc_mode(GetBitContext *gb, int lpc_set, int *nk_mode)
{
    int mode = 0;

    switch (lpc_set) {
    case 4:
        break;
    case 0:
    case 2:
        mode = get_bits1(gb);
        if (mode)
            *nk_mode = 3;
        break;
    case 1:
        if (!get_bits1(gb)) {
            mode = *nk_mode = 2;
        } else if (!get_bits1(gb)) {
            mode = *nk_mode = 0;
        } else {
            mode = *nk_mode = 1;
        }
        break;
    case 3:
        if (!get_bits1(gb)) {
            mode = *nk_mode = 1;
        } else if (!get_bits1(gb)) {
            mode = *nk_mode = 0;
        } else {
            mode = get_bits1(gb) ? 3 : 2;
            *nk_mode = 2;
        }
        break;
    default:
        return AVERROR_INVALIDDATA;
    }

    return mode;
}

static int append_lpc_index(AACUsacElemData *ce, int value)
{
    if (ce->ldp.nb_lpc_indices >= FF_ARRAY_ELEMS(ce->ldp.lpc_indices))
        return AVERROR_INVALIDDATA;
    ce->ldp.lpc_indices[ce->ldp.nb_lpc_indices++] = value;
    return 0;
}

static int parse_lpc_set(AACUsacElemData *ce, GetBitContext *gb,
                         int lpc_set, int *nk_mode)
{
    const int mode = get_lpc_mode(gb, lpc_set, nk_mode);
    if (mode < 0)
        return mode;
    if (append_lpc_index(ce, mode) < 0)
        return AVERROR_INVALIDDATA;
    if (!mode) {
        if (get_bits_left(gb) < 8)
            return AVERROR_INVALIDDATA;
        if (append_lpc_index(ce, get_bits(gb, 8)) < 0)
            return AVERROR_INVALIDDATA;
    }
    if (lpc_set == 1 && mode == 1)
        return 0;
    return parse_codebook_idx(gb, NULL, *nk_mode, 2,
                              ce->ldp.lpc_indices,
                              &ce->ldp.nb_lpc_indices,
                              FF_ARRAY_ELEMS(ce->ldp.lpc_indices));
}

static int parse_lpc_data(AACUsacElemData *ce, GetBitContext *gb,
                          const uint8_t mod[4],
                          int first_lpd_flag)
{
    int ret, nk_mode = 0;

    ce->ldp.nb_lpc_indices = 0;
    if (get_bits_left(gb) < 8)
        return AVERROR_INVALIDDATA;
    if (append_lpc_index(ce, get_bits(gb, 8)) < 0)
        return AVERROR_INVALIDDATA;
    if ((ret = parse_codebook_idx(gb, NULL, nk_mode, 2,
                                  ce->ldp.lpc_indices,
                                  &ce->ldp.nb_lpc_indices,
                                  FF_ARRAY_ELEMS(ce->ldp.lpc_indices))) < 0)
        return ret;
    if (first_lpd_flag &&
        (ret = parse_lpc_set(ce, gb, 0, &nk_mode)) < 0)
        return ret;
    if (mod[0] < 3 &&
        (ret = parse_lpc_set(ce, gb, 2, &nk_mode)) < 0)
        return ret;
    if (mod[0] < 2 &&
        (ret = parse_lpc_set(ce, gb, 1, &nk_mode)) < 0)
        return ret;
    if (mod[2] < 2 &&
        (ret = parse_lpc_set(ce, gb, 3, &nk_mode)) < 0)
        return ret;

    return 0;
}

/* The USAC AVQ decoder below follows the Apache-2.0 libxaac implementation.
 * Keeping it local avoids a large dependency graph and makes the hot path
 * available for later SIMD and fixed-point specialization. */
static void avq_nearest_neighbor(const int32_t x[8], int32_t y[8], int count,
                                 int32_t rem[8])
{
    int32_t e[8];
    int sum = 0;

    for (int i = 0; i < 8; i++) {
        y[i] = x[i] < 0 ? -(((1 - x[i]) >> 1) << 1)
                        :  (((1 + x[i]) >> 1) << 1);
        sum += y[i];
        if (x[i] & 1)
            rem[i] -= (x[i] < 0 ? -1 : 1) * (1 << count);
        e[i] = rem[i];
    }

    if (sum & 3) {
        int index = 0;
        for (int i = 1; i < 8; i++)
            if (FFABS(e[i]) > FFABS(e[index]))
                index = i;
        if (e[index] < 0) {
            y[index] -= 2;
            rem[index] += 2 << count;
        } else {
            y[index] += 2;
            rem[index] -= 2 << count;
        }
    }
}

static void avq_voronoi_search(const int32_t x[8], int32_t y[8], int count,
                               int32_t rem0[8], int32_t rem1[8])
{
    int32_t shifted[8], y0[8], y1[8];
    int64_t energy0 = 0, energy1 = 0;

    avq_nearest_neighbor(x, y0, count, rem0);
    for (int i = 0; i < 8; i++) {
        if (!x[i]) {
            shifted[i] = rem1[i] ? 0 : -1;
            if (rem1[i])
                rem1[i] -= 1 << count;
        } else {
            shifted[i] = x[i] - 1;
        }
    }
    avq_nearest_neighbor(shifted, y1, count, rem1);
    for (int i = 0; i < 8; i++) {
        y1[i]++;
        energy0 += (int64_t)rem0[i] * rem0[i];
        energy1 += (int64_t)rem1[i] * rem1[i];
    }
    memcpy(y, energy0 < energy1 ? y0 : y1, sizeof(y0));
}

static void avq_decode_voronoi(const int32_t kv[8], int m, int32_t y[8],
                               int count)
{
    int32_t z[8], rem0[8], rem1[8], nearest[8];
    int sum = 0;

    for (int i = 0; i < 8; i++)
        y[i] = kv[7];
    z[7] = y[7] >> count;
    rem0[7] = y[7] & (m - 1);
    for (int i = 6; i >= 1; i--) {
        sum += 2 * kv[i];
        y[i] += 2 * kv[i];
        z[i] = y[i] >> count;
        rem0[i] = y[i] & (m - 1);
    }
    y[0] += 4 * kv[0] + sum;
    z[0] = (y[0] - 2) >> count;
    rem0[0] = m ? (y[0] - 2) % m : y[0] - 2;
    memcpy(rem1, rem0, sizeof(rem0));
    avq_voronoi_search(z, nearest, count, rem0, rem1);
    for (int i = 0; i < 8; i++)
        y[i] -= m * nearest[i];
}

static void avq_rank_permutation(uint32_t rank, int32_t values[8])
{
    int32_t unique[8];
    int weights[8];
    int groups = 0, base = 1;

    unique[0] = values[0];
    weights[0] = 1;
    for (int i = 1; i < 8; i++) {
        if (values[i] != values[i - 1]) {
            groups++;
            unique[groups] = values[i];
            weights[groups] = 1;
        } else {
            weights[groups]++;
            base *= weights[groups];
        }
    }
    if (weights[0] == 8) {
        for (int i = 0; i < 8; i++)
            values[i] = unique[0];
        return;
    }

    int64_t target = (int64_t)rank * base;
    int factorial_base = 1;
    for (int i = 0; i < 8; i++) {
        const int factorial = factorial_base * ixheaacd_factorial_7[i];
        int group = -1;
        do {
            target -= weights[++group] * factorial;
        } while (target >= 0);
        values[i] = unique[group];
        target += weights[group] * factorial;
        factorial_base *= weights[group];
        weights[group]--;
    }
}

static int avq_find_leader(const uint32_t *table, uint32_t index, int size)
{
    int i;
    for (i = 4; i < size; i += 4)
        if (index < table[i])
            break;
    i = FFMIN(i, size);
    if (index < table[i - 2])
        i -= 2;
    if (index < table[i - 1])
        i--;
    return i - 1;
}

static void avq_decode_base(int n, uint32_t index, int32_t out[8])
{
    int leader = 0;
    if (n < 2) {
        memset(out, 0, 8 * sizeof(*out));
        return;
    }
    if (n < 4) {
        const int i = avq_find_leader(ixheaacd_cardinality_offset_table_i3,
                                      index, LPD_LEN_I3);
        leader = ixheaacd_pos_abs_leaders_a3[i];
    } else {
        const int i = avq_find_leader(ixheaacd_cardinality_offset_tab_i4,
                                      index, LPD_LEN_I4);
        leader = ixheaacd_pos_abs_leaders_a4[i];
    }
    for (int i = 0; i < 8; i++)
        out[i] = ixheaacd_absolute_leader_tab_da[leader][i];

    const int table = ixheaacd_iso_code_index_table[leader];
    const int count = ixheaacd_iso_code_num_table[leader];
    const int sign_index = avq_find_leader(ixheaacd_signed_leader_is + table,
                                           index, count);
    int sign = 2 * ixheaacd_iso_code_data_table[table + sign_index];
    for (int i = 7; i >= 0; i--) {
        out[i] *= 1 - (sign & 2);
        sign >>= 1;
    }
    avq_rank_permutation(index -
                         ixheaacd_signed_leader_is[table + sign_index], out);
}

static void avq_decode(int qn, uint32_t index, const int32_t kv[8],
                       int32_t out[8])
{
    if (qn <= 4) {
        avq_decode_base(qn, index, out);
    } else {
        int count = 0;
        int32_t voronoi[8];
        while (qn > 4) {
            count++;
            qn -= 2;
        }
        avq_decode_base(qn, index, out);
        avq_decode_voronoi(kv, 1 << count, voronoi, count);
        for (int i = 0; i < 8; i++)
            out[i] = av_clipl_int32((int64_t)out[i] * (1 << count) +
                                    voronoi[i]);
    }
}

static int decode_avq_indices(const int32_t *indices, const int32_t *end,
                              int32_t vector[16])
{
    int position = 2;
    if (end - indices < 2)
        return AVERROR_INVALIDDATA;
    for (int half = 0; half < 2; half++) {
        int32_t kv[8] = { 0 };
        const int qn = indices[half];
        uint32_t base = 0;
        if (qn > 0) {
            if (end - indices < position + 9)
                return AVERROR_INVALIDDATA;
            base = indices[position++];
            memcpy(kv, indices + position, sizeof(kv));
            position += 8;
        }
        avq_decode(qn, base, kv, vector + 8 * half);
    }
    return position;
}

static void lsf_weights(const float lsf[16], float weights[16], int mode)
{
    static const float factors[4] = { 60.0f, 65.0f, 64.0f, 63.0f };
    float gaps[17];
    gaps[0] = lsf[0];
    gaps[16] = 6400.0f - lsf[15];
    for (int i = 1; i < 16; i++)
        gaps[i] = lsf[i] - lsf[i - 1];
    for (int i = 0; i < 16; i++)
        weights[i] = factors[mode] * sqrtf(gaps[i] * gaps[i + 1]) / 400.0f;
}

static int decode_lsf_abs(float lsf[16], const int32_t *indices,
                          const int32_t *end)
{
    int32_t vector[16];
    const uint8_t *weights;
    if (indices >= end || indices[0] < 0 || indices[0] > 255)
        return AVERROR_INVALIDDATA;
    memcpy(lsf, ixheaacd_dico_lsf_abs_8b_flt + 16 * indices[0],
           16 * sizeof(*lsf));
    weights = ff_usac_lsf_weight_q1 + 16 * indices[0];
    const int consumed = decode_avq_indices(indices + 1, end, vector);
    if (consumed < 0)
        return consumed;
    float minimum = 50.0f;
    for (int i = 0; i < 16; i++) {
        lsf[i] = FFMAX(lsf[i] + 0.5f * weights[i] * vector[i], minimum);
        minimum = lsf[i] + 50.0f;
    }
    minimum = 6350.0f;
    for (int i = 15; i >= 0; i--) {
        lsf[i] = FFMIN(lsf[i], minimum);
        minimum = lsf[i] - 50.0f;
    }
    return consumed + 1;
}

static int decode_lsf_rel(float lsf[16], const int32_t *indices,
                          const int32_t *end, int mode)
{
    int32_t vector[16];
    float weights[16];
    const int consumed = decode_avq_indices(indices, end, vector);
    if (consumed < 0)
        return consumed;
    lsf_weights(lsf, weights, mode);
    float minimum = 50.0f;
    for (int i = 0; i < 16; i++) {
        lsf[i] = FFMAX(lsf[i] + weights[i] * vector[i], minimum);
        minimum = lsf[i] + 50.0f;
    }
    return consumed;
}

static int decode_lsf(AACUsacElemData *ce, int first_lpd_flag,
                      const uint8_t mode[4])
{
    const int32_t *index = ce->ldp.lpc_indices;
    const int32_t *end = index + ce->ldp.nb_lpc_indices;
    int consumed;

    memcpy(ce->ldp.lsf[0], ce->ldp.lsf_prev,
           sizeof(ce->ldp.lsf_prev));
    consumed = decode_lsf_abs(ce->ldp.lsf[4], index, end);
    if (consumed < 0)
        return consumed;
    index += consumed;

#define DECODE_LSF_SET(set, prediction, relative_mode) do {                 \
    if (index >= end)                                                       \
        return AVERROR_INVALIDDATA;                                         \
    const int lpc_mode = *index++;                                          \
    if (!lpc_mode)                                                          \
        consumed = decode_lsf_abs(ce->ldp.lsf[set], index, end);             \
    else {                                                                  \
        memcpy(ce->ldp.lsf[set], (prediction), 16 * sizeof(float));          \
        consumed = decode_lsf_rel(ce->ldp.lsf[set], index, end,              \
                                  (relative_mode));                          \
    }                                                                       \
    if (consumed < 0)                                                       \
        return consumed;                                                    \
    index += consumed;                                                      \
} while (0)

    if (first_lpd_flag)
        DECODE_LSF_SET(0, ce->ldp.lsf[4], 3);
    if (mode[0] < 3)
        DECODE_LSF_SET(2, ce->ldp.lsf[4], 3);
    if (mode[0] < 2) {
        if (index >= end)
            return AVERROR_INVALIDDATA;
        const int lpc_mode = *index++;
        if (lpc_mode == 1) {
            for (int i = 0; i < 16; i++)
                ce->ldp.lsf[1][i] = 0.5f * (ce->ldp.lsf[0][i] +
                                             ce->ldp.lsf[2][i]);
        } else {
            if (!lpc_mode)
                consumed = decode_lsf_abs(ce->ldp.lsf[1], index, end);
            else {
                memcpy(ce->ldp.lsf[1], ce->ldp.lsf[2],
                       sizeof(ce->ldp.lsf[1]));
                consumed = decode_lsf_rel(ce->ldp.lsf[1], index, end, 2);
            }
            if (consumed < 0)
                return consumed;
            index += consumed;
        }
    }
    if (mode[2] < 2) {
        if (index >= end)
            return AVERROR_INVALIDDATA;
        const int lpc_mode = *index++;
        if (lpc_mode == 1) {
            for (int i = 0; i < 16; i++)
                ce->ldp.lsf[3][i] = 0.5f * (ce->ldp.lsf[2][i] +
                                             ce->ldp.lsf[4][i]);
            consumed = decode_lsf_rel(ce->ldp.lsf[3], index, end, 1);
        } else {
            const float *prediction = lpc_mode == 3 ? ce->ldp.lsf[4]
                                                     : ce->ldp.lsf[2];
            if (!lpc_mode)
                consumed = decode_lsf_abs(ce->ldp.lsf[3], index, end);
            else {
                memcpy(ce->ldp.lsf[3], prediction, sizeof(ce->ldp.lsf[3]));
                consumed = decode_lsf_rel(ce->ldp.lsf[3], index, end, 2);
            }
        }
        if (consumed < 0)
            return consumed;
        index += consumed;
    }
#undef DECODE_LSF_SET
    if (first_lpd_flag)
        memcpy(ce->ldp.lsf[0], ce->ldp.lsf_prev,
               sizeof(ce->ldp.lsf_prev));
    return 0;
}

static void acelp_decode_1pulse(unsigned index, int bits, int offset,
                                int track, float code[64])
{
    const int position = (index & ((1U << bits) - 1)) + offset;
    const float sign = (index >> bits) & 1 ? -1.0f : 1.0f;
    code[4 * position + track] += sign;
}

static void acelp_decode_2pulse(unsigned index, int bits, int offset,
                                int track, float code[64])
{
    const unsigned mask = (1U << bits) - 1;
    const int position0 = ((index >> bits) & mask) + offset;
    const int position1 = (index & mask) + offset;
    float sign = (index >> (2 * bits)) & 1 ? -1.0f : 1.0f;

    code[4 * position0 + track] += sign;
    if (position1 < position0)
        sign = -sign;
    code[4 * position1 + track] += sign;
}

static void acelp_decode_3pulse(unsigned index, int bits, int offset,
                                int track, float code[64])
{
    const unsigned mask = (1U << (2 * bits - 1)) - 1;
    const int offset2 = offset +
        (((index >> (2 * bits - 1)) & 1) << (bits - 1));

    acelp_decode_2pulse(index & mask, bits - 1, offset2, track, code);
    acelp_decode_1pulse((index >> (2 * bits)) & ((1U << (bits + 1)) - 1),
                        bits, offset, track, code);
}

static void acelp_decode_4pulse_section(unsigned index, int offset,
                                        int track, float code[64])
{
    acelp_decode_2pulse(index & 31, 2,
                        offset + (((index >> 5) & 1) << 2), track, code);
    acelp_decode_2pulse((index >> 6) & 127, 3, offset, track, code);
}

static void acelp_decode_4pulse(unsigned index, int track, float code[64])
{
    switch ((index >> 14) & 3) {
    case 0:
        acelp_decode_4pulse_section(index, (index >> 13) & 1 ? 8 : 0,
                                    track, code);
        break;
    case 1:
        acelp_decode_1pulse(index >> 10, 3, 0, track, code);
        acelp_decode_3pulse(index, 3, 8, track, code);
        break;
    case 2:
        acelp_decode_2pulse(index >> 7, 3, 0, track, code);
        acelp_decode_2pulse(index, 3, 8, track, code);
        break;
    case 3:
        acelp_decode_3pulse(index >> 4, 3, 0, track, code);
        acelp_decode_1pulse(index, 3, 8, track, code);
        break;
    }
}

static void acelp_decode_codebook(const uint16_t indices[8], int mode,
                                  float code[64])
{
    static const uint8_t code_bits[8] = { 20, 28, 36, 44, 52, 64, 12, 16 };
    const int bits = code_bits[mode];

    memset(code, 0, 64 * sizeof(*code));
    if (bits == 12) {
        for (int track = 0; track < 4; track += 2)
            acelp_decode_1pulse(indices[2 * (track / 2) + 1], 4, 0,
                                2 * indices[2 * (track / 2)] + track / 2,
                                code);
    } else if (bits == 16) {
        int input = 1;
        const int empty_track = indices[0] ? 3 : 1;
        for (int track = 0; track < 4; track++)
            if (track != empty_track)
                acelp_decode_1pulse(indices[input++], 4, 0, track, code);
    } else {
        for (int track = 0; track < 4; track++) {
            const unsigned index = bits == 64
                ? ((unsigned)indices[track] << 14) + indices[track + 4]
                : indices[track];
            if (bits == 20 || (bits == 28 && track >= 2))
                acelp_decode_1pulse(index, 4, 0, track, code);
            else if (bits == 28 || bits == 36 ||
                     (bits == 44 && track >= 2))
                acelp_decode_2pulse(index, 4, 0, track, code);
            else if (bits == 44 || bits == 52)
                acelp_decode_3pulse(index, 4, 0, track, code);
            else
                acelp_decode_4pulse(index, track, code);
        }
    }
}

static void acelp_pitch_excitation(float *excitation, int pitch_lag,
                                   int fraction)
{
    fraction = -fraction;
    float *source = excitation - pitch_lag;
    if (fraction < 0) {
        fraction += 4;
        source--;
    }
    for (int sample = 0; sample < 65; sample++, source++) {
        const float *left = source;
        const float *right = source + 1;
        const float *filter_left = ff_usac_acelp_interpolation + fraction;
        const float *filter_right = ff_usac_acelp_interpolation + 4 - fraction;
        float value = 0.0f;
        for (int tap = 0; tap < 16; tap++) {
            value += *left-- * *filter_left + *right++ * *filter_right;
            filter_left += 4;
            filter_right += 4;
        }
        excitation[sample] = value;
    }
}

static void acelp_synthesis_filter(const float lpc[17], const float input[64],
                                   float output[64], float memory[16])
{
    float buffer[16 + 64];
    memcpy(buffer, memory, 16 * sizeof(*buffer));
    for (int sample = 0; sample < 64; sample++) {
        float value = input[sample];
        for (int tap = 1; tap <= 16; tap++)
            value -= lpc[tap] * buffer[16 + sample - tap];
        output[sample] = buffer[16 + sample] = value;
    }
    memcpy(memory, buffer + 64, 16 * sizeof(*memory));
}

static float lpd_past_synthesis(const AACUsacElemData *ce,
                                const SingleChannelElement *sce,
                                int offset, int relative)
{
    const int position = offset + relative;

    if (position >= 0)
        return sce->output[position];
    return ce->ldp.synthesis_history[FF_ARRAY_ELEMS(ce->ldp.synthesis_history) +
                                     position];
}

static void lpd_set_past_synthesis(AACUsacElemData *ce,
                                   SingleChannelElement *sce,
                                   int offset, int relative, float value)
{
    const int position = offset + relative;

    if (position >= 0)
        sce->output[position] = value;
    else
        ce->ldp.synthesis_history[FF_ARRAY_ELEMS(ce->ldp.synthesis_history) +
                                  position] = value;
}

static void apply_tcx_to_acelp_fac(AACDecContext *ac, AACUsacElemData *ce,
                                   SingleChannelElement *sce, int offset,
                                   int fac_length, const float lsf[16])
{
    const AACUsacFacData *fac = &ce->ldp.fac[offset / (2 * fac_length)];
    float *source = sce->ltp_state;
    float *signal = source + 128;
    float *combined = source + 512;
    float lsp[16], fallback_lpc[17], weighted_lpc[17];
    const float *previous_lpc = ce->ldp.acelp_lpc_prev[1];
    const int history = 2 * fac_length;
    const int combined_length = history + 16;

    if (fac->length != fac_length)
        return;
    for (int i = 0; i < fac_length / 2; i++) {
        source[i] = ce->ldp.fac_gain * fac->coeffs[2 * i];
        source[fac_length / 2 + i] =
            ce->ldp.fac_gain * fac->coeffs[fac_length - 2 * i - 1];
    }
    for (int i = 0; i < fac_length / 8; i++) {
        source[i] *= ce->ldp.fac_fd_data[2 * i];
        source[fac_length - 1 - i] *= ce->ldp.fac_fd_data[2 * i + 1];
    }
    fac_transform(ac, signal, source, fac_length);

    for (int i = 0; i < 16; i++)
        lsp[i] = cosf(lsf[i] * ((float)M_PI / 6400.0f));
    lsp_to_lpc(lsp, fallback_lpc);
    if (previous_lpc[0] == 0.0f)
        previous_lpc = fallback_lpc;
    weighted_lpc[0] = fallback_lpc[0];
    float weight = 0.92f;
    for (int i = 1; i <= 16; i++) {
        weighted_lpc[i] = weight * fallback_lpc[i];
        weight *= 0.92f;
    }

    /* Add FAC to the last half-division of TCX output. Rebuild excitation
     * from the whole preceding TCX division plus the LPC filter history.
     * The pitch predictor can reach past the FAC-corrected portion. */
    for (int sample = 0; sample < fac_length; sample++) {
        float value = signal[sample];
        for (int tap = 1; tap <= 16 && tap <= sample; tap++)
            value -= weighted_lpc[tap] * signal[sample - tap];
        signal[sample] = value;
    }
    for (int i = 0; i < combined_length; i++)
        combined[i] = lpd_past_synthesis(ce, sce, offset,
                                         i - combined_length);
    for (int i = 0; i < fac_length; i++) {
        const int sample = combined_length - fac_length + i;
        combined[sample] += signal[i];
        lpd_set_past_synthesis(ce, sce, offset, i - fac_length,
                               combined[sample]);
    }

    /* Pre-emphasize the corrected output before applying the TCX LPC
     * analysis filter to recover the excitation. */
    for (int i = combined_length - 1; i > 0; i--)
        combined[i] -= 0.68f * combined[i - 1];
    combined[0] -= 0.68f *
        lpd_past_synthesis(ce, sce, offset, -combined_length - 1);

    for (int i = 0; i < 16; i++)
        ce->ldp.acelp_synthesis[i] =
            combined[combined_length - 16 + i] * 32768.0f;
    ce->ldp.acelp_deemphasis =
        lpd_past_synthesis(ce, sce, offset, -1) * 32768.0f;

    for (int i = 0; i < history; i++) {
        const int sample = 16 + i;
        float residual = combined[sample];
        for (int tap = 1; tap <= 16; tap++)
            residual += previous_lpc[tap] * combined[sample - tap];
        signal[i] = residual * 32768.0f;
    }
#if defined(FFMPEG_STM32H743_DRM_MONO)
    {
        const int start = (ce->ldp.acelp_excitation_pos + 320 - history) % 320;
        const int first = FFMIN(history, 320 - start);
        memcpy(ce->ldp.acelp_excitation + start, signal,
               first * sizeof(*signal));
        memcpy(ce->ldp.acelp_excitation, signal + first,
               (history - first) * sizeof(*signal));
    }
#else
    memcpy(ce->ldp.acelp_excitation + 320 - history, signal,
           history * sizeof(*signal));
#endif
}

static FFMPEG_MCU_ITCM void synthesize_acelp(AACDecContext *ac, AACUsacElemData *ce,
                             SingleChannelElement *sce, int division,
                             int division_len, int previous_mode,
                             const float old_lsf[16],
                             const float new_lsf[16], int preserve_fac_tail)
{
#if defined(FFMPEG_MCU_FAST_ACELP_GAIN)
    /* 8 * 10^(.05 * (18 + 12 * mean_energy_index)).  The bitstream index
     * is two bits wide.  Folding this constant part turns the per-subframe
     * powf(log10f(energy)) expression below into a square root and divide. */
    static const float mean_energy_scale[4] = {
          63.546258777f,  252.982212813f,
        1007.140329435f, 4009.497869919f,
    };
#endif
    const int nb_subframes = division_len / 64;
    const int core_rate = ac->oc[1].m4ac.sample_rate;
    const int pitch_offset = (core_rate * 34 + 6400) / 12800 - 34;
    const int pitch_minimum = 34 + pitch_offset;
    const int pitch_fr2 = 128 - pitch_offset;
    const int pitch_fr1 = 160;
    const int pitch_maximum = 231 + 6 * pitch_offset;
    float old_lsp[16], new_lsp[16];
    float lsf_distance = 0.0f;
    float *scratch = sce->ltp_state;
    float *excitation_buffer = scratch;
    float *code = excitation_buffer + 320 + 65;
    float *filtered_pitch = code + 64;
    float *post = filtered_pitch + 64;
    float *synthesis = post + 64;
    int pitch_range_min = pitch_minimum;
    int pitch_range_max = pitch_minimum + 15;

    if (previous_mode > 0)
        apply_tcx_to_acelp_fac(ac, ce, sce, division * division_len,
                               division_len / 2, old_lsf);

    for (int i = 0; i < 16; i++) {
        old_lsp[i] = cosf(old_lsf[i] * ((float)M_PI / 6400.0f));
        new_lsp[i] = cosf(new_lsf[i] * ((float)M_PI / 6400.0f));
        lsf_distance += (new_lsf[i] - old_lsf[i]) *
                        (new_lsf[i] - old_lsf[i]);
    }
    for (int sf = 0; sf < nb_subframes; sf++) {
        const int slot = 4 * division + sf;
        const int absolute_sample = division * division_len + 64 * sf;
        const float interpolation = (sf + 0.5f) / nb_subframes;
        float lsp[16], lpc[17];
#if !defined(FFMPEG_STM32H743_DRM_MONO)
        float *excitation = excitation_buffer + 320;
#endif
        int pitch_lag, pitch_fraction;
        int pitch_index = ce->ldp.acelp_pitch[slot];

        for (int i = 0; i < 16; i++)
            lsp[i] = old_lsp[i] + interpolation * (new_lsp[i] - old_lsp[i]);
        lsp_to_lpc(lsp, lpc);

        if (!sf || (division_len == 256 && sf == 2)) {
            if (pitch_index < (pitch_fr2 - pitch_minimum) * 4) {
                pitch_lag = pitch_minimum + pitch_index / 4;
                pitch_fraction = pitch_index & 3;
            } else if (pitch_index < (pitch_fr2 - pitch_minimum) * 4 +
                                      (pitch_fr1 - pitch_fr2) * 2) {
                pitch_index -= (pitch_fr2 - pitch_minimum) * 4;
                pitch_lag = pitch_fr2 + pitch_index / 2;
                pitch_fraction = 2 * (pitch_index & 1);
            } else {
                pitch_lag = pitch_index + pitch_fr1 -
                            (pitch_fr2 - pitch_minimum) * 4 -
                            (pitch_fr1 - pitch_fr2) * 2;
                pitch_fraction = 0;
            }
            pitch_range_min = av_clip(pitch_lag - 8, pitch_minimum,
                                      pitch_maximum - 15);
            pitch_range_max = pitch_range_min + 15;
        } else {
            pitch_lag = pitch_range_min + pitch_index / 4;
            pitch_fraction = pitch_index & 3;
        }
        pitch_lag = av_clip(pitch_lag, pitch_minimum, pitch_range_max);

#if defined(FFMPEG_STM32H743_DRM_MONO)
        /* The interpolator only reads pitch_lag+16 causal samples.  Gather
         * that live window from a 320-sample ring instead of copying all 320
         * samples and then shifting 256 samples after every subframe. */
        const int excitation_history = pitch_lag + 16;
        const int excitation_start =
            (ce->ldp.acelp_excitation_pos + 320 - excitation_history) % 320;
        const int excitation_first = FFMIN(excitation_history,
                                           320 - excitation_start);
        float *excitation = excitation_buffer + excitation_history;
        memcpy(excitation_buffer,
               ce->ldp.acelp_excitation + excitation_start,
               excitation_first * sizeof(*excitation_buffer));
        memcpy(excitation_buffer + excitation_first,
               ce->ldp.acelp_excitation,
               (excitation_history - excitation_first) *
               sizeof(*excitation_buffer));
#else
        memcpy(excitation_buffer, ce->ldp.acelp_excitation,
               sizeof(ce->ldp.acelp_excitation));
#endif
        acelp_pitch_excitation(excitation, pitch_lag, pitch_fraction);
        if (!ce->ldp.acelp_ltp_filtering[slot]) {
            for (int i = 0; i < 64; i++)
                filtered_pitch[i] = 0.18f * excitation[i - 1] +
                                    0.64f * excitation[i] +
                                    0.18f * excitation[i + 1];
            memcpy(excitation, filtered_pitch, 64 * sizeof(*filtered_pitch));
        }

        acelp_decode_codebook(ce->ldp.acelp_codebook[slot],
                              ce->ldp.acelp_core_mode, code);
        for (int i = 63; i > 0; i--)
            code[i] -= 0.3f * code[i - 1];
        if (pitch_lag + (pitch_fraction > 2) < 64) {
            const int sharpened_lag = pitch_lag + (pitch_fraction > 2);
            for (int i = sharpened_lag; i < 64; i++)
                code[i] += 0.85f * code[i - sharpened_lag];
        }

        float innovation_energy = 0.01f;
        for (int i = 0; i < 64; i++)
            innovation_energy += code[i] * code[i];
        const int gain_index = ce->ldp.acelp_gain[slot];
#if defined(FFMPEG_MCU_FAST_ACELP_GAIN)
        /* 10^(.05 * (mean - 10*log10(E/64)))
         *      == 8 * 10^(.05 * mean) / sqrt(E) */
        const float estimated_gain =
            mean_energy_scale[ce->ldp.acelp_mean_energy[division]] /
            sqrtf(innovation_energy);
#else
        const float mean_energy = 18.0f +
                                  12.0f * ce->ldp.acelp_mean_energy[division];
        const float estimated_gain = powf(10.0f, 0.05f *
            (mean_energy - 10.0f * log10f(innovation_energy / 64.0f)));
#endif
        const float pitch_gain = ff_usac_acelp_gain[2 * gain_index];
        const float code_gain = ff_usac_acelp_gain[2 * gain_index + 1] *
                                estimated_gain;
        float pitch_energy = 0.0f;
        for (int i = 0; i < 64; i++)
            pitch_energy += excitation[i] * excitation[i];
        pitch_energy *= pitch_gain * pitch_gain;
        const float scaled_innovation_energy = innovation_energy *
                                               code_gain * code_gain;
        const float rv = (pitch_energy - scaled_innovation_energy) /
                         (pitch_energy + scaled_innovation_energy);
        const float stability = av_clipf(1.25f - lsf_distance / 400000.0f,
                                         0.0f, 1.0f);

        for (int i = 0; i < 64; i++)
            excitation[i] = pitch_gain * excitation[i] + code_gain * code[i];

        float target = code_gain;
        if (target < ce->ldp.acelp_gain_threshold)
            target = FFMIN(target * 1.19f, ce->ldp.acelp_gain_threshold);
        else
            target = FFMAX(target / 1.19f, ce->ldp.acelp_gain_threshold);
        ce->ldp.acelp_gain_threshold = target;
        const float smooth_factor = stability * 0.5f * (1.0f - rv);
        const float smooth_gain = smooth_factor * target +
                                  (1.0f - smooth_factor) * code_gain;
        const float cpe = 0.125f * (1.0f + rv);
        for (int i = 0; i < 64; i++) {
            const float previous = i ? code[i - 1] : 0.0f;
            const float next = i < 63 ? code[i + 1] : 0.0f;
            post[i] = excitation[i] - code_gain * code[i] +
                      smooth_gain * code[i] -
                      cpe * smooth_gain * (previous + next);
        }
        acelp_synthesis_filter(lpc, post, synthesis,
                               ce->ldp.acelp_synthesis);
        if (sf >= nb_subframes - 2) {
            memcpy(ce->ldp.acelp_lpc_prev[sf - (nb_subframes - 2)], lpc,
                   sizeof(ce->ldp.acelp_lpc_prev[0]));
        }
        for (int i = 0; i < 64; i++) {
            synthesis[i] += 0.68f * ce->ldp.acelp_deemphasis;
            ce->ldp.acelp_deemphasis = synthesis[i];
            sce->output[absolute_sample + i] = synthesis[i] / 32768.0f;
        }

#if defined(FFMPEG_STM32H743_DRM_MONO)
        memcpy(ce->ldp.acelp_excitation + ce->ldp.acelp_excitation_pos,
               excitation, 64 * sizeof(*excitation));
        ce->ldp.acelp_excitation_pos += 64;
        if (ce->ldp.acelp_excitation_pos == 320)
            ce->ldp.acelp_excitation_pos = 0;
#else
        memmove(ce->ldp.acelp_excitation,
                ce->ldp.acelp_excitation + 64,
                (320 - 64) * sizeof(*ce->ldp.acelp_excitation));
        memcpy(ce->ldp.acelp_excitation + 320 - 64, excitation,
               64 * sizeof(*excitation));
#endif
    }

    /* Only a following TCX division can consume these tails. The render
     * loop has already parsed the next division's mode within this AU. */
    if (!preserve_fac_tail)
        return;

    /* Keep the tails at the frame boundary, where the next mode is unknown. */
    {
        const int fac_length = division_len / 2;
        const int end = (division + 1) * division_len;
        float *fac_state = sce->saved;
        float *history = scratch + 1024;
        float *zero_response = history + 16;
        float lpc[17];
        float deemphasis = sce->output[end - 1] * 32768.0f;

        memcpy(fac_state, sce->output + end - fac_length - 1,
               (fac_length + 1) * sizeof(*fac_state));
        memcpy(history, ce->ldp.acelp_synthesis, 16 * sizeof(*history));
        lsp_to_lpc(new_lsp, lpc);
        for (int sample = 0; sample < fac_length; sample++) {
            float value = 0.0f;
            for (int tap = 1; tap <= 16; tap++)
                value -= lpc[tap] * zero_response[sample - tap];
            zero_response[sample] = value;
        }
        for (int sample = 0; sample < fac_length; sample++) {
            deemphasis = zero_response[sample] + 0.68f * deemphasis;
            fac_state[fac_length + 1 + sample] = deemphasis / 32768.0f;
        }
    }
}

static void tcx_noise_fill(float *spectrum, int length, int noise_factor,
                           unsigned int *seed)
{
    const float level = (8 - noise_factor) * (1.0f / 16.0f);

    for (int start = length / 6; start < length; start += 8) {
        const int end = FFMIN(start + 8, length);
        float energy = 0.0f;

        for (int i = start; i < end; i++)
            energy += spectrum[i] * spectrum[i];
        if (energy != 0.0f)
            continue;

        for (int i = start; i < end; i++) {
            *seed = *seed * 69069U + 5U;
            spectrum[i] = (*seed & 0x10000) ? -level : level;
        }
    }
}

static void tcx_low_frequency_deemphasis(float *spectrum, int length,
                                         float *factors)
{
    const int end = length / 4;
    float maximum = 0.01f;
    float factor = 0.1f;

    for (int start = 0; start < end; start += 8) {
        float energy = 0.01f;
        for (int i = start; i < start + 8; i++)
            energy += spectrum[i] * spectrum[i];
        maximum = FFMAX(maximum, energy);
    }

    for (int start = 0; start < end; start += 8) {
        float energy = 0.01f;
        for (int i = start; i < start + 8; i++)
            energy += spectrum[i] * spectrum[i];
        factor = FFMAX(factor, sqrtf(energy / maximum));
        for (int i = start; i < start + 8; i++)
            spectrum[i] *= factor;
        if (factors)
            factors[start / 8] = factor;
    }
}

static void lsp_to_lpc(const float lsp[16], float lpc[17])
{
    float poly1[10] = { 0.0f };
    float poly2[10] = { 0.0f };
    float *f1 = poly1 + 1;
    float *f2 = poly2 + 1;

    f1[0] = f2[0] = 1.0f;
    for (int i = 1; i <= 8; i++) {
        const float b1 = -2.0f * lsp[2 * i - 2];
        const float b2 = -2.0f * lsp[2 * i - 1];
        f1[i] = b1 * f1[i - 1] + 2.0f * f1[i - 2];
        f2[i] = b2 * f2[i - 1] + 2.0f * f2[i - 2];
        for (int j = i - 1; j > 0; j--) {
            f1[j] += b1 * f1[j - 1] + f1[j - 2];
            f2[j] += b2 * f2[j - 1] + f2[j - 2];
        }
    }

    float *p1 = poly1 + 9;
    float *p2 = poly2 + 9;
    for (int i = 0; i < 8; i++) {
        p1[0] += p1[-1];
        p2[0] -= p2[-1];
        p1--;
        p2--;
    }

    lpc[0] = 1.0f;
    for (int i = 0; i < 8; i++) {
        lpc[i + 1] = 0.5f * (poly1[i + 2] + poly2[i + 2]);
        lpc[16 - i] = 0.5f * (poly1[i + 2] - poly2[i + 2]);
    }
}

static void lsp_to_fdns_gains(const float lsp[16], float gains[64], int count)
{
    float lpc[17];
    float weight = 1.0f;

    lsp_to_lpc(lsp, lpc);
    for (int i = 1; i < 17; i++) {
        weight *= 0.92f;
        lpc[i] *= weight;
    }

    for (int bin = 0; bin < count; bin++) {
        const float angle = (float)M_PI * (bin + 0.5f) / count;
        float real = 0.0f, imaginary = 0.0f;
#if defined(FFMPEG_MCU_FAST_FDNS)
        float step_sine, step_cosine;
        float sine = 0.0f, cosine = 1.0f;

        /* The response is evaluated on consecutive powers of one complex
         * unit vector.  Seed it once per bin instead of range-reducing and
         * evaluating sin/cos for all seventeen LPC taps. */
        __builtin_sincosf(angle, &step_sine, &step_cosine);
        for (int i = 0; i < 17; i++) {
            const float next_cosine = cosine * step_cosine - sine * step_sine;
            const float next_sine = sine * step_cosine + cosine * step_sine;
            real += lpc[i] * cosine;
            imaginary -= lpc[i] * sine;
            cosine = next_cosine;
            sine = next_sine;
        }
#else
        for (int i = 0; i < 17; i++) {
#if defined(FFMPEG_STM32H743_DRM_MONO)
            float sine, cosine;
            __builtin_sincosf(i * angle, &sine, &cosine);
            real += lpc[i] * cosine;
            imaginary -= lpc[i] * sine;
#else
            real += lpc[i] * cosf(i * angle);
            imaginary -= lpc[i] * sinf(i * angle);
#endif
        }
#endif
#if defined(FFMPEG_MCU_FAST_FDNS)
        /* LPC response components are bounded here, so hypotf's general
         * overflow/underflow scaling is pure overhead on an MCU. */
        gains[bin] = 1.0f /
                     (sqrtf(real * real + imaginary * imaginary) + FLT_EPSILON);
#else
        gains[bin] = 1.0f / (hypotf(real, imaginary) + FLT_EPSILON);
#endif
    }
}

static void tcx_noise_shape(float *spectrum, float *shaped, int length,
                            int bands,
                            const float old_lsf[16], const float new_lsf[16])
{
    float old_gain[64], new_gain[64];
    float old_lsp[16], new_lsp[16], midpoint_lsp[16];
    const int bins_per_band = length / bands;
    const int subframes = length / 64;
    const float new_weight = 0.5f - 0.5f / subframes;
    float previous = 0.0f;

    av_assert0(bands <= FF_ARRAY_ELEMS(old_gain));
    for (int i = 0; i < 16; i++) {
        old_lsp[i] = cosf(old_lsf[i] * ((float)M_PI / 6400.0f));
        new_lsp[i] = cosf(new_lsf[i] * ((float)M_PI / 6400.0f));
        midpoint_lsp[i] = old_lsp[i] * (1.0f - new_weight) +
                          new_lsp[i] * new_weight;
    }
    lsp_to_fdns_gains(midpoint_lsp, old_gain, bands);
    lsp_to_fdns_gains(new_lsp, new_gain, bands);
    for (int i = 0; i < length; i++) {
        const int band = i / bins_per_band;
        const float denominator = old_gain[band] + new_gain[band];
        const float a = 2.0f * old_gain[band] * new_gain[band] / denominator;
        const float b = (new_gain[band] - old_gain[band]) / denominator;
        shaped[i] = a * spectrum[i] + b * previous;
        previous = shaped[i];
    }
    for (int i = 0; i < length / 2; i++) {
        spectrum[i] = shaped[2 * i];
        spectrum[length / 2 + i] = shaped[length - 2 * i - 1];
    }
}

static void tcx_imdct_reorder(float *dst, const float *src, int length,
                              int fac_length)
{
    const int l = 2 * fac_length;
    const int m = length - l;

    for (int i = 0; i < m / 2; i++) {
        dst[l + m / 2 - 1 - i] = -src[m / 2 + l / 2 + i];
        dst[l + m / 2 + i] = -src[m / 2 + l / 2 - 1 - i];
    }
    for (int i = 0; i < l / 2; i++) {
        dst[i] = src[m + l / 2 + i];
        dst[l - 1 - i] = -src[m + l / 2 + i];
        dst[l + m + i] = -src[l / 2 - 1 - i];
        dst[2 * l + m - 1 - i] = -src[l / 2 - 1 - i];
    }
}

static void tcx_transform(AACDecContext *ac, float *spectrum, int length,
                          float gain)
{
    AVTXContext *fft;
    av_tx_fn fft_fn;
    AVComplexFloat *z = (AVComplexFloat *)ac->buf_mdct;
    const int half = length / 2;

    switch (half) {
    case 96:  fft = ac->tcx_fft96;  fft_fn = ac->tcx_fft96_fn;  break;
    case 128: fft = ac->tcx_fft128; fft_fn = ac->tcx_fft128_fn; break;
    case 192: fft = ac->tcx_fft192; fft_fn = ac->tcx_fft192_fn; break;
    case 256: fft = ac->tcx_fft256; fft_fn = ac->tcx_fft256_fn; break;
    case 384: fft = ac->tcx_fft384; fft_fn = ac->tcx_fft384_fn; break;
    case 512: fft = ac->tcx_fft512; fft_fn = ac->tcx_fft512_fn; break;
    default: av_assert0(0);
    }

#if defined(FFMPEG_MCU_FAST_TCX_ROTATION)
    const float phase_step = (float)M_PI / length;
    float step_sine, step_cosine;
    float sine = 0.0f, cosine = 1.0f;
    __builtin_sincosf(phase_step, &step_sine, &step_cosine);
    for (int i = 0; i < half; i++) {
        const float next_cosine = cosine * step_cosine - sine * step_sine;
        const float next_sine = sine * step_cosine + cosine * step_sine;
        z[i].re = spectrum[i] * cosine + spectrum[half + i] * sine;
        z[i].im = spectrum[half + i] * cosine - spectrum[i] * sine;
        cosine = next_cosine;
        sine = next_sine;
    }
#else
    for (int i = 0; i < half; i++) {
        const float angle = (float)M_PI * i / length;
        const float cosine = cosf(angle);
        const float sine = sinf(angle);
        z[i].re = spectrum[i] * cosine + spectrum[half + i] * sine;
        z[i].im = spectrum[half + i] * cosine - spectrum[i] * sine;
    }
#endif
    fft_fn(fft, z, z, sizeof(*z));

    const float scale = gain * (2.0f / (length * 32768.0f));
#if defined(FFMPEG_MCU_FAST_TCX_ROTATION)
    __builtin_sincosf(0.25f * phase_step, &sine, &cosine);
    for (int i = 0; i < half; i++) {
        const float next_cosine = cosine * step_cosine - sine * step_sine;
        const float next_sine = sine * step_cosine + cosine * step_sine;
        spectrum[2 * i] = (z[i].re * cosine + z[i].im * sine) * scale;
        spectrum[length - 1 - 2 * i] =
            (z[i].re * sine - z[i].im * cosine) * scale;
        cosine = next_cosine;
        sine = next_sine;
    }
#else
    for (int i = 0; i < half; i++) {
        const float angle = (float)M_PI * (i + 0.25f) / length;
        const float cosine = cosf(angle);
        const float sine = sinf(angle);
        spectrum[2 * i] = (z[i].re * cosine + z[i].im * sine) * scale;
        spectrum[length - 1 - 2 * i] =
            (z[i].re * sine - z[i].im * cosine) * scale;
    }
#endif
}

static void fac_transform(AACDecContext *ac, float *dst,
                          const float *source, int length)
{
    const int half = length / 2;
    const float scale = 2.0f / (length * 32768.0f);
    AVTXContext *fft = length == 96 ? ac->tcx_fft48 : ac->tcx_fft64;
    av_tx_fn fft_fn = length == 96 ? ac->tcx_fft48_fn : ac->tcx_fft64_fn;
    AVComplexFloat *z = (AVComplexFloat *)ac->buf_mdct;

    av_assert0(length == 96 || length == 128);

#if defined(FFMPEG_MCU_FAST_TCX_ROTATION)
    const float phase_step = (float)M_PI / length;
    float step_sine, step_cosine;
    float sine = 0.0f, cosine = 1.0f;
    __builtin_sincosf(phase_step, &step_sine, &step_cosine);
    for (int i = 0; i < half; i++) {
        const float next_cosine = cosine * step_cosine - sine * step_sine;
        const float next_sine = sine * step_cosine + cosine * step_sine;
        z[i].re = source[i] * cosine + source[half + i] * sine;
        z[i].im = source[half + i] * cosine - source[i] * sine;
        cosine = next_cosine;
        sine = next_sine;
    }
#else
    for (int i = 0; i < half; i++) {
        const float angle = (float)M_PI * i / length;
        const float cosine = cosf(angle);
        const float sine = sinf(angle);
        z[i].re = source[i] * cosine + source[half + i] * sine;
        z[i].im = source[half + i] * cosine - source[i] * sine;
    }
#endif
    fft_fn(fft, z, z, sizeof(*z));
#if defined(FFMPEG_MCU_FAST_TCX_ROTATION)
    __builtin_sincosf(0.25f * phase_step, &sine, &cosine);
    for (int bin = 0; bin < half; bin++) {
        const float next_cosine = cosine * step_cosine - sine * step_sine;
        const float next_sine = sine * step_cosine + cosine * step_sine;
        dst[2 * bin] = (z[bin].re * cosine + z[bin].im * sine) * scale;
        dst[length - 1 - 2 * bin] =
            (z[bin].re * sine - z[bin].im * cosine) * scale;
        cosine = next_cosine;
        sine = next_sine;
    }
#else
    for (int bin = 0; bin < half; bin++) {
        const float angle = (float)M_PI * (bin + 0.25f) / length;
        const float cosine = cosf(angle);
        const float sine = sinf(angle);
        dst[2 * bin] = (z[bin].re * cosine + z[bin].im * sine) * scale;
        dst[length - 1 - 2 * bin] =
            (z[bin].re * sine - z[bin].im * cosine) * scale;
    }
#endif
}

/* FAC/TCX windows use the same half-sine samples as FFmpeg's existing
 * transform windows.  Reuse the read-only tables on the MCU rather than
 * evaluating sinf() for every output sample.  The 768-sample core has a
 * non-power-of-two FAC and retains the original scalar fallback. */
static const float *fac_sine_window(int fac_length)
{
#if defined(FFMPEG_STM32H743_DRM_MONO)
    if (fac_length != 128)
        return NULL;
#if !CONFIG_HARDCODED_TABLES
    ff_init_ff_sine_windows(8);
#endif
    return ff_sine_256;
#else
    return NULL;
#endif
}

static av_always_inline float fac_sine_sample(const float *window,
                                              int index, int fac_length)
{
    return window ? window[index] :
           sinf((index + 0.5f) * ((float)M_PI / (4.0f * fac_length)));
}

static void synthesize_fac(AACDecContext *ac, float *dst, float *source,
                           const AACUsacFacData *fac,
                           int fac_length, float fac_gain,
                           const float *deemphasis, const float lsf[16],
                           const float *previous)
{
    float lsp[16], lpc[17], weighted_lpc[17], memory[16] = { 0.0f };
    const float *window = fac_sine_window(fac_length);

    for (int i = 0; i < fac_length / 2; i++) {
        source[i] = fac_gain * fac->coeffs[2 * i];
        source[fac_length / 2 + i] =
            fac_gain * fac->coeffs[fac_length - 2 * i - 1];
    }
    for (int i = 0; i < fac_length / 8; i++) {
        source[i] *= deemphasis[2 * i];
        source[fac_length - 1 - i] *= deemphasis[2 * i + 1];
    }
    fac_transform(ac, dst, source, fac_length);
    memset(dst + fac_length, 0, fac_length * sizeof(*dst));

    for (int i = 0; i < 16; i++)
        lsp[i] = cosf(lsf[i] * ((float)M_PI / 6400.0f));
    lsp_to_lpc(lsp, lpc);
    weighted_lpc[0] = lpc[0];
    float weight = 0.92f;
    for (int i = 1; i <= 16; i++) {
        weighted_lpc[i] = weight * lpc[i];
        weight *= 0.92f;
    }
    for (int sample = 0; sample < 2 * fac_length; sample++) {
        float value = dst[sample];
        for (int tap = 1; tap <= 16; tap++)
            value -= weighted_lpc[tap] *
                     (sample >= tap ? dst[sample - tap]
                                    : memory[16 + sample - tap]);
        dst[sample] = value;
    }
    for (int i = 0; i < fac_length; i++) {
        const float window1 = fac_sine_sample(window, fac_length + i,
                                               fac_length);
        /* The past ACELP samples enter in reverse order, with the FAC
         * synthesis window largest at the transition. */
        const float fac_window0 =
            fac_sine_sample(window, fac_length - 1 - i, fac_length) * window1;
        const float fac_window1 = 1.0f - window1 * window1;
        dst[i] += previous[fac_length + 1 + i] * fac_window1 +
                  previous[fac_length - i] * fac_window0;
    }
}

static void synthesize_tcx(AACDecContext *ac, AACUsacElemData *ce,
                           SingleChannelElement *sce, int offset, int length,
                           int fac_length, int previous_mode,
                           const float old_lsf[16], const float new_lsf[16])
{
    float *spectrum = sce->coeffs + offset;
    float *expanded = sce->ltp_state;
    float *overlap = sce->saved;
    float deemphasis[32] = { 0.0f };
    float fac_deemphasis[32];
    float lsp[16], lpc[17];
    float energy = 0.01f;
    float gain;
    const float *fac_window = fac_sine_window(fac_length);

    tcx_noise_fill(spectrum, length, ce->ldp.tcx_noise_factor[offset / (2 * fac_length)],
                   &ce->noise.seed);
    tcx_low_frequency_deemphasis(spectrum, length, deemphasis);

    for (int i = 0; i < length; i++)
        energy += spectrum[i] * spectrum[i];
    gain = powf(10.0f, ce->ldp.tcx_global_gain[offset / (2 * fac_length)] *
                         (1.0f / 28.0f)) /
           (sqrtf(energy) / length * 2.0f);
    ce->ldp.fac_gain = gain * 0.5f *
                       sqrtf((float)fac_length / length);
    for (int i = 0; i < fac_length / 4; i++)
        ce->ldp.fac_fd_data[i] =
            deemphasis[i * length / (8 * fac_length)];
    tcx_noise_shape(spectrum, expanded, length, fac_length / 2,
                    old_lsf, new_lsf);

    tcx_transform(ac, spectrum, length, gain);
    tcx_imdct_reorder(expanded, spectrum, length, fac_length);

    for (int i = 0; i < 2 * fac_length; i++) {
        const float window = fac_sine_sample(fac_window, i, fac_length);
        expanded[i] *= window;
        if (previous_mode > 0) {
            if (i < fac_length) {
                /* The first half of the overlap belongs to the preceding
                 * block, which is still buffered by the synthesis delay. */
                const int relative = i - fac_length;
                const float past = lpd_past_synthesis(ce, sce, offset, relative);
                lpd_set_past_synthesis(ce, sce, offset, relative,
                                       past + expanded[i]);
            } else {
                const float reverse_window = fac_sine_sample(
                    fac_window, 2 * fac_length - i - 1, fac_length);
                expanded[i] += overlap[i + 1] * reverse_window;
            }
        }
    }

    /* Add the FAC correction after windowing the TCX contribution. The
     * correction already includes the windowed ACELP history and ZIR. */
    if (previous_mode == 0) {
        const int division = offset / (2 * fac_length);
        const AACUsacFacData *fac = &ce->ldp.fac[division];
        if (fac->length == fac_length) {
            float *fac_signal = expanded + length + 2 * fac_length;
            for (int i = 0; i < fac_length / 4; i++)
                fac_deemphasis[i] =
                    deemphasis[i * length / (8 * fac_length)];
            synthesize_fac(ac, fac_signal, spectrum, fac, fac_length,
                           gain * 0.5f * sqrtf((float)fac_length / length),
                           fac_deemphasis, old_lsf, overlap);
            for (int i = 0; i < 2 * fac_length; i++)
                expanded[fac_length + i] += fac_signal[i];
        }
    }

    memcpy(overlap, expanded + length - 1,
           (2 * fac_length + 1) * sizeof(*overlap));
    for (int i = 0; i < 2 * fac_length; i++) {
        const float window = fac_sine_sample(fac_window,
                                             2 * fac_length - i - 1, fac_length);
        expanded[length + i] *= window;
    }
    memcpy(sce->output + offset, expanded + fac_length,
           length * sizeof(*sce->output));

    for (int i = 0; i < 16; i++)
        lsp[i] = cosf(new_lsf[i] * ((float)M_PI / 6400.0f));
    lsp_to_lpc(lsp, lpc);
    memcpy(ce->ldp.acelp_lpc_prev[0], lpc, sizeof(lpc));
    memcpy(ce->ldp.acelp_lpc_prev[1], lpc, sizeof(lpc));
}

static void apply_lpd_synthesis_delay(AACUsacElemData *ce,
                                      SingleChannelElement *sce,
                                      int frame_length)
{
    const int max_delay = FF_ARRAY_ELEMS(ce->ldp.synthesis_history);
    const int delay = frame_length / 2 - 64;
    float *tail = sce->ltp_state;

    av_assert0(delay > 0 && delay <= max_delay);
    memcpy(tail, sce->output + frame_length - delay,
           delay * sizeof(*tail));
    memmove(sce->output + delay, sce->output,
            (frame_length - delay) * sizeof(*sce->output));
    memcpy(sce->output, ce->ldp.synthesis_history + max_delay - delay,
           delay * sizeof(*sce->output));
    memcpy(ce->ldp.synthesis_history + max_delay - delay, tail,
           delay * sizeof(*tail));
}

int ff_aac_ldp_parse_channel_stream(AACDecContext *ac, AACUSACConfig *usac,
                                    SingleChannelElement *sce,
                                    GetBitContext *gb, int indep_flag)
{
    AACUsacElemData *ce = &sce->ue;
    float *coeffs = sce->coeffs;
    uint8_t mod[4];
    int ret, first_lpd_flag, first_tcx_flag = 1;
    int last_lpd_mode = ce->ldp.last_lpd_mode;
    const int division_len = usac->core_frame_len / 4;

    ce->ldp.acelp_core_mode = get_bits(gb, 3);
    ce->ldp.lpd_mode = get_bits(gb, 5);

    if ((ret = map_lpd_mode(ce->ldp.lpd_mode, mod)) < 0)
        return ret;
    memcpy(ce->ldp.mode, mod, sizeof(mod));
    for (int k = 0; k < 4; k++)
        ce->ldp.fac[k].length = 0;

    ce->ldp.bpf_control_info = get_bits1(gb);
    ce->ldp.core_mode_last = get_bits1(gb);
    ce->ldp.fac_data_present = get_bits1(gb);

    first_lpd_flag = !ce->ldp.core_mode_last;
    if (first_lpd_flag)
        last_lpd_mode = -1;

    memset(coeffs, 0, usac->core_frame_len * sizeof(*coeffs));
    for (int k = 0; k < 4;) {
        if ((k == 0 && ce->ldp.core_mode_last && ce->ldp.fac_data_present) ||
            (k > 0 && ((last_lpd_mode == 0 && mod[k] > 0) ||
                       (last_lpd_mode > 0 && mod[k] == 0)))) {
            if ((ret = parse_fac(ce, gb, 0, division_len / 2, k)) < 0)
                return ret;
        }

        if (!mod[k]) {
            if ((ret = parse_acelp(ce, gb, k, ce->ldp.acelp_core_mode,
                                   usac->core_frame_len)) < 0)
                return ret;
            last_lpd_mode = 0;
            k++;
        } else {
            const int divisions = 1 << (mod[k] - 1);
            const int length = division_len * divisions;
            int arith_reset_flag = 0;

            if (get_bits_left(gb) < 10)
                return AVERROR_INVALIDDATA;
            ce->ldp.tcx_noise_factor[k] = get_bits(gb, 3);
            ce->ldp.tcx_global_gain[k] = get_bits(gb, 7);
            if (first_tcx_flag)
                arith_reset_flag = indep_flag ? 1 : get_bits1(gb);
            ret = ff_aac_usac_decode_spectrum(ac, coeffs + k*division_len,
                                              gb, &ce->ac,
                                              arith_reset_flag, length,
                                              length, 0);
            if (ret < 0)
                return ret;
            last_lpd_mode = mod[k];
            first_tcx_flag = 0;
            k += divisions;
        }
    }

    if ((ret = parse_lpc_data(ce, gb, mod, first_lpd_flag)) < 0)
        return ret;
    if ((ret = decode_lsf(ce, first_lpd_flag, mod)) < 0)
        return ret;
    if (first_lpd_flag && ce->ldp.fac_data_present) {
        uint16_t len_8 = usac->core_frame_len / 8;
        uint16_t len_16 = usac->core_frame_len / 16;
        uint16_t fac_len = get_bits1(gb) /* short_fac_flag */ ? len_16 : len_8;
        ret = ff_aac_parse_fac_data(ce, gb, 1, fac_len);
        if (ret < 0)
            return ret;
    }

    return 0;
}

/* Keep rendering transactional with respect to parsing.  FDK parses every
 * configured USAC element and applies its concealment decision before it
 * advances synthesis history.  In particular, an eSBR error after a valid
 * LPD payload must not commit ACELP/TCX overlap and synthesis state from the
 * rejected AU. */
void ff_aac_ldp_synthesize_channel_stream(AACDecContext *ac,
                                           AACUSACConfig *usac,
                                           SingleChannelElement *sce)
{
    AACUsacElemData *ce = &sce->ue;
    const int division_len = usac->core_frame_len / 4;
    int last_lpd_mode = !ce->ldp.core_mode_last ? -1
                                                : ce->ldp.last_lpd_mode;
    const float *previous_lsf = ce->ldp.lsf[0];
    for (int k = 0; k < 4;) {
        const int mode = ce->ldp.mode[k];
        const int endpoint = mode < 2 ? k + 1 : mode == 2 ? k + 2 : 4;
        const float *current_lsf = ce->ldp.lsf[endpoint];
        if (!mode) {
            const int preserve_fac_tail = k == 3 || ce->ldp.mode[k + 1] != 0;
            synthesize_acelp(ac, ce, sce, k, division_len, last_lpd_mode,
                             previous_lsf, current_lsf, preserve_fac_tail);
            last_lpd_mode = 0;
            k++;
        } else {
            const int divisions = 1 << (mode - 1);
            synthesize_tcx(ac, ce, sce, k * division_len,
                           divisions * division_len, division_len / 2,
                           last_lpd_mode, previous_lsf, current_lsf);
            last_lpd_mode = mode;
            k += divisions;
        }
        previous_lsf = current_lsf;
    }
    memcpy(ce->ldp.lsf_prev, ce->ldp.lsf[4], sizeof(ce->ldp.lsf_prev));
    apply_lpd_synthesis_delay(ce, sce, usac->core_frame_len);

    ce->ldp.last_lpd_mode = last_lpd_mode;
}
