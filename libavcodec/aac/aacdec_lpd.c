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

#include "aacdec_lpd.h"
#include "aacdec_lpd_tables.h"
#include "aacdec_usac.h"
#include "libavcodec/unary.h"
#include <string.h>

static void avq_decode(int qn, uint32_t index, const int32_t kv[8],
                       int32_t out[8]);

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

int ff_aac_ldp_parse_channel_stream(AACDecContext *ac, AACUSACConfig *usac,
                                    AACUsacElemData *ce, GetBitContext *gb)
{
    int first_ldp_flag;

    ce->ldp.acelp_core_mode = get_bits(gb, 3);
    ce->ldp.lpd_mode = get_bits(gb, 5);

    ce->ldp.bpf_control_info = get_bits1(gb);
    ce->ldp.core_mode_last = get_bits1(gb);
    ce->ldp.fac_data_present = get_bits1(gb);

    first_ldp_flag = !ce->ldp.core_mode_last;
    if (first_ldp_flag)
        ce->ldp.last_lpd_mode = -1; /* last_ldp_mode is a **STATEFUL** value */

    if (!ce->ldp.core_mode_last && ce->ldp.fac_data_present) {
        uint16_t len_8 = usac->core_frame_len / 8;
        uint16_t len_16 = usac->core_frame_len / 16;
        uint16_t fac_len = get_bits1(gb) /* short_fac_flag */ ? len_8 : len_16;
        int ret = ff_aac_parse_fac_data(ce, gb, 1, fac_len);
        if (ret < 0)
            return ret;
    }

    return 0;
}
