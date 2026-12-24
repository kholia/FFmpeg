/*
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

#include "libavcodec/put_bits.h"
#include "libavcodec/aac/aacdec_usac.c"

#define CHECK(c) do { if (!(c)) { \
    fprintf(stderr, "line %d: %s\n", __LINE__, #c); return 1; \
} } while (0)

static int make_config(uint8_t *data, int asc)
{
    PutBitContext pb;
    init_put_bits(&pb, data, 64);
    if (asc) {
        put_bits(&pb, 5, 31);
        put_bits(&pb, 6, AOT_USAC - 32);
        put_bits(&pb, 4, 3);
        put_bits(&pb, 4, 1);
    }
    put_bits(&pb, 5, 3); /* 48 kHz */
    put_bits(&pb, 3, 1); /* 1024 samples, no SBR */
    put_bits(&pb, 5, 1); /* mono */
    put_bits(&pb, 4, 0); /* one element */
    put_bits(&pb, 2, ID_USAC_SCE);
    put_bits(&pb, 2, 0); /* no time warping or noise filling */
    put_bits(&pb, 1, 0); /* no extensions */
    flush_put_bits(&pb);
    return put_bytes_output(&pb);
}

static int make_preroll(uint8_t *data, const uint8_t *config, int config_len,
                        int frames, int au_len, int bytes)
{
    PutBitContext pb;
    init_put_bits(&pb, data, 2048);
    put_bits(&pb, 4, config_len);
    for (int i = 0; i < config_len; i++)
        put_bits(&pb, 8, config[i]);
    put_bits(&pb, 2, 0); /* crossfade, reserved */
    put_bits(&pb, 2, frames);
    if (frames) {
        put_bits(&pb, 16, au_len);
        for (int i = 0; i < bytes; i++)
            put_bits(&pb, 8, 0);
    }
    flush_put_bits(&pb);
    return put_bytes_output(&pb);
}

static int parse(AACDecContext *ac, const uint8_t *data, int len)
{
    GetBitContext gb;
    int ret;
    init_get_bits8(&gb, data, len);
    ret = parse_audio_preroll(ac, &gb);
    if (ret >= 0 && get_bits_count(&gb) != 8 * len)
        return AVERROR_BUG;
    return ret;
}

static int extension(AACDecContext *ac, AACUsacElemConfig *e,
                      const uint8_t *payload, int len, int start, int end)
{
    uint8_t data[2048 + AV_INPUT_BUFFER_PADDING_SIZE] = { 0 };
    PutBitContext pb;
    GetBitContext gb;
    int bits, ret;
    init_put_bits(&pb, data, 2048);
    put_bits(&pb, 1, 1); /* present */
    put_bits(&pb, 1, 0); /* explicit length */
    put_bits(&pb, 8, len);
    if (e->ext.payload_frag) {
        put_bits(&pb, 1, start);
        put_bits(&pb, 1, end);
    }
    for (int i = 0; i < len; i++)
        put_bits(&pb, 8, payload[i]);
    bits = put_bits_count(&pb);
    flush_put_bits(&pb);
    init_get_bits(&gb, data, bits);
    ret = parse_ext_ele(ac, e, &gb);
    if (ret >= 0 && get_bits_count(&gb) != bits)
        return AVERROR_BUG;
    return ret;
}

int main(void)
{
    const AVCodec *codec = avcodec_find_decoder(AV_CODEC_ID_AAC);
    AVCodecContext *avctx = avcodec_alloc_context3(codec);
    uint8_t config[64 + AV_INPUT_BUFFER_PADDING_SIZE] = { 0 };
    uint8_t data[2048 + AV_INPUT_BUFFER_PADDING_SIZE] = { 0 };
    AACUsacElemConfig ext = { 0 };
    AACUsacElemConfig *stored_ext;
    AVFrame *frame;
    AACDecContext *ac;
    ChannelElement *che;
    GetBitContext gb;
    int len, config_len, ret;

    CHECK(avctx);
    avctx->extradata = av_mallocz(64 + AV_INPUT_BUFFER_PADDING_SIZE);
    CHECK(avctx->extradata);
    avctx->extradata_size = make_config(avctx->extradata, 1);
    CHECK(avcodec_open2(avctx, codec, NULL) >= 0);
    ac = avctx->priv_data;
    frame = ac->frame = av_frame_alloc();
    CHECK(frame);
    che = ff_aac_get_che(ac, TYPE_SCE, 0);
    CHECK(che && che->ch[0].ue.noise.seed == 0x3039);
    config_len = make_config(config, 0);

    /* First configuration is applied; an identical repeat keeps history. */
    len = make_preroll(data, config, config_len, 0, 0, 0);
    CHECK(parse(ac, data, len) == 0);
    CHECK(ac->audio_preroll_config_valid);
    che->ch[0].ue.noise.seed = 123;
    CHECK(parse(ac, data, len) == 0);
    CHECK(che->ch[0].ue.noise.seed == 123);
    len = make_preroll(data, config, config_len, 1, 600, 600);
    CHECK(parse(ac, data, len) == 0);
    CHECK(che->ch[0].ue.noise.seed == 123);

    /* Absent configuration keeps the current setup, including after flush. */
    len = make_preroll(data, NULL, 0, 1, 1, 1);
    CHECK(parse(ac, data, len) == 0);
    avcodec_flush_buffers(avctx);
    CHECK(!ac->audio_preroll_config_valid);
    CHECK(parse(ac, data, len) == 0);

    /* Reject truncated configuration, access unit and length fields. */
    data[0] = 0xe0;
    CHECK(parse(ac, data, 1) == AVERROR_INVALIDDATA);
    len = make_preroll(data, NULL, 0, 1, 5, 1);
    CHECK(parse(ac, data, len) == AVERROR_INVALIDDATA);
    CHECK(parse(ac, data, 1) == AVERROR_INVALIDDATA);
    CHECK(parse(ac, data, 0) == AVERROR_INVALIDDATA);
    len = make_preroll(data, NULL, 0, 1, 0, 0);
    CHECK(parse(ac, data, len) == AVERROR_INVALIDDATA);

    /* Preserve the AudioPreRoll extension type. */
    data[0] = ID_EXT_ELE_AUDIOPREROLL << 4;
    data[1] = 0;
    init_get_bits(&gb, data, 10);
    CHECK(decode_usac_extension(ac, &ext, &gb) == 0);
    CHECK(ext.ext.type == ID_EXT_ELE_AUDIOPREROLL);

    len = make_preroll(data, config, config_len, 0, 0, 0);
    CHECK(extension(ac, &ext, data, len, 1, 1) == 0);
    ext.ext.payload_frag = 1;
    CHECK(extension(ac, &ext, data, 2, 1, 0) == 0);
    CHECK(extension(ac, &ext, data + 2, len - 2, 0, 1) == 0);
    CHECK(!ext.ext.pl_buf && !ext.ext.pl_data_offset);
    CHECK(extension(ac, &ext, data, 1, 0, 1) == AVERROR_INVALIDDATA);

    /* Reconfiguration must not release a fragmented payload being read. */
    avcodec_flush_buffers(avctx);
    stored_ext = &ac->oc[1].usac.elems[1];
    stored_ext->type = ID_USAC_EXT;
    stored_ext->ext.type = ID_EXT_ELE_AUDIOPREROLL;
    stored_ext->ext.payload_frag = 1;
    ac->oc[1].usac.nb_elems = 2;
    CHECK(extension(ac, stored_ext, data, 2, 1, 0) == 0);
    CHECK(extension(ac, stored_ext, data + 2, len - 2, 0, 1) == 0);

    /* Force the heap-buffer path, then propagate the invalid embedded AU. */
    avcodec_flush_buffers(avctx);
    len = make_preroll(data, config, config_len, 1, 600, 600);
    ret = parse(ac, data, len);
    CHECK(ret < 0);
    CHECK(!ac->audio_preroll_config_valid);
    av_frame_free(&frame);
    ac->frame = NULL;
    avcodec_free_context(&avctx);
    return 0;
}
