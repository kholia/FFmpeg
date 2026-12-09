/*
 * External AMR-WB+ decoder wrapper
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

#include <string.h>
#include <amrwbplus_decoder.h>

#include "libavutil/channel_layout.h"
#include "libavutil/mathematics.h"

#include "codec_internal.h"
#include "decode.h"

/** Decoder wrapper state for one AVCodecContext. */
typedef struct LibAMRWBPlusContext {
    AMRWBPlusDecoder *decoder; /**< Reference decoder and its stream state. */
    int64_t next_pts;          /**< PTS of the next unit within this packet. */
} LibAMRWBPlusContext;

static av_cold int libamrwbplus_init(AVCodecContext *avctx)
{
    LibAMRWBPlusContext *s = avctx->priv_data;

    s->decoder = amrwbplus_decoder_create();
    if (!s->decoder)
        return AVERROR(ENOMEM);
    s->next_pts = AV_NOPTS_VALUE;
    avctx->sample_fmt = AV_SAMPLE_FMT_S16;
    return 0;
}

static void libamrwbplus_flush(AVCodecContext *avctx)
{
    LibAMRWBPlusContext *s = avctx->priv_data;

    amrwbplus_decoder_reset(s->decoder);
    s->next_pts = AV_NOPTS_VALUE;
}

static av_cold int libamrwbplus_close(AVCodecContext *avctx)
{
    LibAMRWBPlusContext *s = avctx->priv_data;

    amrwbplus_decoder_destroy(s->decoder);
    return 0;
}

/** Decode one storage unit and copy the library-owned PCM into an AVFrame. */
static int libamrwbplus_decode(AVCodecContext *avctx, AVFrame *frame,
                             int *got_frame, AVPacket *avpkt)
{
    LibAMRWBPlusContext *s = avctx->priv_data;
    AMRWBPlusFrame decoded = { 0 };
    int64_t pts = s->next_pts;
    int consumed, ret;

    s->next_pts = AV_NOPTS_VALUE;

    if (avpkt->size < 2)
        return AVERROR_INVALIDDATA;
    consumed = amrwbplus_decode_unit(s->decoder, avpkt->data,
                                    (size_t)avpkt->size, &decoded);
    switch (consumed) {
    case AMRWBPLUS_OUT_OF_MEMORY:
        return AVERROR(ENOMEM);
    case AMRWBPLUS_INVALID_DATA:
        av_log(avctx, AV_LOG_ERROR, "Invalid or unsupported AMR-WB+ storage unit\n");
        return AVERROR_INVALIDDATA;
    case AMRWBPLUS_DECODE_ERROR:
        return AVERROR_EXTERNAL;
    }
    if (consumed < 2 || consumed > avpkt->size || !decoded.pcm ||
        decoded.channels < 1 || decoded.channels > 2 ||
        decoded.sample_rate <= 0 || decoded.samples <= 0)
        return AVERROR_EXTERNAL;

    if (avctx->ch_layout.nb_channels != decoded.channels) {
        av_channel_layout_uninit(&avctx->ch_layout);
        av_channel_layout_default(&avctx->ch_layout, decoded.channels);
    }
    avctx->sample_rate = decoded.sample_rate;
    frame->nb_samples = decoded.samples;
    if ((ret = ff_get_buffer(avctx, frame, 0)) < 0)
        return ret;
    memcpy(frame->data[0], decoded.pcm,
           (size_t)decoded.samples * (size_t)decoded.channels * sizeof(*decoded.pcm));
    if (avctx->pkt_timebase.num > 0 && avctx->pkt_timebase.den > 0) {
        frame->duration = av_rescale_q(decoded.samples,
                                      (AVRational){ 1, decoded.sample_rate },
                                      avctx->pkt_timebase);
        if (frame->pts == AV_NOPTS_VALUE)
            frame->pts = pts;
        if (consumed < avpkt->size && frame->pts != AV_NOPTS_VALUE &&
            frame->duration >= 0 && frame->pts <= INT64_MAX - frame->duration)
            s->next_pts = frame->pts + frame->duration;
    }
    *got_frame = 1;
    return consumed;
}

const FFCodec ff_libamrwbplus_decoder = {
    .p.name         = "libamrwbplus",
    CODEC_LONG_NAME("AMR-WB+ (Extended Adaptive Multi-Rate Wideband)"),
    .p.type         = AVMEDIA_TYPE_AUDIO,
    .p.id           = AV_CODEC_ID_AMR_WB_PLUS,
    .p.capabilities = AV_CODEC_CAP_DR1 | AV_CODEC_CAP_CHANNEL_CONF,
    .priv_data_size = sizeof(LibAMRWBPlusContext),
    .init           = libamrwbplus_init,
    .flush          = libamrwbplus_flush,
    .close          = libamrwbplus_close,
    FF_CODEC_DECODE_CB(libamrwbplus_decode),
    .p.wrapper_name = "libamrwbplus",
};
