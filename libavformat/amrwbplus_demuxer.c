/*
 * Raw AMR-WB+ transport interface demuxer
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

#include "libavutil/intreadwrite.h"
#include "libavutil/internal.h"
#include "avformat.h"
#include "avio_internal.h"
#include "demux.h"
#include "internal.h"

#define AMRWBPLUS_CLOCK 72000
#define MAX_PAYLOAD_SIZE 80

typedef struct AMRWBPlusDemuxContext {
    int invalid;
} AMRWBPlusDemuxContext;

/** TS 26.290 tables 21 and 25, payload octets per transport frame. */
static const uint8_t payload_sizes[] = {
    17, 23, 32, 36, 40, 46, 50, 58, 60, 5, 34, 45, 60, 60, 0, 0,
    26, 30, 34, 38, 42, 48, 52, 60,
    31, 32, 35, 36, 38, 40, 41, 43, 45, 46, 48, 50,
    51, 53, 56, 58, 60, 64, 65, 67, 72, 74, 75, MAX_PAYLOAD_SIZE,
};

/**
 * Table 24, internal sampling frequency as a multiple of 25.6 kHz / 96.
 * Index zero also represents a 20 ms transport frame.
 */
static const uint8_t isf_scale[] = {
    96, 48, 54, 60, 64, 72, 80, 90, 96, 108, 120, 128, 135, 144,
};

static int unit_frames(unsigned type)
{
    return (type >= 10 && type <= 13) || type >= 16 ? 4 : 1;
}

/** Validate the start of a storage unit and return its transport payload size. */
static int payload_size(unsigned header)
{
    unsigned type = header >> 8;
    unsigned isf = header & 0x1f;

    /* A superframe starts at TFI zero. Single AMR-WB frames can carry
     * any TFI, as emitted by the reference encoder. */
    if (type >= FF_ARRAY_ELEMS(payload_sizes) || (header & 0x20) ||
        (unit_frames(type) == 4 && (header & 0xc0)) ||
        isf >= FF_ARRAY_ELEMS(isf_scale) ||
        (type < 16 ? isf : !isf))
        return AVERROR_INVALIDDATA;
    return payload_sizes[type];
}

/** Recognize raw streams by checking consecutive complete transport superframes. */
static int read_probe(const AVProbeData *p)
{
    int offset = 0, superframes = 0;

    while (p->buf_size - offset >= 2) {
        const uint8_t *data = p->buf + offset;
        unsigned header = AV_RB16(data);
        int payload = payload_size(header);
        int frames = unit_frames(header >> 8);
        int stride = payload + 2;

        if (payload < 0)
            return 0;
        if (p->buf_size - offset < frames * stride)
            break;
        for (int i = 1; i < frames; i++)
            if (AV_RB16(data + i * stride) != (header | ((unsigned)i << 6)))
                return 0;

        offset += frames * stride;
        if (frames == 4 && ++superframes == 3)
            return AVPROBE_SCORE_EXTENSION + 1;
    }

    /* A short input must contain an extension superframe to distinguish it
     * from other formats. The stream has no magic bytes. */
    if (superframes && offset == p->buf_size)
        return AVPROBE_SCORE_RETRY + 1;
    return 0;
}

static int read_header(AVFormatContext *s)
{
    AVStream *st = avformat_new_stream(s, NULL);

    if (!st)
        return AVERROR(ENOMEM);
    st->codecpar->codec_type = AVMEDIA_TYPE_AUDIO;
    st->codecpar->codec_id = AV_CODEC_ID_AMR_WB_PLUS;
    /* The transport has no playback-rate field. Use the reference decoder default. */
    st->codecpar->sample_rate = 48000;
    avpriv_set_pts_info(st, 64, 1, AMRWBPLUS_CLOCK);
    return 0;
}

/* At ISF zero, a DTX frame and an erased fixed-rate superframe slot
 * have the same header. Check whether a continuation follows. */
static int check_empty_frame(AVIOContext *pb, unsigned header)
{
    int64_t pos = avio_tell(pb);
    uint8_t next[2];
    int ret = ffio_ensure_seekback(pb, 6);

    if (ret < 0)
        return ret;
    for (int i = ((header >> 6) & 3) + 1; i < 4; i++) {
        ret = avio_read(pb, next, sizeof(next));
        if (ret < 0 && ret != AVERROR_EOF)
            return ret;
        if (ret != sizeof(next))
            break;
        if ((next[1] >> 6) != i)
            break;
        if (next[0] >= 10 && next[0] <= 47 && unit_frames(next[0]) == 4)
            return AVERROR_INVALIDDATA;
        if (next[0] != 14 && next[0] != 15)
            break;
    }
    return avio_seek(pb, pos, SEEK_SET) < 0 ? AVERROR(EIO) : 0;
}

/** Repackage transport frames as one TS 26.290 storage unit. */
static int read_packet(AVFormatContext *s, AVPacket *pkt)
{
    AMRWBPlusDemuxContext *ctx = s->priv_data;
    uint8_t data[2 + 4 * MAX_PAYLOAD_SIZE];
    uint8_t transport_header[2];
    int64_t pos = avio_tell(s->pb);
    int ret, payload, frames, size;
    unsigned header;

    if (ctx->invalid)
        return AVERROR_EOF;

    ret = avio_read(s->pb, data, 2);
    if (ret < 0)
        return ret;
    if (ret != 2)
        goto invalid;

    header = AV_RB16(data);
    payload = payload_size(header);
    if (payload < 0)
        goto invalid;
    frames = unit_frames(header >> 8);
    size = 2 + frames * payload;
    data[1] &= 0x1f;

    /* Convert transport frames into a TS 26.290 storage unit, the same
     * packet representation used by the 3GP demuxer. */
    if (!payload) {
        ret = check_empty_frame(s->pb, header);
        if (ret < 0)
            goto invalid;
    } else {
        for (int i = 0; i < frames; i++) {
            if (i) {
                ret = ffio_read_size(s->pb, transport_header, sizeof(transport_header));
                if (ret < 0 ||
                    AV_RB16(transport_header) != (header | ((unsigned)i << 6)))
                    goto invalid;
            }
            ret = ffio_read_size(s->pb, data + 2 + i * payload, payload);
            if (ret < 0)
                goto invalid;
        }
    }

    ret = av_new_packet(pkt, size);
    if (ret < 0)
        return ret;
    memcpy(pkt->data, data, (size_t)size);
    pkt->stream_index = 0;
    pkt->pos = pos;
    pkt->flags |= AV_PKT_FLAG_KEY;
    /* A 20 ms transport frame at the nominal ISF takes 1440 ticks. */
    pkt->duration = frames * (AMRWBPLUS_CLOCK / 50 * 96) /
                    isf_scale[header & 0x1f];
    return 0;

invalid:
    /* Without a sync marker, the next byte may be part of a payload. */
    ctx->invalid = 1;
    av_log(s, AV_LOG_ERROR, "Invalid or incomplete AMR-WB+ transport unit\n");
    return ret < 0 ? ret : AVERROR_INVALIDDATA;
}

const FFInputFormat ff_amrwbplus_demuxer = {
    .p.name         = "amrwbplus",
    .p.long_name    = NULL_IF_CONFIG_SMALL("raw AMR-WB+"),
    .p.flags        = AVFMT_NOGENSEARCH | AVFMT_NO_BYTE_SEEK,
    .priv_data_size = sizeof(AMRWBPlusDemuxContext),
    .read_probe     = read_probe,
    .read_header    = read_header,
    .read_packet    = read_packet,
};
