/*
 * MCU build-profile feature selection
 *
 * This file is part of FFmpeg.
 *
 * FFmpeg is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 */

#ifndef AVUTIL_MCU_PROFILE_H
#define AVUTIL_MCU_PROFILE_H

/* These describe codec constraints, not a board or instruction set. */
#if defined(FFMPEG_STM32H743_DRM_MONO) && !defined(FFMPEG_MCU_DRM_MONO)
#define FFMPEG_MCU_DRM_MONO 1
#endif

#if defined(FFMPEG_STM32H743) && !defined(FFMPEG_MCU_SMALL_TX)
#define FFMPEG_MCU_SMALL_TX 1
#endif

/* Compatibility for the existing codec guards.  New build configurations
 * should define only FFMPEG_MCU_DRM_MONO; this alias can disappear after the
 * remaining guards have been renamed mechanically. */
#if defined(FFMPEG_MCU_DRM_MONO) && !defined(FFMPEG_STM32H743_DRM_MONO)
#define FFMPEG_STM32H743_DRM_MONO 1
#endif

#if defined(FFMPEG_MCU_STREAMING_QMF) && !defined(FFMPEG_MCU_DRM_MONO)
#error "Streaming SBR synthesis requires the mono DRM profile"
#endif

/* Firmware that copies .load.* to executable SRAM can pin hot scalar code. */
#if defined(FFMPEG_MCU_ITCM_CODEC)
#define FFMPEG_MCU_ITCM __attribute__((section(".load.ffmpeg")))
#else
#define FFMPEG_MCU_ITCM
#endif

#endif /* AVUTIL_MCU_PROFILE_H */
