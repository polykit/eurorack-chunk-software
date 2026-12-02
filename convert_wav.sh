#!/bin/sh
# CHUNK - 4-voice WAV player for Eurorack
# https://polykit.rocks/chunk
# License: CC BY-NC-SA 4.0, see LICENSE.txt
#
# Convert an audio file to a CHUNK sample: 16-bit PCM, mono, 44.1 kHz WAV
# usage: convert_wav.sh input_file output_file.wav
if [ $# -ne 2 ]; then
    echo "usage: $0 input_file output_file.wav" >&2
    exit 1
fi
# -map_metadata -1 -fflags +bitexact: plain 44-byte WAV header without extra chunks
ffmpeg -i "$1" -ac 1 -ar 44100 -c:a pcm_s16le -map_metadata -1 -fflags +bitexact "$2"
