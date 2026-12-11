#!/bin/sh
# Run in the driver device namespace, or pass a namespace launcher ending in --.
set -eu
if [ "$#" -gt 0 ]; then
    # Open the script before the launcher changes UID or the mount namespace.
    exec "$@" sh -s < "$0"
fi
stream_dir=$(mktemp -d)
trap 'rm -rf -- "$stream_dir"' EXIT
stream="$stream_dir/encoded.h264"

timeout -k 5 45 ffmpeg -nostdin -v error -f lavfi \
    -i testsrc2=size=128x128:rate=30 -frames:v 5 -c:v h264_nvenc -f h264 "$stream"
format=$(ffprobe -v error -select_streams v:0 -count_frames \
    -show_entries stream=codec_name,width,height,nb_read_frames -of csv=p=0 "$stream")
if [ "$format" != h264,128,128,5 ]; then
    echo "Unexpected encoded stream: $format" >&2
    exit 1
fi
ffmpeg -nostdin -v error -xerror -c:v h264 -i "$stream" -f framemd5 "$stream.md5"
awk '!/^#/ && NF { frames++ } END { exit (frames != 5) }' "$stream.md5"
