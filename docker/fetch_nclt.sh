#!/bin/bash
# Download the two NCLT sessions of the demo from the public S3 bucket (no sign-up):
#   docker/fetch_nclt.sh <data> [short|full, default short]
# velodyne_hits.bin is the first file of each velodyne archive and is in time order, so the first part of
# an archive is a shorter recording. short: more than the first 300 s of 2012-01-15 and 240 s of 2013-01-10
# (about 1.4 GB). full: the complete 2013-01-10 session and more than the first 1500 s of 2012-01-15, whose
# archive has 22 GB (about 5.5 GB). Safe to interrupt and run again; full continues after short.
set -euo pipefail
data=${1:?usage: fetch_nclt.sh <data> [short|full]}
case ${2:-short} in
  short) new_mb=${NEW_MB:-480} prior_mb=${PRIOR_MB:-600} ;;
  full) new_mb=1780 prior_mb=3400 ;;
  *) echo "usage: fetch_nclt.sh <data> [short|full]" >&2; exit 1 ;;
esac
base=https://s3.us-east-2.amazonaws.com/nclt.perl.engin.umich.edu
raw=$data/raw
mkdir -p "$raw"

fetch() {  # url, output file, first byte, last byte
  local have want=$(($4 - $3 + 1))
  for _ in $(seq 100); do
    have=$(stat -c %s "$2" 2>/dev/null || echo 0)
    [ "$have" -ge "$want" ] && return 0
    curl -sS --speed-limit 20000 --speed-time 60 -r "$(($3 + have))-$4" "$1" >> "$2" || sleep 5
  done
  echo "download of $1 failed" >&2
  return 1
}
export -f fetch

archive() {  # url, output directory, number of bytes: 100 MB pieces, four at a time
  local i
  mkdir -p "$2"
  for ((i = 0; i * 100000000 < $3; i++)); do
    printf '%s %s/%04d %d %d\n' "$1" "$2" "$i" $((i * 100000000)) $((i * 100000000 + 99999999 < $3 ? i * 100000000 + 99999999 : $3 - 1))
  done | xargs -P 4 -L 1 bash -c 'fetch "$@"' _
}

session() {  # date, bytes of the velodyne archive
  local d=$raw/$1 size
  mkdir -p "$d"
  size=$(curl -sSI "$base/ground_truth/groundtruth_$1.csv" | tr -d '\r' | awk 'tolower($1)=="content-length:"{print $2}')
  fetch "$base/ground_truth/groundtruth_$1.csv" "$d/groundtruth.csv" 0 "$((size - 1))"
  [ -s "$d/ms25.csv" ] || curl -sSfL "$base/sensor_data/$1_sen.tar.gz" \
      | tar xzf - -C "$raw" "$1/ms25.csv"
  archive "$base/velodyne_data/$1_vel.tar.gz" "$raw/$1_vel.parts" "$2"
  # the archive is cut on purpose, so tar ends with an error after extracting the first part
  cat "$raw/$1_vel.parts"/* | tar xzf - -C "$raw" 2>/dev/null || true
  ls -l "$d"
}

session 2013-01-10 "$((new_mb * 1000000))"
session 2012-01-15 "$((prior_mb * 1000000))"
