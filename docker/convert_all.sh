#!/bin/bash
# Convert the raw NCLT files of fetch_nclt.sh in /data/raw into the two bags of the demo.
set -eo pipefail
source /opt/ros/noetic/setup.bash
here=$(dirname "$(readlink -f "$0")")
data=${DATA_DIR:-/data}
python3 "$here/nclt_to_bag.py" "$data/raw/2013-01-10" "$data/nclt_130110.bag"
python3 "$here/nclt_to_bag.py" "$data/raw/2012-01-15" "$data/nclt_120115.bag" "${PRIOR_SECONDS:-1500}"
cp "$data/raw/2013-01-10/groundtruth.csv" "$data/nclt_130110_gt.csv"
cp "$data/raw/2012-01-15/groundtruth.csv" "$data/nclt_120115_gt.csv"
