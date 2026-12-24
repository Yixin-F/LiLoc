# LiLoc (ICRA 2025) -- headless ROS 1 Noetic image, CPU only.
#
# Build:
#   docker build --progress=plain -t liloc:demo .
#
# Data (NCLT, public S3 bucket, no sign-up; writes <data>/nclt_120115.bag, session 2012-01-15 for the prior
# map, and <data>/nclt_130110.bag, the new session 2013-01-10):
#   docker/fetch_nclt.sh <data>        # the first minutes of both: 1.4 GB, needs 8 GB on a fast disk
#   docker/fetch_nclt.sh <data> full   # for FULL=1: 5.5 GB, needs 40 GB
#   docker run --rm --user "$(id -u):$(id -g)" -v <data>:/data liloc:demo /opt/demo/convert_all.sh
#
# Demo ("lio" mode builds the prior map from nclt_120115, then "relo" mode localises nclt_130110 in it and
# the trajectory is compared with the NCLT ground truth). Prints every criterion; the exit code covers the
# scans processed and the ATE of the first 240 s, with STRICT=1 also the ATE of the complete session:
#   docker run --rm -v <data>:/data:ro liloc:demo              # about 15 minutes, 3 CPU cores
#   docker run --rm -e FULL=1 -v <data>:/data:ro liloc:demo    # about 75 minutes
# To keep the outputs: --user "$(id -u):$(id -g)" -v <out>:/out (an existing prior map there is reused).
# Environment: FULL=1 (1000 s of nclt_120115, the complete nclt_130110, 2 runs), STRICT=1,
#   PRIOR_SECONDS (part of nclt_120115 for the prior map; with 1500 lio mode lost track), RELO_SECONDS, RUNS,
#   RATE_LIO and RATE_RELO (highest playback rates, default 1.0; the player waits for each processed scan),
#   LIO_ON_NEW=1 (also run nclt_130110 in "lio" mode, as a baseline without the prior map),
#   POINT_TIMES=false (as in config/nclt.yaml: point times estimated from the azimuth instead of measured),
#   CORES (threads, default 3), MAX_ATE (m, default 1.54 = 1.25 x the 1.232 m of Table III).
FROM ros:noetic-perception-focal

ARG JOBS=2
ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]

# The ROS apt source of the base image (snapshots.ros.org) answers 403: use packages.ros.org.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL --retry 5 https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git libeigen3-dev libpcl-dev libopencv-dev libboost-all-dev \
        ros-noetic-pcl-ros ros-noetic-tf ros-noetic-cv-bridge ros-noetic-visualization-msgs python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# GTSAM 4.2a9 (the README names 4.2(a)), with the system Eigen and without -march=native.
RUN git clone --depth 1 --branch 4.2a9 https://github.com/borglab/gtsam.git /tmp/gtsam \
    && cmake -S /tmp/gtsam -B /tmp/gtsam/build -DCMAKE_BUILD_TYPE=Release \
        -DGTSAM_USE_SYSTEM_EIGEN=ON -DGTSAM_BUILD_WITH_MARCH_NATIVE=OFF -DGTSAM_WITH_TBB=OFF \
        -DGTSAM_BUILD_TESTS=OFF -DGTSAM_BUILD_EXAMPLES_ALWAYS=OFF -DGTSAM_BUILD_UNSTABLE=ON \
        -DGTSAM_BUILD_PYTHON=OFF \
    && cmake --build /tmp/gtsam/build -j"${JOBS}" && cmake --install /tmp/gtsam/build \
    && rm -rf /tmp/gtsam && ldconfig

# Livox-SDK and livox_ros_driver (README 1.2; only the CustomMsg message is used here).
RUN git clone --depth 1 --branch v2.3.0 https://github.com/Livox-SDK/Livox-SDK.git /tmp/sdk \
    && cmake -S /tmp/sdk -B /tmp/sdk/build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build /tmp/sdk/build -j"${JOBS}" && cmake --install /tmp/sdk/build && rm -rf /tmp/sdk \
    && mkdir -p /ws/src && cd /ws/src \
    && git clone --depth 1 --branch v2.6.0 https://github.com/Livox-SDK/livox_ros_driver.git \
    && git clone https://github.com/koide3/ndt_omp.git \
    && git -C ndt_omp checkout -q 5495fd9214945afcb4b35d5a1da385e405c52bf9

COPY CMakeLists.txt package.xml /ws/src/liloc/
COPY config /ws/src/liloc/config
COPY include /ws/src/liloc/include
COPY launch /ws/src/liloc/launch
COPY lib /ws/src/liloc/lib
COPY msg /ws/src/liloc/msg
COPY src /ws/src/liloc/src
COPY srv /ws/src/liloc/srv
RUN source /opt/ros/noetic/setup.bash && cd /ws \
    && catkin_make -j"${JOBS}" -DCMAKE_BUILD_TYPE=Release

COPY docker /opt/demo
RUN chmod -R a+rX /opt/demo && chmod a+x /opt/demo/*.sh /opt/demo/*.py \
    && useradd -m -u 1000 liloc && mkdir -p /out /data && chown liloc:liloc /out
ENV OUT_DIR=/out ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
USER liloc
CMD ["/opt/demo/run_demo.sh"]
