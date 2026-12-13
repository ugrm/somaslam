# SoMaSLAM (RA-L 2025) - 2D graph SLAM for sparse range sensing with soft Manhattan constraints.
# ROS Noetic (Ubuntu 20.04) + Cartographer 2.0.0 + libg2o (ROS release, no implicit ownership).
#
# Build:
#   docker build -t osrr/ugrm__somaslam:demo .
#
# Run the headless demo (about 2 min, CPU only). Default: MIT Killian Court log subsampled to
# 11 beams per scan (datasets/mit-killian/slam.yaml), run once with the soft Manhattan
# landmark-landmark constraints and once without them, both evaluated with the Freiburg
# metric evaluator against the ground-truth relations; prints "[demo] RESULT: PASS|FAIL":
#   docker run --rm -e ROS_DOMAIN_ID=30 osrr/ugrm__somaslam:demo
#
# Other datasets bundled in the image (with ground-truth relations): aces, intel-lab.
# POSTFIX selects datasets/<DATASET>/slam<POSTFIX>.yaml (-4 = 4 beams, -11 = 11 beams;
# mit-killian 11 beams is slam.yaml, i.e. POSTFIX=""). BASELINE=0 skips the run without
# landmark-landmark constraints.
#   docker run --rm -e DATASET=aces -e POSTFIX=-4 osrr/ugrm__somaslam:demo
#   docker run --rm -e DATASET=intel-lab -e POSTFIX=-11 osrr/ugrm__somaslam:demo
# Keep the trajectories / timing files by mounting a directory:
#   docker run --rm -v "$PWD/out:/out" -e SOMASLAM_OUTPUT_DIR=/out osrr/ugrm__somaslam:demo
#
# Note: libg2o and sparse_gslam are compiled with -march=native (required upstream to avoid
# Eigen alignment segfaults), so build the image on the machine that will run it.

FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake ninja-build git wget ca-certificates stow \
        libboost-all-dev libcairo2-dev libcurl4-openssl-dev libeigen3-dev \
        libgflags-dev libgoogle-glog-dev liblua5.2-dev libsuitesparse-dev \
        libceres-dev libprotobuf-dev protobuf-compiler libgmock-dev google-mock \
        libopencv-dev python3-dev python3-numpy \
        ros-noetic-pcl-ros ros-noetic-tf ros-noetic-tf2-ros \
        ros-noetic-visualization-msgs ros-noetic-nav-msgs \
    && rm -rf /var/lib/apt/lists/*

# Abseil at the commit pinned by Cartographer 2.0.0 (scripts/install_abseil.sh)
RUN git clone https://github.com/abseil/abseil-cpp.git /tmp/abseil \
    && git -C /tmp/abseil checkout d902eb869bcfacc1bad14933ed9af4bed006d481 \
    && cmake -S /tmp/abseil -B /tmp/abseil/build -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DCMAKE_INSTALL_PREFIX=/usr/local/stow/absl \
    && cmake --build /tmp/abseil/build && cmake --install /tmp/abseil/build \
    && cd /usr/local/stow && stow absl && rm -rf /tmp/abseil

# Google Cartographer 2.0.0 (library only)
RUN git clone -b 2.0.0 --depth 1 https://github.com/cartographer-project/cartographer.git /tmp/cartographer \
    && cmake -S /tmp/cartographer -B /tmp/cartographer/build -G Ninja \
        -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
    && cmake --build /tmp/cartographer/build && cmake --install /tmp/cartographer/build \
    && rm -rf /tmp/cartographer

# libg2o from the ROS release repository, configured as the README requires:
# G2O_DELETE_IMPLICITLY_OWNED_OBJECTS 0 and BUILD_WITH_MARCH_NATIVE ON
RUN git clone -b release/noetic/libg2o https://github.com/ros-gbp/libg2o-release.git /tmp/libg2o \
    && git -C /tmp/libg2o checkout f0970d36406eac761fdb7dc6b6793085ac8c62ad \
    && cmake -S /tmp/libg2o -B /tmp/libg2o/build -G Ninja -DCMAKE_BUILD_TYPE=Release \
        -DG2O_NO_IMPLICIT_OWNERSHIP_OF_OBJECTS=ON -DBUILD_WITH_MARCH_NATIVE=ON \
        -DG2O_BUILD_APPS=OFF -DG2O_BUILD_EXAMPLES=OFF -DG2O_USE_OPENGL=OFF \
        -DCMAKE_INSTALL_PREFIX=/usr/local \
    && cmake --build /tmp/libg2o/build && cmake --install /tmp/libg2o/build \
    && grep -q "G2O_DELETE_IMPLICITLY_OWNED_OBJECTS 0" /usr/local/include/g2o/config.h \
    && ldconfig && rm -rf /tmp/libg2o

# SLAM metric evaluator used by datasets/eval.sh
RUN git clone https://github.com/shiftlab-nanodrone/slam-metric-evaluator.git /opt/metricEvaluator \
    && git -C /opt/metricEvaluator checkout c800245cc684eb51a891a07924ad9e64f6570816 \
    && make -C /opt/metricEvaluator -j"$(nproc)"

# Public Freiburg datasets with ground-truth relations (same URLs as datasets/download.sh)
RUN set -e; base=http://ais.informatik.uni-freiburg.de/slamevaluation/datasets; \
    for pair in intel-lab:intel aces:aces mit-killian:mit-killian; do \
        d="${pair%%:*}"; f="${pair##*:}"; mkdir -p "/opt/somaslam_data/$d"; \
        wget -q -O "/opt/somaslam_data/$d/$d.log" "$base/$f.clf"; \
        wget -q -O "/opt/somaslam_data/$d/$d.relations" "$base/$f.relations"; \
    done; ls -l /opt/somaslam_data/*

COPY . /opt/somaslam_ws
WORKDIR /opt/somaslam_ws
RUN /bin/bash -c "source /opt/ros/noetic/setup.bash \
    && catkin_make -DCMAKE_BUILD_TYPE=Release -j$(nproc)"

# drone.cpp appends chi-squared logs to the hard-coded directory
# /root/sparse-gslam/src/sparse_gslam/datasets and returns early from the landmark-graph update
# when it cannot open that file; run_demo.sh points it (symlink) at each run's output directory.
RUN useradd -m -s /bin/bash slam && chmod +x /opt/somaslam_ws/docker/run_demo.sh \
    && chmod 711 /root && mkdir -p /root/sparse-gslam/src/sparse_gslam \
    && chown slam:slam /root/sparse-gslam/src/sparse_gslam
USER slam
ENV DATASET=mit-killian POSTFIX=""
CMD ["/opt/somaslam_ws/docker/run_demo.sh"]
