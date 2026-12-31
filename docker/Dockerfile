# Headless replication image for opt_sfc (RA-L 2025). The upstream Dockerfile is left as it is.
#   docker build -f docker/Dockerfile -t opt-sfc-demo .
#   docker run --rm --init opt-sfc-demo
FROM ros:noetic-ros-base-focal

RUN apt-get update && apt-get install -y --no-install-recommends \
    git python3-pip libompl-dev libhdf5-dev libsdl1.2-dev libsdl-image1.2-dev \
    ros-noetic-pcl-ros ros-noetic-pcl-conversions ros-noetic-visualization-msgs ros-noetic-nav-msgs \
    && rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir numpy==1.24.4 scipy==1.10.1 h5py==3.10.0 Pillow==10.4.0

# upstream clones these without a commit; pinned to the state of August 2025, when opt_sfc was last changed
WORKDIR /ws/src
RUN git clone -q https://github.com/KumarRobotics/kr_param_map.git \
    && git -C kr_param_map checkout -q f9750d4 \
    && git clone -q https://github.com/yuwei-wu/GCOPTER.git \
    && git -C GCOPTER checkout -q 9b72b7d \
    && touch GCOPTER/map_gen/CATKIN_IGNORE kr_param_map/vicon_env/CATKIN_IGNORE \
    && git clone -q https://github.com/sikang/DecompUtil.git /opt/DecompUtil \
    && git -C /opt/DecompUtil checkout -q b0836c7

COPY . /ws/src/kr_opt_sfc
# single.cpp:162 uses a member that is never declared, which stops the whole build
RUN cd /ws/src/kr_opt_sfc && patch -p1 < docker/star_filter_corridor_member.patch
RUN . /opt/ros/noetic/setup.sh && cd /ws && catkin_make -j2 -DCMAKE_BUILD_TYPE=Release
WORKDIR /ws/src/kr_opt_sfc
RUN set -e; \
    cp -r /ws/src/kr_opt_sfc/docker /opt/bench && cp /opt/bench/bench.cmake /opt/bench/CMakeLists.txt \
    && mkdir -p /opt/bench/fixed/sfc && cp opt_sfc/include/sfc/sfc_utils_opt.hpp /opt/bench/fixed/sfc/ \
    && patch /opt/bench/fixed/sfc/sfc_utils_opt.hpp docker/cover_switches.patch \
    && . /opt/ros/noetic/setup.sh \
    && cmake -S /opt/bench -B /opt/bench/build -DWS=/ws/src -DPARAM_MAP=/ws/src/kr_param_map -DDECOMP=/opt/DecompUtil \
    && cmake --build /opt/bench/build -j2 \
    && python3 /opt/bench/make_clouds.py /ws/src/kr_param_map/param_env/data /opt/clouds

RUN useradd -m demo
USER demo
WORKDIR /home/demo
CMD ["bash", "/opt/bench/demo.sh"]
