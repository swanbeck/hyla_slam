# Hyla-SLAM (swanbeck/hyla_slam, IROS 2025): headless replication demo, CPU only.
#
# Build (from the repository root; the kiss-icp submodule may be empty, its pinned commit is fetched here):
#   docker build -t osrr/swanbeck__hyla_slam:demo .
#
# Demo with a simulated drive (no download): memory with and without offloading, and the same map in both cases:
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/swanbeck__hyla_slam:demo
#
# KITTI odometry sequence 00, with <kitti> holding sequences/00/velodyne/*.bin and poses/00.txt
# (docker/fetch_kitti.py gets both without an account):
#   docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -v <kitti>:/data:ro -v <out>:/out \
#       osrr/swanbeck__hyla_slam:demo slam --dataset kitti --data /data --out /out/on
#   ... slam --dataset kitti --data /data --out /out/off --keep-in-memory
#   ... identical --dataset kitti --data /data --out /out/identical
# All options: docker run --rm osrr/swanbeck__hyla_slam:demo --help
FROM ros:humble-ros-base

RUN apt-get update && apt-get install -y --no-install-recommends \
        ros-humble-pcl-ros ros-humble-pcl-conversions ros-humble-tf2-eigen \
        ros-humble-behaviortree-cpp ros-humble-generate-parameter-library \
        ros-humble-rmw-cyclonedds-cpp ros-humble-visualization-msgs \
        libtbb-dev python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# submodule kiss-icp at the commit pinned by the repository
ARG KISS_ICP_COMMIT=2fe9204d9de05fba1fdb1a741028ca1ddfb374f7
WORKDIR /ws/src/hyla
RUN git clone -q https://github.com/PRBonn/kiss-icp.git kiss-icp \
    && git -C kiss-icp checkout -q ${KISS_ICP_COMMIT} \
    && touch kiss-icp/COLCON_IGNORE

COPY hyla_slam hyla_slam
COPY hyla_slam_interfaces hyla_slam_interfaces
COPY hyla_slam_behaviors hyla_slam_behaviors
COPY docker/hyla_replication hyla_replication

# The authors' own Dockerfile (swanbeck/coral_hyla_slam) gives no build type, so that is the default here (KISS-ICP sets
# Release for itself). With BUILD_TYPE=Release the get_mapping_displacement service returns NaN, because
# behaviors_node.cpp keeps an Eigen expression of temporaries in an `auto` variable, and only the first scan is mapped.
# FIXES applies the suggested changes of docker/patches (default: none, the authors' code as it is):
#   docker build --build-arg FIXES="displacement frames storage" -t osrr/swanbeck__hyla_slam:fixes .
#   docker build --build-arg BUILD_TYPE=Release --build-arg FIXES=displacement -t osrr/swanbeck__hyla_slam:release .
ARG BUILD_TYPE=""
ARG FIXES=""
COPY docker/patches /patches
RUN set -e; for name in ${FIXES}; do patch -p1 < "/patches/${name}.patch"; done
WORKDIR /ws
RUN . /opt/ros/humble/setup.sh \
    && MAKEFLAGS=-j2 colcon build --parallel-workers 1 --event-handlers console_direct+ \
        --cmake-args -DCMAKE_BUILD_TYPE="${BUILD_TYPE}" -DBUILD_SHARED_LIBS=ON -DBUILD_TESTING=OFF \
    && rm -rf build log

COPY docker/demo /demo
RUN chmod +x /demo/entrypoint.sh && useradd -m demo && mkdir -p /out && chown demo /out

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp ROS_LOCALHOST_ONLY=1 PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
USER demo
WORKDIR /demo
ENTRYPOINT ["/demo/entrypoint.sh"]
CMD ["demo"]
