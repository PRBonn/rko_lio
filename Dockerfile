# RKO-LIO (RA-L 2026) -- headless, CPU-only replication image.
#
# Builds from the repository source:
#   * the C++ core + Catch2 unit tests (CMake, deps fetched with FetchContent, no ROS)
#   * the Python package (pip install . -> scikit-build-core + pybind11) with the
#     rosbag/raw dataloaders (rosbags, plyfile), plus evo and KISS-ICP (baseline)
# The rerun viewer (-v) and the ROS 2 wrapper are not built.
#
# Build:
#   docker build --progress=plain -t osrr/prbonn__rko_lio:demo .
#
# Default run: C++ unit tests (ctest) + Python tests (pytest) -> "[demo] RESULT: PASS|FAIL"
#   docker run --rm --cpus=3 --name osrr_rkolio osrr/prbonn__rko_lio:demo
#
# Full demo on Oxford Spires "Radcliffe" (observatory-quarter-02, ~2.1 GB, public on
# Hugging Face, no account): fetch on the host, then run with /data mounted:
#   docker/fetch_spires.sh <data>/oq02                       # host, needs curl only
#   docker run --rm --cpus=3 --name osrr_rkolio --user $(id -u):$(id -g) -e HOME=/tmp \
#       -v <data>:/data osrr/prbonn__rko_lio:demo /rko_lio/docker/run_demo.sh /data/oq02
# It converts the sequence to the rko_lio "raw" layout, runs `rko_lio -d raw`, evaluates
# ATE / KITTI-style RPE against processed/trajectory/gt-tum.txt and runs KISS-ICP as baseline
# (set BASELINE=0 to skip it). Converted scans go to <seq>/raw_rko (~3.6 GB), results to
# <seq>/work. Single-threaded rko_lio (max_num_threads=1 default); KISS-ICP uses 3 threads.

FROM python:3.12-slim-bookworm

ENV DEBIAN_FRONTEND=noninteractive \
    PIP_NO_CACHE_DIR=1 \
    PIP_DISABLE_PIP_VERSION_CHECK=1 \
    CMAKE_BUILD_PARALLEL_LEVEL=3 \
    OMP_NUM_THREADS=3 \
    TBB_NUM_THREADS=3 \
    MPLBACKEND=Agg

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential git ca-certificates curl \
    && rm -rf /var/lib/apt/lists/*

RUN pip install "cmake>=3.28,<4" ninja scikit-build-core pybind11 pytest

COPY . /rko_lio
WORKDIR /rko_lio

# C++ core + unit tests (same flags as `make core`); drop fetched sources afterwards
RUN cmake -G Ninja -S . -B build/core -DCMAKE_BUILD_TYPE=Release \
        -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DRKO_LIO_FETCH_CONTENT_DEPS=ON \
        -DRKO_LIO_BUILD_ROS=OFF -DRKO_LIO_BUILD_TESTS=ON \
    && cmake --build build/core -j3 \
    && rm -rf build/core/_deps/*-src build/core/_deps/*-subbuild \
    && chmod -R a+rwX build/core

# Python package from source (+ dataloader extras without rerun), evaluation and baseline
RUN pip install -v . "plyfile>=1,<2" "rosbags>=0.10,<0.12" \
    && pip install evo kiss-icp \
    && rm -rf build/cp* /root/.cache

CMD ["/rko_lio/docker/run_demo.sh"]
