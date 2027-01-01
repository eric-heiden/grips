# Replication image for GRIPS (ICRA 2018), CPU only, headless. Run from the root of the repository:
#
#   docker build -f docker/Dockerfile -t grips:demo .
#   docker run --rm --init grips:demo                 # demo, about 1 minute
#   docker run --rm --init -e GRIPS_OFFSCREEN_PNG=/tmp/t2.png grips:demo grips_params       # Table II
#   mkdir -p out && chmod 777 out
#   docker run --rm --init -v "$PWD/out:/out" -e OUT_DIR=/out grips:demo \
#       run_rows.sh "rs dubins" "corridor50 corridor150 random50" 20            # Table I, see docker/REPLICATION_LOG.md
#
# The sources are copied and patched inside the image (docker/patch_sources.py lists the changes).
FROM ubuntu:18.04

ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake ca-certificates curl pkg-config \
        libboost-serialization-dev libboost-filesystem-dev libboost-system-dev \
        libboost-program-options-dev libboost-test-dev \
        libeigen3-dev qtbase5-dev libqt5charts5-dev libqt5svg5-dev \
        fonts-dejavu-core python3 python3-numpy \
    && rm -rf /var/lib/apt/lists/*

# README: "OMPL ~1.3.1"; Ubuntu 18.04 only packages 1.2.1
ARG OMPL_VERSION=1.3.1
RUN mkdir -p /opt/src/ompl && cd /opt/src/ompl \
    && curl -fsSL "https://github.com/ompl/ompl/archive/refs/tags/${OMPL_VERSION}.tar.gz" | tar xz --strip-components=1 \
    && mkdir build && cd build \
    && cmake .. -DCMAKE_BUILD_TYPE=Release -DOMPL_BUILD_DEMOS=OFF -DOMPL_BUILD_TESTS=OFF \
        -DOMPL_BUILD_PYBINDINGS=OFF -DOMPL_BUILD_PYTESTS=OFF -DOMPL_REGISTRATION=OFF \
    && make -j3 ompl && make install && ldconfig && rm -rf /opt/src/ompl

COPY . /opt/grips
RUN python3 /opt/grips/docker/patch_sources.py /opt/grips \
    && mkdir -p /opt/grips/build && cd /opt/grips/build \
    && cmake .. -DCMAKE_BUILD_TYPE=None -DCMAKE_CXX_FLAGS="-O2 -w" \
    && make -j3 \
    && cp /opt/grips/docker/*.sh /opt/grips/docker/*.py /usr/local/bin/ \
    && chmod 755 /usr/local/bin/*.sh /usr/local/bin/*.py \
    && useradd --create-home demo

ENV QT_QPA_PLATFORM=offscreen XDG_RUNTIME_DIR=/tmp PATH=/opt/grips/build:$PATH
USER demo
WORKDIR /home/demo
CMD ["run_demo.sh"]
