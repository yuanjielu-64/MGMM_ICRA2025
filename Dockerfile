# Multi-Goal Motion Memory (ICRA 2025), headless image, CPU only.
#
# Build (the authors' separate DROMOS baseline repository is downloaded, about 30 MB):
#   docker build -t mgmm:demo .
# Short demo (10 car problems in each of the 12 cells):
#   docker run --rm --cpus=2 mgmm:demo
# Full comparison (100 car and 50 snake problems per cell):
#   docker run --rm --cpus=2 -e CAR=100 -e SNAKE=50 -e RRT=10 -e JUVE=5 \
#     -e OUT_DIR=/out -v <empty folder writable by uid 1000>:/out mgmm:demo
#
# LKH (LKHs/LKH in both repositories) is free for academic and non-commercial use only:
# http://webhotel4.ruc.dk/~keld/research/LKH/
FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive
RUN printf 'Acquire::Retries "5";\n' > /etc/apt/apt.conf.d/80retries \
 && apt-get update \
 && apt-get install -y --no-install-recommends \
      g++ make curl ca-certificates python3 python3-pip libgomp1 \
 && rm -rf /var/lib/apt/lists/*
RUN apt-get update \
 && apt-get install -y --no-install-recommends freeglut3-dev libgl-dev libopengl-dev libpng-dev \
 && rm -rf /var/lib/apt/lists/*

# CMake as used by the authors. The planners link treelite 3 (its runtime library was removed in version 4)
# and LightGBM, but never call them; the treelite library of the wheel needs OpenMP (-fopenmp when linking).
RUN pip3 install --no-cache-dir --retries 10 cmake==3.20.2
RUN pip3 install --no-cache-dir --retries 10 --no-deps treelite==3.0.0 treelite_runtime==3.0.0 lightgbm==3.3.5

ARG TREELITE_COMMIT=b86063e2b90e7d55d06d7201bdb5e09a6a603cd5
RUN mkdir -p /opt/treelite/build /opt/src \
 && curl -fsSL --retry 8 -o /opt/src/treelite.tar.gz \
      "https://codeload.github.com/dmlc/treelite/tar.gz/${TREELITE_COMMIT}" \
 && tar -xzf /opt/src/treelite.tar.gz -C /opt/treelite --strip-components=1 "treelite-${TREELITE_COMMIT}/include" \
 && P="$(python3 -c 'import site; print(site.getsitepackages()[0])')" \
 && ln -s "$(find "$P" -name libtreelite.so)" /opt/treelite/build/libtreelite.so \
 && ln -s "$(find "$P" -name libtreelite_runtime.so)" /opt/treelite/build/libtreelite_runtime.so \
 && find "$P" -name 'libgomp-*' -exec ln -sf -t /usr/local/lib {} + \
 && ln -s "$(find "$P" -name lib_lightgbm.so)" /usr/local/lib/lib_lightgbm.so \
 && ldconfig \
 && rm /opt/src/treelite.tar.gz

# The baseline of the paper, from the authors.
ARG DROMOS_COMMIT=b7d91e4a192a151eb5e77cdd10508b2f2751da42
RUN mkdir -p /opt/dromos \
 && curl -fsSL --retry 8 -o /opt/src/dromos.tar.gz \
      "https://codeload.github.com/yuanjielu-64/DROMOS_ICRA2025/tar.gz/${DROMOS_COMMIT}" \
 && tar -xzf /opt/src/dromos.tar.gz -C /opt/dromos --strip-components=1 \
 && rm /opt/src/dromos.tar.gz
RUN cd /opt/dromos \
 && rm -rf CMakeCache.txt cmake_install.cmake Makefile CMakeFiles bin treelite \
 && ln -s /opt/treelite treelite \
 && cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXE_LINKER_FLAGS=-fopenmp . \
 && make -j2

COPY CMakeLists.txt /opt/mgmm/
COPY src /opt/mgmm/src
RUN cd /opt/mgmm \
 && ln -s /opt/treelite treelite \
 && cmake -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXE_LINKER_FLAGS=-fopenmp . \
 && make -j2
COPY LICENSE README.md GenerateResults.py /opt/mgmm/
COPY LKHs /opt/mgmm/LKHs
COPY gdata /opt/mgmm/gdata
COPY data /opt/mgmm/data

COPY docker/demo/run_demo.py /opt/demo/run_demo.py
RUN useradd --create-home --uid 1000 demo
USER demo
WORKDIR /home/demo
CMD ["python3", "/opt/demo/run_demo.py"]
