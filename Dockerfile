# Web interface. The output is plain files, so build it on the host platform.
FROM --platform=$BUILDPLATFORM node:24-bookworm-slim AS web
WORKDIR /web
COPY web/package.json web/package-lock.json ./
RUN npm ci
COPY web/ ./
RUN npm run build

FROM balenalib/raspberrypi3-64-debian AS chef

WORKDIR /app

# Install dependancies
RUN apt-get update && apt-get install -y lld \
    clang \
    autoconf \
    libtool \
    pkg-config \
    build-essential \
    unzip \
    wget \
    librust-libudev-sys-dev \
    libasound2-dev \
    libssl-dev \
    libv4l-dev \
    libclang-dev

# Static OpenCV with only the modules face tracking needs, linked into the hopper binary.
# Debian's OpenCV pulls in OpenGL, Mesa and LLVM (over 200 MB on the robot), and the
# robot runs a newer Debian than this image, so we build our own.
# BUILD_LIST also builds the modules these depend on (calib3d, features2d, flann).
ARG OPENCV_VERSION=4.10.0
RUN apt-get install -y cmake \
    && wget -q https://github.com/opencv/opencv/archive/refs/tags/${OPENCV_VERSION}.tar.gz -O /tmp/opencv.tar.gz \
    && tar -xzf /tmp/opencv.tar.gz -C /tmp \
    && cmake -S /tmp/opencv-${OPENCV_VERSION} -B /tmp/opencv-build \
    -D CMAKE_BUILD_TYPE=Release \
    -D CMAKE_INSTALL_PREFIX=/usr/local \
    -D BUILD_SHARED_LIBS=OFF \
    -D BUILD_LIST=core,imgproc,objdetect,video \
    -D BUILD_TESTS=OFF \
    -D BUILD_PERF_TESTS=OFF \
    -D BUILD_EXAMPLES=OFF \
    -D BUILD_DOCS=OFF \
    -D BUILD_opencv_apps=OFF \
    -D BUILD_JAVA=OFF \
    -D BUILD_opencv_python3=OFF \
    -D BUILD_ZLIB=ON \
    -D OPENCV_FORCE_3RDPARTY_BUILD=ON \
    -D WITH_OPENCL=OFF \
    -D WITH_OPENGL=OFF \
    -D WITH_VA=OFF \
    -D WITH_VA_INTEL=OFF \
    -D WITH_IPP=OFF \
    -D WITH_ITT=OFF \
    -D WITH_TBB=OFF \
    -D WITH_OPENMP=OFF \
    -D WITH_EIGEN=OFF \
    -D WITH_LAPACK=OFF \
    -D WITH_PROTOBUF=OFF \
    -D WITH_FFMPEG=OFF \
    -D WITH_GSTREAMER=OFF \
    -D WITH_V4L=OFF \
    -D WITH_GTK=OFF \
    -D WITH_QT=OFF \
    -D WITH_ADE=OFF \
    -D WITH_QUIRC=OFF \
    -D WITH_FLATBUFFERS=OFF \
    -D WITH_OBSENSOR=OFF \
    && cmake --build /tmp/opencv-build -j"$(nproc)" \
    && cmake --install /tmp/opencv-build \
    && rm -rf /tmp/opencv.tar.gz /tmp/opencv-${OPENCV_VERSION} /tmp/opencv-build

# Point the opencv crate at the static libraries. Libraries come before the ones they use.
ENV OPENCV_INCLUDE_PATHS=/usr/local/include/opencv4
ENV OPENCV_LINK_PATHS=/usr/local/lib,/usr/local/lib/opencv4/3rdparty
ENV OPENCV_LINK_LIBS=static=opencv_video,static=opencv_objdetect,static=opencv_calib3d,static=opencv_features2d,static=opencv_flann,static=opencv_imgproc,static=opencv_core,static=tegra_hal,static=zlib

# install protoc
RUN wget https://github.com/protocolbuffers/protobuf/releases/download/v23.4/protoc-23.4-linux-aarch_64.zip
RUN unzip protoc-23.4-linux-aarch_64.zip
RUN cp -r /app/include/* /usr/local/include/.
RUN cp /app/bin/protoc /usr/local/bin/.

# Install rust
RUN curl https://sh.rustup.rs -sSf | bash -s -- -y
ENV PATH="/root/.cargo/bin:${PATH}"

RUN cargo install cargo-chef

# rust layer caching
FROM chef AS planner
COPY . .
RUN cargo chef prepare --recipe-path recipe.json

# rebuild dependencies if changed
FROM chef AS builder
# install deb because it doesn't chage often
RUN cargo install cargo-deb

# dependancies rebuild
COPY --from=planner /app/recipe.json recipe.json
RUN cargo chef cook --release --features audio,face_tracking --recipe-path recipe.json

# Now copy code
COPY . .
# build.rs embeds the web interface into the binary
COPY --from=web /web/dist web/dist

# Build
RUN cargo build \
    --release \
    --bin hopper \
    --features audio,face_tracking

RUN cargo deb --no-build --fast

# Copy to exporter
FROM scratch AS export
COPY --from=builder /app/target/debian/hopper-rust*.deb /
COPY --from=builder /app/target/debian/hopper-rust*.deb /hopper-rust.deb
COPY --from=builder /app/target/release/hopper /
