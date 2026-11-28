TARGET_HOST := env("TARGET_HOST", "hopper")
TARGET_USERNAME := env("TARGET_USERNAME", env("USER", ""))
TARGET_HOST_USER := env("TARGET_HOST_USER", TARGET_USERNAME + "@" + TARGET_HOST)

DEB_BUILD_PATH := env("DEB_BUILD_PATH", "target/debian/hopper_*.deb")
RELEASE_BINARY_PATH := "target/release/hopper"
TARGET_PATH := "~/src/hopper_rust/"

# List the available recipes
_default:
    @just --list --justfile {{justfile()}}

# Build the release binary with audio
build:
    cargo build \
        --release \
        --no-default-features \
        --bin hopper \
        --features audio

# Build and rsync the release binary to the robot
deploy-binary: build
    rsync -c {{RELEASE_BINARY_PATH}} {{TARGET_HOST}}:{{TARGET_PATH}}

# Build the Debian package
build-deb: build
    cargo deb --no-build

# Build and install the Debian package on this machine
install: build-deb
    sudo dpkg -i {{DEB_BUILD_PATH}}

# Install build dependencies on Debian/Ubuntu
install-dependencies:
    sudo apt update && sudo apt install libasound2-dev libudev-dev liblzma-dev libclang-dev protobuf-compiler -y
    cargo install cargo-deb

# Install build dependencies for local development on macOS (camera is Linux-only, so only protobuf)
install-dependencies-macos:
    brew install protobuf

# Build the web interface into web/dist
web:
    cd web && npm ci && npm run build

# Web dev server; HOPPER=http://hopper:8080 for the real robot, or run `just web-mock` first
web-dev:
    cd web && npm run dev

# Fake robot for the web dev server
web-mock:
    cd web && npm run mock

# Cross build the aarch64 deb in Docker into docker_out/
build-docker:
    rm -rf docker_out
    mkdir docker_out
    DOCKER_BUILDKIT=1 docker build --tag hopper-builder --file Dockerfile --output type=local,dest=docker_out .

# Build in Docker and rsync the output to the robot
push-docker: build-docker
    rsync -avz --delete docker_out/* {{TARGET_HOST_USER}}:/home/{{TARGET_USERNAME}}/hopper
    rsync -avz --delete scripts/add_udev_rules {{TARGET_HOST_USER}}:/home/{{TARGET_USERNAME}}/hopper/add_udev_rules
    rsync -avz --delete scripts/install_wait_loop {{TARGET_HOST_USER}}:/home/{{TARGET_USERNAME}}/hopper/install_wait_loop

# Push the Docker build and trigger the install on the robot
deploy-docker: push-docker
    @echo "Installing hopper on {{TARGET_HOST}}"
    mosquitto_pub -h homepi -t "hopper/build" -n

# Build in Docker and deploy with ez-cd
deploy-with-ez-cd: build-docker
    ez-cd-cli -f docker_out/hopper-rust.deb -d {{TARGET_HOST}}
