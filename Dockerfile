###############################################################################
# Stage 0: build Zenoh (zenoh-c + zenoh-cpp) as static libs
#
# libfranka >= 0.22 requires zenohc/zenohcxx (FR3 state streaming); no apt or
# rosdep package provides them. Mirrors the pins and the static-only install
# of libfranka's .ci/Dockerfile (the authoritative recipe): the Rust toolchain
# stays in this stage and only the staged /usr tree is copied into the final
# image - no libzenohc.so anywhere, hence no new runtime dependency.
###############################################################################
FROM ubuntu:24.04 AS builder-zenoh
SHELL ["/bin/bash", "-euo", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive \
    RUSTUP_HOME=/opt/rustup \
    CARGO_HOME=/opt/cargo \
    PATH=/opt/cargo/bin:$PATH

# Keep in sync with libfranka's .ci/Dockerfile.
ARG JOBS=4
ARG RUST_VERSION=1.97.1
ARG ZENOHC_VERSION=1.10.1
ARG ZENOHC_COMMIT=f1172253d20a7ec55cf1060574b4f7f1849a8554
ARG ZENOHCXX_VERSION=1.10.1
ARG ZENOHCXX_COMMIT=958d9d3a4593c98c91dc2a563af7814a7786445b

RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential \
        ca-certificates \
        cmake \
        curl \
        git \
        libclang-dev \
        pkg-config \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*

RUN curl --proto "=https" --tlsv1.2 -sSf https://sh.rustup.rs \
    | sh -s -- -y --default-toolchain ${RUST_VERSION} --profile minimal --no-modify-path \
    && chmod -R a+w $RUSTUP_HOME $CARGO_HOME

# Static-only: with BUILD_SHARED_LIBS=OFF zenohc::lib aliases the static
# target, but `cmake --install` still ships the .so - drop it from staging.
WORKDIR /tmp
RUN git clone --depth 1 --branch ${ZENOHC_VERSION} https://github.com/eclipse-zenoh/zenoh-c.git \
    && cd zenoh-c \
    && git checkout --detach ${ZENOHC_COMMIT} \
    && cmake -S . -B target/cmake-build \
       -DCMAKE_BUILD_TYPE=Release \
       -DBUILD_SHARED_LIBS=OFF \
       -DCMAKE_POSITION_INDEPENDENT_CODE=ON \
       -DCMAKE_INSTALL_PREFIX=/usr \
       -DCMAKE_INSTALL_LIBDIR=/usr/lib \
       -DZENOHC_BUILD_WITH_SHARED_MEMORY=OFF \
       -DZENOHC_CARGO_FLAGS="--jobs;${JOBS}" \
    && cmake --build target/cmake-build --target cargo --parallel ${JOBS} \
    && DESTDIR=/staging cmake --install target/cmake-build --prefix /usr \
    && rm -f /staging/usr/lib/libzenohc.so* \
    && rm -rf "$CARGO_HOME/registry" "$CARGO_HOME/git" /tmp/zenoh-c

# zenoh-cpp is headers + CMake config against the staged zenoh-c.
RUN git clone --depth 1 --branch ${ZENOHCXX_VERSION} https://github.com/eclipse-zenoh/zenoh-cpp.git \
    && cd zenoh-cpp \
    && git checkout --detach ${ZENOHCXX_COMMIT} \
    && cmake -S . -B target/cmake-build \
       -DCMAKE_BUILD_TYPE=Release \
       -DCMAKE_INSTALL_PREFIX=/usr \
       -DCMAKE_INSTALL_LIBDIR=/usr/lib \
       -DCMAKE_PREFIX_PATH=/staging/usr \
       -DZENOHCXX_ZENOHC=ON \
       -DZENOHCXX_ZENOHPICO=OFF \
       -DZENOHCXX_ENABLE_TESTS=OFF \
       -DZENOHCXX_ENABLE_EXAMPLES=OFF \
    && cmake --build target/cmake-build --parallel ${JOBS} \
    && DESTDIR=/staging cmake --install target/cmake-build --prefix /usr \
    && rm -rf /tmp/zenoh-cpp

###############################################################################
# Stage 1: dependency manifests
#
# Extracts only the files that determine which system/ROS packages have to be
# installed: every package.xml in the build context (the franka_ros2 checkout,
# plus, in CI, the third-party dependencies cloned next to it by the Jenkins
# 'Fetch Dependencies' stage), any *_IGNORE marker files (rosdep's crawler
# respects them), and dependency.repos.
#
# This stage re-runs on every commit, but it does no apt/vcs/rosdep work, so it
# takes seconds. Its OUTPUT changes only when a manifest changes, and with
# BuildKit's content-addressed caching the expensive rosdep layer in stage 2
# then stays cached for pure source-code commits. (Timestamps are normalized
# below so that identical content yields identical layer digests.)
# Requires BuildKit: default since Docker Engine 23.0; on 18.09-22.x set
# DOCKER_BUILDKIT=1 for the build.
###############################################################################
FROM ros:jazzy-ros-base AS dependency-manifests
COPY . /ws_src
RUN mkdir -p /dependency_manifests/src \
    && cd /ws_src \
    && find . -name .git -prune -o -type f \( \
         -name package.xml -o -name COLCON_IGNORE -o -name AMENT_IGNORE -o -name CATKIN_IGNORE \
       \) -exec cp --parents -t /dependency_manifests/src {} + \
    && cp dependency.repos /dependency_manifests/src/ \
    && find /dependency_manifests -exec touch -d '1970-01-01 00:00:00 UTC' {} +

###############################################################################
# Stage 2: the image used by the Jenkins pipeline and for local development
###############################################################################
# Start with an official ROS 2 base image for the desired distribution
FROM ros:jazzy-ros-base

# Set environment variables
ENV DEBIAN_FRONTEND=noninteractive \
    LANG=C.UTF-8 \
    LC_ALL=C.UTF-8 \
    ROS_DISTRO=jazzy \
    RCUTILS_COLORIZED_OUTPUT=1

ARG USER_UID=1001
ARG USER_GID=1001
ARG USERNAME=user

# Install essential packages and ROS development tools
RUN apt-get update && \
    apt-get install -y --no-install-recommends \
        bash-completion \
        ccache \
        curl \
        gdb \
        git \
        nano \
        iputils-ping \
        openssh-client \
        python3-colcon-argcomplete \
        python3-colcon-common-extensions \
        sudo \
        vim \
        libgtest-dev \
        libgmock-dev \
    && apt-get clean \
    && rm -rf /var/lib/apt/lists/*

# Setup user configuration
RUN groupadd --gid $USER_GID $USERNAME \
    && useradd --uid $USER_UID --gid $USER_GID -m $USERNAME --groups dialout \
    && echo "$USERNAME ALL=(ALL) NOPASSWD:ALL" >> /etc/sudoers \
    && echo "source /opt/ros/$ROS_DISTRO/setup.bash" >> /home/$USERNAME/.bashrc \
    && echo "source /usr/share/colcon_argcomplete/hook/colcon-argcomplete.bash" >> /home/$USERNAME/.bashrc

# Zenoh (static zenoh-c lib + zenoh-cpp headers/CMake configs) and FlatBuffers
# for libfranka >= 0.22 - versions pinned to libfranka's .ci/Dockerfile (see
# the builder-zenoh stage above). Without a system flatc, libfranka-common
# falls back to FetchContent on every fresh configure.
COPY --from=builder-zenoh /staging/usr/ /usr/
RUN git clone --depth 1 --branch v24.3.25 https://github.com/google/flatbuffers.git /tmp/flatbuffers \
    && cmake -S /tmp/flatbuffers -B /tmp/flatbuffers/build \
       -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DBUILD_SHARED_LIBS=OFF \
       -DFLATBUFFERS_BUILD_TESTS=OFF -DFLATBUFFERS_BUILD_FLATHASH=OFF \
       -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=/usr -DCMAKE_INSTALL_LIBDIR=/usr/lib \
    && cmake --build /tmp/flatbuffers/build --parallel $(nproc) \
    && cmake --install /tmp/flatbuffers/build \
    && rm -rf /tmp/flatbuffers

USER $USERNAME

# Install some ROS 2 dependencies to create a cache layer
RUN sudo apt-get update \
    && sudo apt-get install -y --no-install-recommends \
        ros-jazzy-gz-sim-vendor \
        ros-jazzy-gz-plugin-vendor \
        ros-jazzy-sdformat-urdf \
        ros-jazzy-joint-state-publisher-gui \
        ros-jazzy-ros2controlcli \
        ros-jazzy-controller-interface \
        ros-jazzy-hardware-interface-testing \
        ros-jazzy-ament-cmake-clang-format \
        ros-jazzy-ament-cmake-clang-tidy \
        ros-jazzy-ament-cmake-ros \
        ros-jazzy-ament-cmake-test \
        ros-jazzy-controller-manager \
        ros-jazzy-ros2-control-test-assets \
        ros-jazzy-hardware-interface \
        ros-jazzy-example-interfaces \
        ros-jazzy-ros2-control-cmake \
        ros-jazzy-control-msgs \
        ros-jazzy-backward-ros \
        ros-jazzy-generate-parameter-library \
        ros-jazzy-realtime-tools \
        ros-jazzy-joint-state-publisher \
        ros-jazzy-joint-state-broadcaster \
        ros-jazzy-moveit-ros-move-group \
        ros-jazzy-moveit-kinematics \
        ros-jazzy-moveit-planners-ompl \
        ros-jazzy-moveit-ros-visualization \
        ros-jazzy-joint-trajectory-controller \
        ros-jazzy-moveit-simple-controller-manager \
        ros-jazzy-rviz2 \
        ros-jazzy-xacro \
        ros-jazzy-teleop-twist-keyboard \
        ros-jazzy-joy \
        ros-jazzy-teleop-twist-joy \
    && sudo apt-get clean \
    && sudo rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws

# Install the missing ROS 2 dependencies.
# Only the dependency manifests are copied in (see stage 1), so this layer and
# the expensive vcs/rosdep layer below stay cached as long as no package.xml or
# dependency.repos changes - pure source-code commits no longer bust them.
COPY --from=dependency-manifests /dependency_manifests/src /ros2_ws/src
RUN sudo chown -R $USERNAME:$USERNAME /ros2_ws \
    && vcs import src < src/dependency.repos --recursive --skip-existing \
    && sudo apt-get update \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src --rosdistro $ROS_DISTRO -y --skip-keys=zed_wrapper \
    && sudo apt-get clean \
    && sudo rm -rf /var/lib/apt/lists/* \
    && rm -rf /home/$USERNAME/.ros \
    && rm -rf src \
    && mkdir -p src

COPY ./franka_entrypoint.sh /franka_entrypoint.sh
RUN sudo chmod +x /franka_entrypoint.sh

# Set the default shell to bash and the workdir to the source directory
SHELL [ "/bin/bash", "-c" ]
ENTRYPOINT [ "/franka_entrypoint.sh" ]
CMD [ "/bin/bash" ]
WORKDIR /ros2_ws
