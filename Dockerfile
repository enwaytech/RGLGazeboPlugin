ARG BASE_IMAGE=base
FROM ros:jazzy AS base

# Edit apt config for caching and update once
RUN mv /etc/apt/apt.conf.d/docker-clean /etc/apt/ && \
    echo 'Binary::apt::APT::Keep-Downloaded-Packages "true";' \
      > /etc/apt/apt.conf.d/keep-cache && \
    apt-get update

################################################################################
# MARK: prepper - prep rgl dependencies
################################################################################
### Core dependencies stage
FROM $BASE_IMAGE AS prepper

# Set working directory using standard opt path
WORKDIR /opt/rgl

# CUDA compiler for building RobotecGPULidar
RUN --mount=type=cache,sharing=locked,target=/var/cache/apt \
    apt-get install -y --no-install-recommends curl ca-certificates && \
    curl -fsSL -o /tmp/cuda-keyring.deb \
        https://developer.download.nvidia.com/compute/cuda/repos/ubuntu2404/x86_64/cuda-keyring_1.1-1_all.deb && \
    dpkg -i /tmp/cuda-keyring.deb && rm /tmp/cuda-keyring.deb && \
    apt-get update && \
    apt-get install -y --no-install-recommends cuda-nvcc-12-8 cuda-nvml-dev-12-8 cuda-nvtx-12-8

# Copy package manifest
COPY package.xml src/RGLGazeboPlugin/package.xml

# Install bootstrap tools for install scripts
RUN --mount=type=cache,sharing=locked,target=/var/cache/apt \
    rosdep install -y \
        --from-paths src \
        --ignore-src

################################################################################
# MARK: builder - build rgl binaries
################################################################################
FROM prepper AS builder

# Copy source tree
COPY . src/RGLGazeboPlugin

RUN . /opt/ros/$ROS_DISTRO/setup.sh && \
    colcon build

################################################################################
# MARK: dancer - multi-stage for cache dancing
################################################################################
FROM builder AS dancer

# Copy entire build directory
# RUN mkdir /dancer && \
#     cp -rT build /dancer

# Copy only the lib and bin directories
RUN mkdir /dancer && \
    cp -rT install /dancer

################################################################################
# MARK: exporter - export rgl binaries and executables
################################################################################
FROM scratch AS exporter

COPY --from=dancer /dancer /
