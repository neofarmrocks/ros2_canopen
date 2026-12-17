# syntax=docker/dockerfile:1
# Neofarm fork only (nfar/ci: never proposed upstream). The packages neofarm_ros
# builds on, compiled, published by nfar-launch-tests.yml as
# ghcr.io/neofarmrocks/ros2_canopen:nfar-integration. It holds two installs and
# nothing else, to be copied into a ROS Kilted image at the same paths:
#   /opt/ros2_canopen      Release
#   /opt/ros2_canopen_san  the same packages under AddressSanitizer and UBSan
# The base and lely are those of neofarm_ros' docker/ros2.Dockerfile: the binaries
# only fit an image with the same ROS packages.
FROM ros:kilted-ros-base AS build

SHELL ["/bin/bash", "-eo", "pipefail", "-c"]
WORKDIR /ws
COPY . /src
# Kilted is end of life: rosdep drops its keys without --include-eol-distros.
RUN cd /src \
    && apt-get update \
    && rosdep update --include-eol-distros \
    && rosdep install -y --ignore-src --skip-keys lely_core_libraries --from-paths \
         canopen_interfaces canopen_core canopen_base_driver canopen_master_driver \
         canopen_proxy_driver canopen_fake_slaves \
    && apt-get install -y --no-install-recommends ros-kilted-lely-core-libraries

RUN source /opt/ros/kilted/setup.bash \
    && colcon build --base-paths /src --merge-install --install-base /opt/ros2_canopen \
         --packages-ignore lely_core_libraries \
         --packages-up-to canopen_master_driver canopen_proxy_driver canopen_fake_slaves \
         --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF

RUN source /opt/ros/kilted/setup.bash \
    && san="-fsanitize=address,undefined -fno-omit-frame-pointer -fno-sanitize-recover=all" \
    && colcon build --base-paths /src --merge-install --install-base /opt/ros2_canopen_san \
         --build-base build_san --packages-ignore lely_core_libraries \
         --packages-up-to canopen_master_driver canopen_proxy_driver canopen_fake_slaves \
         --cmake-args -DCMAKE_BUILD_TYPE=Debug -DBUILD_TESTING=OFF "-DCMAKE_CXX_FLAGS=$san" \
         "-DCMAKE_EXE_LINKER_FLAGS=$san" "-DCMAKE_SHARED_LINKER_FLAGS=$san"


FROM scratch
COPY --from=build /opt/ros2_canopen /opt/ros2_canopen
COPY --from=build /opt/ros2_canopen_san /opt/ros2_canopen_san
