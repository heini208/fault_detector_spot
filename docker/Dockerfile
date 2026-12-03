# syntax=docker/dockerfile:1
FROM ros:humble-ros-base-jammy

RUN apt-get update \
    && apt-get install -y --no-install-recommends sudo \
    && rm -rf /var/lib/apt/lists/* \
    && useradd --create-home --shell /bin/bash spot \
    && install -d -o spot -g spot /home/spot/spot_ws

WORKDIR /home/spot/spot_ws
USER spot
# Build the user's committed snapshot with Linux file modes and line endings.
RUN --mount=type=bind,source=source.bundle,target=/tmp/source.bundle \
    git init src/fault_detector_spot \
    && git -C src/fault_detector_spot remote add origin https://github.com/heini208/fault_detector_spot.git \
    && git -C src/fault_detector_spot fetch /tmp/source.bundle HEAD:refs/remotes/origin/workspace \
    && git -C src/fault_detector_spot checkout --detach refs/remotes/origin/workspace

USER root
RUN printf '%s\n' 'Defaults:spot env_keep += "DEBIAN_FRONTEND"' 'spot ALL=(root) NOPASSWD: ALL' > /etc/sudoers.d/spot-install \
    && chmod 0440 /etc/sudoers.d/spot-install \
    && sudo -H -u spot env DEBIAN_FRONTEND=noninteractive QT_QPA_PLATFORM=offscreen \
        MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 bash src/fault_detector_spot/install.sh \
    && rm /etc/sudoers.d/spot-install \
    && rm -rf /var/lib/apt/lists/* \
    && ln -s /home/spot/spot_ws/src/fault_detector_spot/docker/spot-check /usr/local/bin/spot-check

USER spot
RUN printf '\nsource /home/spot/spot_ws/setup.bash\n' >> /home/spot/.bashrc

ENTRYPOINT ["/bin/bash", "-c", "source /home/spot/spot_ws/setup.bash && exec \"$@\"", "spot-entrypoint"]
CMD ["bash"]
