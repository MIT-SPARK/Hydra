# Both arguments must be digest-pinned Ubuntu 24.04 images; BUILD_IMAGE includes ROS Jazzy.
ARG BUILD_IMAGE
ARG RUNTIME_IMAGE
FROM ${BUILD_IMAGE} AS build
ARG BUILD_JOBS=4
ENV DEBIAN_FRONTEND=noninteractive CMAKE_BUILD_PARALLEL_LEVEL=${BUILD_JOBS}
RUN apt-get update && apt-get install --no-install-recommends -y \
    build-essential ccache python3-colcon-common-extensions python3-rosdep \
    python3-pip python3-venv pybind11-dev libzip-dev \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /ws
COPY manifests/ /manifests/
RUN apt-get update && rosdep update --rosdistro jazzy \
    && rosdep install --from-paths /manifests --ignore-src --rosdistro jazzy -y \
    && rm -rf /var/lib/apt/lists/*
COPY src/ src/
COPY colcon_defaults.yaml sources.json stage_runtime.py requirements.txt ./
RUN ["/bin/bash", "-o", "pipefail", "-c", "source /opt/ros/jazzy/setup.bash && colcon build --packages-up-to khronos --parallel-workers 2"]
RUN ["/bin/bash", "-o", "pipefail", "-c", "source install/setup.bash && python3 stage_runtime.py install /runtime"]
RUN python3 -m venv /runtime/venv \
    && /runtime/venv/bin/pip install --no-cache-dir -r requirements.txt \
    && /runtime/venv/bin/pip freeze > /runtime/python.lock
RUN cp sources.json /runtime/ && dpkg-query -W > /runtime/system-packages.lock

FROM ${RUNTIME_IMAGE} AS hydra-runner
ARG HYDRA_REVISION
ENV DEBIAN_FRONTEND=noninteractive
RUN test -n "$HYDRA_REVISION" && apt-get update && apt-get install --no-install-recommends -y \
    python3 libstdc++6 ca-certificates \
    && rm -rf /var/lib/apt/lists/*
COPY --from=build /runtime /opt/hydra
ENV PYTHONPATH=/opt/hydra/python \
    LD_LIBRARY_PATH=/opt/hydra/lib \
    HYDRA_RUNNER_REVISION=${HYDRA_REVISION} \
    PYTHONDONTWRITEBYTECODE=1 \
    OPENBLAS_NUM_THREADS=1 \
    OMP_NUM_THREADS=1
# The venv is materialized at a different path; invoke its interpreter explicitly.
RUN printf '#!/bin/sh\nexec /opt/hydra/venv/bin/python -m hydra_python "$@"\n' > /usr/local/bin/hydra \
    && chmod +x /usr/local/bin/hydra \
    && hydra --help \
    && /opt/hydra/venv/bin/python -c 'import hydra_python as h; assert h.BINDINGS_ERROR is None'
WORKDIR /work
ENTRYPOINT ["hydra"]
CMD ["--help"]
