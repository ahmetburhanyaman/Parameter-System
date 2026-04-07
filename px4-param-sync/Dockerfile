FROM ubuntu:22.04

ENV DEBIAN_FRONTEND=noninteractive
ENV PX4_HOME=/root/PX4-Autopilot

# Fix DNS resolution inside Docker build
RUN echo "nameserver 8.8.8.8" > /etc/resolv.conf

# Ensure apt sources are available and install base dependencies
RUN apt-get update -o Acquire::Check-Valid-Until=false \
    && apt-get install -y --no-install-recommends \
    software-properties-common \
    && add-apt-repository universe \
    && apt-get update \
    && apt-get install -y --no-install-recommends \
    git \
    cmake \
    ninja-build \
    build-essential \
    python3 \
    python3-pip \
    python3-dev \
    python3-jinja2 \
    python3-numpy \
    libxml2-dev \
    libxslt1-dev \
    wget \
    ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# Install Python dependencies (pymavlink + dashboard deps)
RUN pip3 install --no-cache-dir \
    flask pymavlink future lxml kconfiglib \
    empy==3.3.4 toml pyyaml jsonschema packaging jinja2

# Clone and build PX4 SITL (minimal, no Gazebo)
RUN git clone --depth 1 --recurse-submodules --shallow-submodules \
    https://github.com/PX4/PX4-Autopilot.git $PX4_HOME

WORKDIR $PX4_HOME

# Build PX4 SITL
RUN make px4_sitl_default

# Copy app sources
COPY param_sync.py /app/param_sync.py
COPY param_map.py /app/param_map.py
COPY dashboard.py /app/dashboard.py
WORKDIR /app

# Expose MAVLink ports
# 14540 = offboard API (param_sync connects here)
# 14550 = GCS (QGroundControl connects here)
EXPOSE 14540/udp 14550/udp 5050

# Default: run PX4 SITL + param_sync together via entrypoint
COPY entrypoint.sh /app/entrypoint.sh
RUN chmod +x /app/entrypoint.sh

ENTRYPOINT ["/app/entrypoint.sh"]
