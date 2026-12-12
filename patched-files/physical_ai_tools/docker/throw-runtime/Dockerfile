FROM robotis/physical-ai-server:1.0.0
RUN apt-get update && apt-get install -y --no-install-recommends ros-jazzy-control-msgs \
    && rm -rf /var/lib/apt/lists/*
ENV OMX_THROW_ENABLED=1
