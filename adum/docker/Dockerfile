# ESP-IDF 5.4.4 (version required by DroneBridge AGENTS.md) + Node.js for the frontend build (CMake target "frontend").
FROM espressif/idf:v5.4.4
ARG NODE_VERSION=22.12.0
RUN curl -fsSL https://nodejs.org/dist/v${NODE_VERSION}/node-v${NODE_VERSION}-linux-x64.tar.xz \
    | tar -xJ -C /usr/local --strip-components=1 \
 && node --version && npm --version
