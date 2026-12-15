FROM docker.io/library/debian:bookworm-slim

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      g++-mingw-w64-x86-64 \
      binutils-mingw-w64-x86-64 \
      g++ \
      make \
      cmake \
      ca-certificates \
 && rm -rf /var/lib/apt/lists/*

WORKDIR /src
