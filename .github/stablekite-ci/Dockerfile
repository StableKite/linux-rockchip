FROM ubuntu@sha256:9a04f13b3f80ef056361e30868593b1cfd2279fe19e4081cb93a90bf56819d6a

# The pinned base has Ubuntu's archive-signing keyring but no TLS root bundle.
ADD --checksum=sha256:641de77d8f142cfd62a1a6f964ba67b20754d3337c480efb529d086075a06c9a https://snapshot.ubuntu.com/ubuntu/20261127T000000Z/pool/main/c/ca-certificates/ca-certificates_20240203_all.deb /tmp/ca-certificates.deb
RUN dpkg-deb -x /tmp/ca-certificates.deb /tmp/cas \
    && cat /tmp/cas/usr/share/ca-certificates/mozilla/*.crt > /tmp/cas.pem \
    && printf '%s\n' 'Types: deb' \
        'URIs: https://snapshot.ubuntu.com/ubuntu/20261127T000000Z/' \
        'Suites: noble noble-updates noble-security' \
        'Components: main universe' \
        'Signed-By: /usr/share/keyrings/ubuntu-archive-keyring.gpg' \
        'Check-Valid-Until: no' > /etc/apt/sources.list.d/ubuntu.sources \
    && apt-get -o Acquire::https::CaInfo=/tmp/cas.pem update \
    && DEBIAN_FRONTEND=noninteractive apt-get -o Acquire::https::CaInfo=/tmp/cas.pem install --no-install-recommends -y \
        bc bison build-essential cpio dwarves flex gcc-aarch64-linux-gnu git kmod \
        libc6-dev-arm64-cross libelf-dev libssl-dev lz4 openssl python3 rsync xz-utils zstd \
    && rm -r /tmp/ca-certificates.deb /tmp/cas /tmp/cas.pem /var/lib/apt/lists/*
