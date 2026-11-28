FROM eclipse/zenoh:1.10.2@sha256:1885c59e7df9f38f73cc3ec0ba5b8efccb566b059a9ae3dd9c3095dcf760b86f
COPY zenoh-ts-1.10.2-x86_64-unknown-linux-musl-standalone.zip /tmp/remote-api.zip
RUN echo 'c61b2dee16d7f0d23c8a4e15b7e42996cc47f7103ff386e78e490950bea704e9  /tmp/remote-api.zip' | sha256sum -c - \
    && unzip -p /tmp/remote-api.zip zenoh-bridge-remote-api > /zenoh-bridge-remote-api \
    && chmod 755 /zenoh-bridge-remote-api \
    && rm /tmp/remote-api.zip
ENTRYPOINT ["/zenoh-bridge-remote-api"]
