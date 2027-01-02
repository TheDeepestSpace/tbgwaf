# tbgwaf infrastructure dashboard (docs/dashboard.md). Build from this directory.
FROM docker.io/node:22-bookworm-slim
# ssh-keygen verifies the owner's signature that unlocks passkey enrollment.
RUN apt-get update && apt-get install -y --no-install-recommends openssh-client && rm -rf /var/lib/apt/lists/*
WORKDIR /opt/dashboard
COPY *.mjs ./
COPY public ./public
ENV NODE_ENV=production PORT=8080
EXPOSE 8080
CMD ["node", "server.mjs"]
