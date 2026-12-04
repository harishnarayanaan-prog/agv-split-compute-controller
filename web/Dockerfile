FROM nginxinc/nginx-unprivileged:1.27-alpine@sha256:65e3e85dbaed8ba248841d9d58a899b6197106c23cb0ff1a132b7bfe0547e4c0

COPY nginx.conf /etc/nginx/conf.d/default.conf
COPY . /usr/share/nginx/html/

USER 101
EXPOSE 8080
HEALTHCHECK --interval=30s --timeout=3s --start-period=5s --retries=3 \
  CMD wget -qO- "http://127.0.0.1:${PORT:-8080}/" >/dev/null || exit 1
CMD ["sh", "-c", "PORT_NUM=${PORT:-8080}; case \"$PORT_NUM\" in ''|*[!0-9]*) exit 1 ;; esac; sed -i \"s/8080/${PORT_NUM}/g\" /etc/nginx/conf.d/default.conf && exec nginx -g 'daemon off;'"]
