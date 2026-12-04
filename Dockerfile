FROM nginxinc/nginx-unprivileged:1.27-alpine

COPY web/nginx.conf /etc/nginx/conf.d/default.conf
COPY web/ /usr/share/nginx/html/

EXPOSE 8080
HEALTHCHECK --interval=30s --timeout=3s --start-period=5s --retries=3 \
  CMD sh -c 'wget -qO- "http://127.0.0.1:${PORT:-8080}/" >/dev/null || exit 1'
CMD ["sh", "-c", "case \"${PORT:-8080}\" in *[!0-9]*|'') P=8080;; *) P=\"${PORT:-8080}\";; esac; sed -i \"s/8080/$P/g\" /etc/nginx/conf.d/default.conf && exec nginx -g 'daemon off;'"]
