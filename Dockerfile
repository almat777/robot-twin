# syntax=docker/dockerfile:1
FROM python:3.12-slim

ENV PYTHONUNBUFFERED=1 \
    PYTHONDONTWRITEBYTECODE=1

WORKDIR /srv

COPY requirements.txt .
# HTTPS verification is never switched off. Three ways to get the libraries, first match wins:
#   1. wheels/*.whl exist       -> install offline from that folder (see wheels/README.md);
#      this is the way on a PC behind a TLS-inspecting firewall whose root certificate is unknown.
#   2. certs/corp-ca.pem exists -> pip trusts that root certificate in addition to the usual ones.
#   3. otherwise                -> plain pip install from PyPI.
RUN --mount=type=bind,source=wheels,target=/wheels \
    --mount=type=bind,source=certs,target=/certs \
    if ls /wheels/*.whl >/dev/null 2>&1; then \
        pip install --no-cache-dir --disable-pip-version-check --no-index --find-links /wheels -r requirements.txt; \
    elif [ -f /certs/corp-ca.pem ]; then \
        cat "$(python -c 'import pip._vendor.certifi as c; print(c.where())')" /certs/corp-ca.pem > /tmp/ca-bundle.pem \
        && pip install --no-cache-dir --disable-pip-version-check --cert /tmp/ca-bundle.pem -r requirements.txt \
        && rm /tmp/ca-bundle.pem; \
    else \
        pip install --no-cache-dir --disable-pip-version-check -r requirements.txt; \
    fi

COPY app ./app
COPY tools ./tools
COPY frontend ./frontend

EXPOSE 8090
CMD ["uvicorn", "app.main:app", "--host", "0.0.0.0", "--port", "8090"]
