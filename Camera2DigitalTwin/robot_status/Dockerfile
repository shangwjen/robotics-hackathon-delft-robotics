FROM python:3.11.18-slim-bookworm

WORKDIR /app
ENV PYTHONUNBUFFERED=1 PYTHONDONTWRITEBYTECODE=1
RUN python -m pip install --no-cache-dir websockets==15.0.1
COPY bridge.py test_bridge.py ./
RUN python -m unittest test_bridge

EXPOSE 8098
ENTRYPOINT ["python", "bridge.py"]
