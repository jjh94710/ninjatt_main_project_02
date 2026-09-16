FROM nvidia/cuda:12.8.1-cudnn-runtime-ubuntu22.04

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && \
    apt-get install -y \
    python3 \
    python3-pip \
    git \
    ffmpeg \
    libgl1 \
    libglib2.0-0

RUN python3 -m pip install \
    --upgrade \
    pip

RUN python3 -m pip install \
    torch==2.11.0 \
    torchvision==0.26.0 \
    --index-url \
    https://download.pytorch.org/whl/cu128

RUN python3 -m pip install \
    ultralytics \
    jupyterlab \
    matplotlib \
    pandas \
    pillow

WORKDIR /workspace

EXPOSE 8889

CMD ["jupyter", "lab", "--ip=0.0.0.0", "--port=8889", "--no-browser", "--allow-root"]
