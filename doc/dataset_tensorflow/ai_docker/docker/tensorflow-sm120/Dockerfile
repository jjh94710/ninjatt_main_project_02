FROM nvidia/cuda:12.8.1-cudnn-devel-ubuntu22.04

ENV DEBIAN_FRONTEND=noninteractive

ENV CUDA_HOME=/usr/local/cuda
ENV PATH=/usr/local/cuda/bin:${PATH}

RUN apt-get update && \
    apt-get install -y \
    build-essential \
    ca-certificates \
    curl \
    git \
    gnupg \
    python3 \
    python3-dev \
    python3-pip \
    unzip \
    wget \
    zip

RUN curl -fsSL \
    https://apt.llvm.org/llvm-snapshot.gpg.key \
    | gpg --dearmor \
    -o /usr/share/keyrings/llvm.gpg

RUN echo \
    "deb [signed-by=/usr/share/keyrings/llvm.gpg] \
    http://apt.llvm.org/jammy/ \
    llvm-toolchain-jammy-22 main" \
    > /etc/apt/sources.list.d/llvm.list

RUN apt-get update && \
    apt-get install -y \
    clang-22 \
    lld-22

RUN ln -sf \
    /usr/bin/clang-22 \
    /usr/local/bin/clang

RUN ln -sf \
    /usr/bin/clang++-22 \
    /usr/local/bin/clang++

RUN wget \
    https://github.com/bazelbuild/bazelisk/releases/download/v1.29.0/bazelisk-linux-amd64 \
    -O /usr/local/bin/bazel

RUN chmod +x \
    /usr/local/bin/bazel

RUN python3 -m pip install \
    --upgrade \
    pip \
    setuptools \
    wheel \
    numpy

WORKDIR /opt

RUN git clone \
    https://github.com/tensorflow/tensorflow.git

WORKDIR /opt/tensorflow

RUN git checkout 85ce1cf

ENV PYTHON_BIN_PATH=/usr/bin/python3
ENV USE_DEFAULT_PYTHON_LIB_PATH=1

ENV TF_NEED_CUDA=1
ENV TF_NEED_ROCM=0

ENV TF_CUDA_CLANG=1
ENV TF_NEED_CLANG=1

ENV CC=/usr/bin/clang-22
ENV CXX=/usr/bin/clang++-22

ENV HERMETIC_CUDA_VERSION=12.8.1
ENV HERMETIC_CUDNN_VERSION=9.8.0

ENV HERMETIC_CUDA_COMPUTE_CAPABILITIES=compute_120

RUN python3 configure.py

RUN bazel build \
    //tensorflow/tools/pip_package:wheel \
    --repo_env=USE_PYWRAP_RULES=1 \
    --repo_env=WHEEL_NAME=tensorflow \
    --repo_env=HERMETIC_CUDA_COMPUTE_CAPABILITIES=sm_120 \
    --config=cuda_nvcc \
    --config=cuda_wheel \
    --config=opt \
    --jobs=2 \
    --local_ram_resources=6144 \
    --verbose_failures

RUN python3 -m pip install \
    bazel-bin/tensorflow/tools/pip_package/wheel_house/*.whl

RUN python3 -m pip install \
    opencv-python-headless \
    matplotlib \
    pillow \
    tqdm \
    pandas \
    jupyterlab \
    ipykernel

WORKDIR /workspace

EXPOSE 8888

CMD ["jupyter", "lab", "--ip=0.0.0.0", "--port=8888", "--no-browser", "--allow-root"]
