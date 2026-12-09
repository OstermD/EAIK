#### CPU-only, headless replication image for EAIK (RA-L 2025, "Automatic Geometric
#### Decomposition for Analytical Inverse Kinematics").
####
#### Ubuntu 22.04 (the paper's OS), Python 3.10. Builds EAIK from this source tree
#### (`pip install .`, pybind11 extension) and the C++ library + C++ unit/system tests
#### (CMake). Requires the git submodules CPP/external/ik-geo and CPP/external/eigen:
####   git clone --recurse-submodules ...   (or: git submodule update --init)
#### Baseline: Python Robotics Toolbox (numerical GN / LM solvers, as in the paper).
#### IKFast is NOT included (needs OpenRAVE + per-robot code generation).
####
#### Build (from the repository root; at most 3 compile jobs):
####   docker build --build-arg JOBS=3 -t osrr/ostermd__eaik:demo .
####
#### Run the full headless demo (C++ tests, Python examples, paper evaluation;
#### prints "[demo] RESULT: PASS|FAIL"):
####   docker run --rm --cpus=3 --name osrr_eaik osrr/ostermd__eaik:demo
#### Options (env vars, see docker/run_demo.sh):
####   -e N_POSES=5000  -e N_RANDOM_ROBOTS=10000  -e N_BASELINE=1000  -e SEED=0
#### Results (CSV/JSON) are written to /results inside the container (mount -v <dir>:/results).
FROM ubuntu:22.04

ARG DEBIAN_FRONTEND=noninteractive
ARG JOBS=3
RUN apt-get update && apt-get install -y --no-install-recommends \
        build-essential cmake git python3 python3-dev python3-pip python3-venv ca-certificates \
    && rm -rf /var/lib/apt/lists/*

# Python deps (pip/setuptools of Ubuntu 22.04 are too old for current sdists/pyproject builds)
RUN pip3 install --no-cache-dir --upgrade pip "setuptools>=69" wheel \
    && pip3 install --no-cache-dir "numpy<2" scipy "pybind11>=2.10" pybind11-stubgen \
        "urchin>=0.0.30" "roboticstoolbox-python==1.1.1" "spatialmath-python"

# IKFast baseline: generating IKFast solvers needs OpenRAVE and hours per robot (UR5: 55 min in the
# IK-Geo README), so we compile the solvers the IK-Geo authors generated and published
# (rpiRobotics/ik-geo @ a3a1675, ikfast/generated: ur5, spherical_bot, IRB_6640, three_parallel_bot).
COPY docker/ikfast_bench.cpp /opt/ikfast/ikfast_bench.cpp
ARG IKGEO_COMMIT=a3a1675e1f01ad6f8f15f2cc787fa01472082a11
RUN apt-get update && apt-get install -y --no-install-recommends curl liblapack-dev && rm -rf /var/lib/apt/lists/* \
    && mkdir -p /opt/ikfast && cd /opt/ikfast \
    && for f in ikfast.h ur5.cpp spherical_bot.cpp IRB_6640.cpp three_parallel_bot.cpp; do \
         curl -fsSL -o $f https://raw.githubusercontent.com/rpiRobotics/ik-geo/${IKGEO_COMMIT}/ikfast/generated/$f; done \
    && printf '%s\n' ur5 spherical_bot IRB_6640 three_parallel_bot | xargs -P ${JOBS} -I{} \
         sh -c 'g++ -O2 -DIKFAST_NO_MAIN -I/opt/ikfast -include /opt/ikfast/{}.cpp /opt/ikfast/ikfast_bench.cpp -llapack -o /opt/ikfast/{} || echo "IKFast {} did not compile"' \
    && ls -la /opt/ikfast

COPY . /opt/EAIK
WORKDIR /opt/EAIK

# Fail early when submodules were not checked out
RUN test -f CPP/external/eigen/Eigen/Dense && test -f CPP/external/ik-geo/cpp/subproblems/sp.cpp

# Install the bundled Eigen (submodule) so the C++ build and the Python extension use the same Eigen
RUN cmake -S CPP/external/eigen -B /tmp/eigen-build -DCMAKE_INSTALL_PREFIX=/opt/eigen \
        -DEIGEN_BUILD_TESTING=OFF -DBUILD_TESTING=OFF -DEIGEN_BUILD_DOC=OFF -DEIGEN_BUILD_BLAS=OFF -DEIGEN_BUILD_LAPACK=OFF >/dev/null \
    && cmake --install /tmp/eigen-build >/dev/null && rm -rf /tmp/eigen-build

# C++ library + tests (Release, -O3). The ik-geo SUBPROBLEMS target does not link Eigen and
# expects <Eigen/Dense> on the default include path -> provide it via CPLUS_INCLUDE_PATH.
ENV CPLUS_INCLUDE_PATH=/opt/eigen/include/eigen3
RUN cmake -S CPP/Tests -B /opt/eaik_cpp_build -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH=/opt/eigen \
    && cmake --build /opt/eaik_cpp_build -j${JOBS}

# Python package from source (not the PyPI wheel)
RUN MAX_JOBS=${JOBS} pip3 install --no-cache-dir --no-build-isolation -v . 2>&1 | tail -5 \
    && cd / && python3 -c "import eaik, eaik.pybindings.EAIK as E; print('eaik from', eaik.__file__)"

ENV OMP_NUM_THREADS=1 OPENBLAS_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONUNBUFFERED=1
RUN mkdir -p /results
CMD ["bash", "/opt/EAIK/docker/run_demo.sh"]
