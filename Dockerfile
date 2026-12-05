# Dex-Net 1.0 (ICRA 2016) replication image: Python 2.7 dex-net package with
# its era-matched Berkeley AUTOLAB dependencies (autolab_core, meshpy +
# meshrender/OSMesa, perception) plus SDFGen, Boost.NumPy and meshlabserver.
#
# Build:
#   docker build --progress=plain -t osrr/berkeleyautomation__dex-net:demo .
# Run the demo (headless, CPU only, ~ a few minutes):
#   docker run --rm --name osrr_dexnet osrr/berkeleyautomation__dex-net:demo
#   -> upstream unit tests (learning, grasping, database) + antipodal grasp
#      sampling and robust Ferrari-Canny quality on the bundled bar_clamp mesh
#      + correlated-reward MAB (CCBP Thompson sampling) grasp selection vs
#      uncorrelated Thompson sampling; ends with "[demo] RESULT: PASS|FAIL".
# Only the tests:   docker run --rm osrr/berkeleyautomation__dex-net:demo /opt/demo/run_tests.sh
# Only the MAB demo: docker run --rm osrr/berkeleyautomation__dex-net:demo python /opt/demo/mab_grasp_demo.py
# Ubuntu 16.04: Boost 1.58 still ships boost/python/numeric.hpp, which meshrender
# needs (removed in Boost 1.65 / Ubuntu 18.04).
FROM ubuntu:16.04

ENV DEBIAN_FRONTEND=noninteractive LANG=C.UTF-8 MPLBACKEND=Agg
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake git ca-certificates wget xvfb xauth \
      python2.7 python2.7-dev python-pip python-setuptools python-wheel \
      python-numpy python-scipy python-matplotlib python-sklearn python-skimage \
      python-h5py python-yaml python-ruamel.yaml \
      python-joblib python-setproctitle python-colorlog python-pil python-opencv \
      python-future python-networkx python-shapely python-rtree python-six \
      ipython libhdf5-dev \
      libboost-python-dev libosmesa6-dev freeglut3-dev libgl1-mesa-dev libglu1-mesa-dev libxi-dev libxmu-dev \
      meshlab \
    && rm -rf /var/lib/apt/lists/*

# pip packages not in apt (pinned to the last Python-2 compatible releases)
RUN python2 -m pip install --no-cache-dir 'pip==20.3.4' 'setuptools==44.1.1' 'wheel==0.37.1' \
 && python2 -m pip install --no-cache-dir \
      dill==0.3.1.1 cvxopt==1.2.5 multiprocess==0.70.9 pyhull==2015.2.1 trimesh==2.38.42 \
      scikit-video==1.1.11 pyserial==3.4 cycler==0.10.0 nose==1.3.7

# Boost.NumPy and SDFGen (same forks as upstream install.sh)
WORKDIR /opt/deps
RUN git clone https://github.com/jeffmahler/Boost.NumPy.git && cd Boost.NumPy && git checkout 3f4e56e \
    && mkdir build && cd build && cmake .. -DPYTHON_EXECUTABLE=/usr/bin/python2.7 && make -j"$(nproc)" && make install \
    && echo /usr/local/lib64 > /etc/ld.so.conf.d/boost_numpy.conf && ldconfig
RUN git clone https://github.com/jeffmahler/SDFGen.git && cd SDFGen && git checkout 2d76908 \
    && mkdir build && cd build && cmake .. && make -j"$(nproc)" && cp ../bin/SDFGen /usr/bin/

# Berkeley AUTOLAB modules at their last commits before dex-net HEAD (2019-01-16)
RUN git clone https://github.com/BerkeleyAutomation/autolab_core.git && cd autolab_core && git checkout acb9bf5 \
    && python2 -m pip install --no-cache-dir --no-deps -e .
RUN git clone https://github.com/BerkeleyAutomation/perception.git && cd perception && git checkout 283b4fa \
    && python2 -m pip install --no-cache-dir --no-deps -e .
# meshpy's Sdf3D (2017) builds its grid->sdf SimilarityTransform for the old
# autolab_core convention q = s*(R p + t); autolab_core 41b6a73 (2018-04) changed it
# to q = s*R p + t, which put every SDF point ~50 m off the object. Patch the
# translation for the new convention (t = origin instead of origin/resolution).
RUN git clone https://github.com/BerkeleyAutomation/meshpy.git && cd meshpy && git checkout 22ad5d8 \
    && sed -i 's#t_grid_sdf = self.origin / self.resolution#t_grid_sdf = self.origin#' meshpy/sdf.py \
    && grep -q 't_grid_sdf = self.origin$' meshpy/sdf.py \
    && sh install_meshrender.sh && ls -l meshpy/meshrender.so \
    && python2 -m pip install --no-cache-dir --no-deps -e .

# dex-net itself
COPY . /opt/dex-net
WORKDIR /opt/dex-net
RUN python2 -m pip install --no-cache-dir --no-deps -e . \
    && python2 -c "import dexnet, dexnet.grasping, dexnet.learning, dexnet.database, meshpy, meshpy.meshrender; print('dexnet import OK')"

COPY docker/demo /opt/demo
RUN chmod +x /opt/demo/*.sh
CMD ["/opt/demo/run_demo.sh"]
