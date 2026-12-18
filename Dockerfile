# CoFlyers (IROS 2023) prototype simulator on GNU Octave -- headless demo.
#
# The prototype simulator (rapid prototyping, batch processing) is MATLAB
# code; this image runs it unmodified on GNU Octave 11 with a small
# compatibility layer in docker/octave/compat (Octave port of the XML
# parameter reader, vectorised vecnorm, pagemtimes/heaviside/stlread/datetime
# stand-ins). Simulink, the GUIs (.mlapp), auto-tuning (Global Optimization
# Toolbox) and the ROS/PX4/Tello/Crazyswarm verification system are not run.
#
# Build:  docker build -t osrr/micros-uav__coflyers:demo .
# Run:    docker run --rm --cpus=3 osrr/micros-uav__coflyers:demo
#         (prints "[demo] RESULT: PASS"; about 10 minutes on 3 CPU cores)
# Options (docker run -e ...):
#   COFLYERS_T_RP=20         simulated seconds of the rapid-prototyping run
#   COFLYERS_T_BP=40         simulated seconds of each batch-processing run
#   COFLYERS_ALL_CONFIGS=1   also simulate every bundled XML scenario for 2 s
#   COFLYERS_OUT=/out        where batch_processing.csv is written (mount it)
FROM gnuoctave/octave:11.1.0

# Octave statistics package (pdist, normrnd); downloaded with curl because
# "pkg install -forge" times out on the GitHub redirect.
RUN curl -fsSL -o /tmp/datatypes.tar.gz \
        https://github.com/pr0m1th3as/datatypes/releases/download/release-1.6.3/datatypes-1.6.3.tar.gz \
 && curl -fsSL -o /tmp/statistics.tar.gz \
        https://github.com/gnu-octave/statistics/releases/download/release-2.1.4/statistics-2.1.4.tar.gz \
 && MAKEFLAGS=-j3 octave-cli --eval 'pkg install -global /tmp/datatypes.tar.gz; pkg install -global /tmp/statistics.tar.gz' \
 && rm -f /tmp/datatypes.tar.gz /tmp/statistics.tar.gz

RUN useradd -m -u 1000 -s /bin/bash coflyers 2>/dev/null || useradd -m -s /bin/bash coflyers

COPY --chown=coflyers:coflyers matlab_simulink_ws /opt/CoFlyers/matlab_simulink_ws
COPY --chown=coflyers:coflyers docker /opt/CoFlyers/docker

# Pristine copy of the MATLAB-generated parameter files (demo check 1) and an
# Octave-parsable copy of the Couzin2002 module ("do" is an Octave keyword).
RUN cp -r /opt/CoFlyers/matlab_simulink_ws/Prototype_Simulator /opt/coflyers-pristine \
 && mkdir -p /opt/coflyers-overlay \
 && sed -E 's/\bdo\b/d_o/g' \
        /opt/CoFlyers/matlab_simulink_ws/Prototype_Simulator/lower_layers/swarm_module/Couzin2002_module/Couzin2002_module_generate_desire.m \
        > /opt/coflyers-overlay/Couzin2002_module_generate_desire.m \
 && chmod +x /opt/CoFlyers/docker/run_demo.sh

ENV COFLYERS_ROOT=/opt/CoFlyers/matlab_simulink_ws/Prototype_Simulator \
    COFLYERS_PRISTINE=/opt/coflyers-pristine \
    COFLYERS_OVERLAY=/opt/coflyers-overlay

USER coflyers
WORKDIR /home/coflyers
CMD ["/opt/CoFlyers/docker/run_demo.sh"]
