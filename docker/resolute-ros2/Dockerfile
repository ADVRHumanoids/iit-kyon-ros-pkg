FROM hhcmhub/xbot2-resolute-dev

SHELL ["/bin/bash", "-c"]

# Install headless display support
USER root
RUN apt-get update && apt-get install -y xvfb nlohmann-json3-dev libglfw3-dev ros-lyrical-ros-gz && rm -rf /var/lib/apt/lists/*

USER user
WORKDIR /home/user

# Pre-build all dependencies.
# This layer is cached in the registry and only rebuilt when this block changes.
# Credentials are injected via --secret and never stored in the image.
RUN --mount=type=secret,id=gh_token,uid=1000 \
    source ~/env/bin/activate && \
    source /opt/xbot/setup.sh && \
    export HHCM_FOREST_CLONE_DEFAULT_PROTO=https && \
    GH_TOKEN=$(cat /run/secrets/gh_token) && \
    git config --global url."https://x-access-token:${GH_TOKEN}@github.com/".insteadOf "https://github.com/" && \
    mkdir -p ~/test_ws && cd ~/test_ws && \
    forest init && \
    source /opt/ros/lyrical/setup.bash && source setup.bash && \
    forest add-recipes https://github.com/advrhumanoids/multidof_recipes.git -t ros2 && \
    (cd recipes/multidof_recipes && git pull origin ros2) && \
    forest grow xbot2_mujoco --clone-depth 1 -j4 && \
    forest grow iit-kyon-ros-pkg \
