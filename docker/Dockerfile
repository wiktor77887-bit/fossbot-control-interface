FROM ros2_fossbot_edu

RUN python3 -m pip install --break-system-packages --ignore-installed mediapipe

RUN mkdir -p /fossbot_ros2/ws_fossbot/models \
    && wget -q -O /fossbot_ros2/ws_fossbot/models/hand_landmarker.task \
       https://storage.googleapis.com/mediapipe-models/hand_landmarker/hand_landmarker/float16/1/hand_landmarker.task

WORKDIR /interface_ws
COPY fossbot_control_interface src/fossbot_control_interface
RUN . /opt/ros/jazzy/setup.sh && colcon build