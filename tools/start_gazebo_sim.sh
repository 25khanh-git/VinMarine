#!/bin/bash
# ArduSub SITL with Gazebo physics + 3D view, in one tmux window.
#
#   start_gazebo_sim.sh           drive with the keyboard (teleop), arm in the bottom-left pane
#   start_gazebo_sim.sh mission   run mission_basic automatically
#   start_gazebo_sim.sh gate      run mission_gate (fake camera sees the gate in rov_pool.sdf)
#   start_gazebo_sim.sh calibrate measure speed_per_stick (prints it at the end)
#
# On WSL, if the Gazebo window is black or crashes, try:  GZ_RENDER=ogre start_gazebo_sim.sh
MODE=${1:-teleop}
GZ_RENDER=${GZ_RENDER:-ogre2}
SESSION=rov_gz
WS=~/ros2_ws

RES="export GZ_SIM_RESOURCE_PATH=$WS/install/rov_bringup/share/rov_bringup/models:$HOME/bluerov2_gz/models:$WS/install/rov_bringup/share/rov_bringup/worlds; \
export GZ_SIM_SYSTEM_PLUGIN_PATH=$HOME/ardupilot_gazebo/build"
WORLD=$WS/install/rov_bringup/share/rov_bringup/worlds/rov_pool.sdf
ROS="deactivate 2>/dev/null; source $WS/install/setup.bash"

tmux kill-session -t $SESSION 2>/dev/null
tmux new-session -d -s $SESSION
tmux set -t $SESSION mouse on

# Pane 0 (top-left): Gazebo, starts running (-r) and waits for ArduSub on UDP 9002
tmux send-keys -t $SESSION "$RES; gz sim -v 3 -r --render-engine $GZ_RENDER $WORLD" C-m

# Pane 1 (top-right): ArduSub SITL using Gazebo as the physics model (JSON)
tmux split-window -h -t $SESSION
tmux send-keys -t $SESSION "source ~/venv-ardupilot/bin/activate && cd ~/ardupilot/ArduSub && sleep 8 && \
../Tools/autotest/sim_vehicle.py -v ArduSub -f vectored_6dof --model JSON -L RATBeach --console \
--out=udp:127.0.0.1:14551 -N" C-m

# Pane 2 (bottom-right): MAVROS + bridge (+ mission)
tmux split-window -v -t $SESSION
if [ "$MODE" = "mission" ]; then
  # Wait for SITL + EKF to be ready to arm, then run the whole mission
  tmux send-keys -t $SESSION "$ROS && sleep 40 && ros2 launch rov_bringup mission.launch.py" C-m
elif [ "$MODE" = "gate" ]; then
  tmux send-keys -t $SESSION "$ROS && sleep 40 && ros2 launch rov_bringup sim_gate.launch.py" C-m
elif [ "$MODE" = "calibrate" ]; then
  tmux send-keys -t $SESSION "$ROS && sleep 40 && ros2 launch rov_bringup calibrate_speed.launch.py" C-m
else
  tmux send-keys -t $SESSION "$ROS && sleep 25 && ros2 launch rov_bringup sim.launch.py" C-m
fi

# Pane 3 (bottom-left)
tmux select-pane -t $SESSION:0.0
tmux split-window -v -t $SESSION
if [ "$MODE" = "calibrate" ]; then
  tmux send-keys -t $SESSION "$ROS" C-m
elif [ "$MODE" = "gate" ]; then
  tmux send-keys -t $SESSION "$ROS && sleep 50 && ros2 topic echo /front/gate/target" C-m
elif [ "$MODE" = "mission" ]; then
  tmux send-keys -t $SESSION "$ROS && sleep 45 && ros2 run rqt_plot rqt_plot /mavros/vfr_hud/altitude /mavros/vfr_hud/heading" C-m
else
  tmux send-keys -t $SESSION "$ROS && sleep 30 && ros2 run teleop_twist_keyboard teleop_twist_keyboard" C-m
  tmux split-window -h -t $SESSION
  tmux send-keys -t $SESSION "$ROS" C-m
  tmux send-keys -t $SESSION "ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool \"{value: true}\""
fi

tmux attach -t $SESSION
