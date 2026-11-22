#!/bin/bash
# Start the whole ArduSub simulation in one tmux window (4 panes)
SESSION=rov_sim
tmux kill-session -t $SESSION 2>/dev/null

tmux new-session -d -s $SESSION
tmux set -t $SESSION mouse on

# Top-left: SITL (needs the ArduPilot venv)
tmux send-keys -t $SESSION "source ~/venv-ardupilot/bin/activate && cd ~/ardupilot/ArduSub && ../Tools/autotest/sim_vehicle.py -v ArduSub -f vectored_6dof -L RATBeach --console --out=udp:127.0.0.1:14551 -N" C-m

# Top-right: MAVROS + bridge (starts after SITL is up)
tmux split-window -h -t $SESSION
tmux send-keys -t $SESSION "deactivate 2>/dev/null; source ~/ros2_ws/install/setup.bash && sleep 15 && ros2 launch rov_bringup sim.launch.py" C-m

# Bottom-right: keyboard teleop
tmux split-window -v -t $SESSION
tmux send-keys -t $SESSION "deactivate 2>/dev/null; source ~/ros2_ws/install/setup.bash && sleep 25 && ros2 run teleop_twist_keyboard teleop_twist_keyboard" C-m

# Bottom-left: command pane, arm command typed but NOT run
tmux select-pane -t $SESSION:0.0
tmux split-window -v -t $SESSION
tmux send-keys -t $SESSION "deactivate 2>/dev/null; source ~/ros2_ws/install/setup.bash" C-m
tmux send-keys -t $SESSION "ros2 service call /mavros/cmd/arming mavros_msgs/srv/CommandBool \"{value: true}\""

tmux attach -t $SESSION