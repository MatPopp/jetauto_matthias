#!/bin/zsh
# Starts only what the arm needs: board driver, servo controller, camera. No wheels, no lidar, and nothing moves by itself.
#     tools/arm_only.sh start | stop
# Outputs: /tmp/jetauto_arm_only/*.log
cd ${0:h}/..
D=/tmp/jetauto_arm_only; mkdir -p $D
typeset -A PARTS=(driver "ros_robot_controller ros_robot_controller.launch.py" servos "servo_controller servo_controller.launch.py"
                  camera "peripherals depth_camera.launch.py")
running() { pgrep -f "/lib/(ros_robot_controller|servo_controller)/|jetauto_panel" }

case $1 in
start)
    if [ -n "$(running)" ]; then
        echo "The board driver, the servo controller or the panel already runs. Two of them would both command the arm. End this first:"
        ps -o pid=,args= -p ${(j:,:)${(f)"$(running)"}} | cut -c1-150; exit 1
    fi
    source ~/.zshrc >/dev/null 2>&1
    rm -f $D/*.pid(N)
    for part in ${(k)PARTS}; do
        setsid ros2 launch ${=PARTS[$part]} > $D/$part.log 2>&1 < /dev/null &       # a process group of its own, its children stay in it
        echo $! > $D/$part.pid
    done
    for i in {1..30}; do sleep 1; [ -n "$(running)" ] && break; done
    sleep 8                                                                           # the camera takes this long
    for part in ${(k)PARTS}; do
        kill -0 -$(<$D/$part.pid) 2>/dev/null && echo "$part runs" || { echo "$part has ended:"; tail -5 $D/$part.log; }
    done;;
stop)                       # "ros2 launch" can end without its children, so the whole group is ended, and looked at again
    files=($D/*.pid(N)); [ $#files = 0 ] && { echo "Nothing was started with this script"; exit }
    for signal in INT TERM KILL; do
        for f in $files; do kill -$signal -$(<$f) 2>/dev/null; done
        for i in {1..5}; do
            left=(); for f in $files; do kill -0 -$(<$f) 2>/dev/null && left+=(${f:t:r}); done
            [ $#left = 0 ] && break 2; sleep 1
        done
    done
    [ $#left = 0 ] && { rm -f $files; echo "All ended" } || echo "Still there: $left";;
*)  sed -n 2,4p $0; exit 1;;
esac
