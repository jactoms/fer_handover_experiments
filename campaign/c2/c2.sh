#!/bin/bash
# VARIANTS="rst_on rst_off": with the estimator reset after a gap, exit_stop_distance 0.05 / 0
#   bash c2.sh inside    N1, gap during the reach, the hand returns inside the workspace
# C2 fix in MuJoCo, setting D, robot parameters, one simulation at a time; finished runs are skipped.
#   bash c2.sh gap       W1 with a gap, fix off and on, 3 seeds each (6 runs, about 6 min)
#   bash c2.sh gap01     the same at speed 0.1: the arm is further from the goal (6 runs, about 4 min)
#   bash c2.sh normal    W1, N4, W2, C5 without a gap, off and on, 2 seeds each (16 runs, about 16 min)
source /tmp/env.sh; source ~/exp/ros2_ws/install/setup.bash; cd ~/exp
export FASTRTPS_DEFAULT_PROFILES_FILE=~/exp/campaign/fast_dds_udp.xml CLEAN_SHM=1 MAX_LOAD=8
export FER_SIM_DAMPING=0,3.4,1.7,2.4,0.7,0,0 FER_SIM_FRICTION=0.78,0.51,0.64,0.97,0.67,0.3,0.55
O=~/data/fer_handover_experiments/results/mujoco/c2
A="speed_scaling:=0.2 use_rviz:=false motion_server_params_file:=$O/motion_real.yaml"
printf 'N1_reach_present 0.7 0.4\n' > /tmp/c2_inside.txt
printf 'W1_abort\nN4_present_turn\nW2_pull_back\nC5_curved_cross\n' > /tmp/c2_normal.txt
ros2 daemon stop >/dev/null 2>&1; bash /tmp/stopsim.sh >/dev/null || exit 1; rm -f /dev/shm/fastrtps_* /dev/shm/sem.fastrtps_*
for n in ${VARIANTS:-off on}; do
  bash /tmp/stopsim.sh >/dev/null || exit 1
  case ${1:-} in
    gap) SEEDS="${SEEDS:-1 2 3}" bash campaign/hand_gap.sh $n campaign/lists/gap.txt $O $A handover_params_file:=$O/handover_$n.yaml;;
    gap01) SEEDS="${SEEDS:-1 2 3}" bash campaign/hand_gap.sh ${n}v01 campaign/lists/gap.txt $O ${A/scaling:=0.2/scaling:=0.1} handover_params_file:=$O/handover_$n.yaml;;
    inside) SEEDS="${SEEDS:-1 2}" bash campaign/hand_gap.sh $n /tmp/c2_inside.txt $O $A handover_params_file:=$O/handover_$n.yaml;;
    normal) SEEDS="${SEEDS:-1 2}" bash campaign/run.sh $n /tmp/c2_normal.txt $O $A faults:=false handover_params_file:=$O/handover_$n.yaml </dev/null;;
    *) echo "usage: c2.sh gap|gap01|normal"; exit 2;;
  esac
done
bash /tmp/stopsim.sh
