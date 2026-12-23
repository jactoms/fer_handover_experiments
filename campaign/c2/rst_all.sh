#!/bin/bash
# The estimator reset after a gap: gap at 0.2 and 0.1, without exit_stop_distance, inside, normal
C="bash $HOME/data/fer_handover_experiments/results/mujoco/c2/c2.sh"
VARIANTS=rst_on $C gap; VARIANTS=rst_on $C gap01; VARIANTS=rst_off $C gap
VARIANTS="on rst_on" $C inside; VARIANTS=rst_on $C normal
