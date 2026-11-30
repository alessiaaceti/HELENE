#!/bin/bash
V=/home/alessia/HELENE-force-insertion/validation_sim_sensor
cleanup(){ pkill -9 -f "[i]gn gazebo"; pkill -9 -f "[r]obot_state_publisher"; pkill -9 -f "[p]arameter_bridge"; pkill -9 -f "[s]afety_gate_node"; pkill -9 -f "[m]ove_group"; pkill -9 -f "[s]ervo_node_main"; pkill -9 -f "[c]ontroller_helene/lib"; sleep 3; }
run(){ cleanup; $V/tools/run_env.sh --campaign $V/tools/campaign.json --out $V/$1 "${@:2}" > $V/$1.log 2>&1; echo "$1 done" >> $V/pipeline.log; }
run results_E1to5 --ids E1,E2,E3,E4,E5
run results_A --ids A_
run results_full_simsensor --launch-extra sim_sensor:=true
cleanup; echo PIPELINE_DONE >> $V/pipeline.log
