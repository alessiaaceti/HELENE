#!/bin/bash
# full campaign; resumable (re-run the script to continue / repeat INVALID trials)
cd /home/user/HELENE/tools/validation
/tmp/sim-user/sim/run2.sh python3 harness.py --campaign campaign.json --out /tmp/sim-user/sim/results_full --only ${ONLY:-A,B,B2,C,D,E} >> /tmp/sim-user/sim/campaign.log 2>&1
echo FIN >> /tmp/sim-user/sim/campaign.log
