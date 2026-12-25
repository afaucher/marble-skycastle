# everything: castle, joints (no automatic corbels any more: overhangs are solved in the design), page
timeout 100 ~/venv/bin/python castle4.py > /tmp/x_c4.txt 2>&1; grep -E "Error|rror:|in ball|line " /tmp/x_c4.txt; cp ../style/castle.json ../style/castle_raw.json
~/venv/bin/python joints.py > /tmp/x_jt.txt 2>&1; tail -4 /tmp/x_jt.txt
