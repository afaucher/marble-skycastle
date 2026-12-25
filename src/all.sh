# everything: castle, corbels, joints, page
timeout 90 ~/venv/bin/python castle4.py > /tmp/c4.txt 2>&1; grep -E "Error|rror:|in ball|keep corbel|line " /tmp/c4.txt; cp ../style/castle.json ../style/castle_raw.json
(for w in back middle front; do timeout 110 ~/venv/bin/python selfsup.py $w > /tmp/ss_$w.txt 2>&1 & done; wait); grep -h over /tmp/ss_*.txt; ~/venv/bin/python addcorbels.py; cp ../style/castle.json ../style/castle_corb.json; ~/venv/bin/python joints.py > /tmp/jt.txt 2>&1; tail -4 /tmp/jt.txt
