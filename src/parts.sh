# castle -> corbels -> page -> all checks, independent ones side by side
timeout 90 ~/venv/bin/python castle4.py > /tmp/c4.txt 2>&1; grep -E "rror:" /tmp/c4.txt; cp ../style/castle.json ../style/castle_raw.json
for w in back middle front; do timeout 110 ~/venv/bin/python selfsup.py $w > /tmp/ss_$w.txt 2>&1 & done; wait; ~/venv/bin/python addcorbels.py; ~/venv/bin/python build_real.py
