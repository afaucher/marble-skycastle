# rebuild, then list and draw what still hangs free
timeout 100 ~/venv/bin/python castle4.py > /tmp/x4.txt 2>&1 || { tail -5 /tmp/x4.txt; exit 1; }
grep -E "brackets|bracket:|corbel:|foot by|wheel house pieces|in ball|where:|^   piece" /tmp/x4.txt | cut -c1-260; cp ../style/castle.json ../style/castle_raw.json
(for w in back middle front; do timeout 80 ~/venv/bin/python needsup.py $w ALL > /tmp/n_$w.txt 2>&1 & done; wait); ~/venv/bin/python needmap.py
(~/venv/bin/python spotzoom.py & ~/venv/bin/python whsec.py & [ -f /tmp/z.py ] && ~/venv/bin/python /tmp/z.py >/dev/null 2>&1 & wait)
