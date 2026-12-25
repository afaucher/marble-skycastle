i=0; for c in "$@"; do i=$((i+1)); sed "s/T.view(+k)/T.view(0);T.cam($c)/; s#'R'#'S$i'#; s#/R#/S${i}_#" real_shot.js > /tmp/s$i.js; cp /tmp/s$i.js s_$i.js; timeout 55 node s_$i.js 1200 0,0 >/dev/null & [ $((i%3)) = 0 ] && wait; done; wait; rm -f s_*.js
cd ../style; ~/venv/bin/python - <<'P'
from PIL import Image
import glob
I=[Image.open(f).convert('RGB') for f in sorted(glob.glob('S[0-9]_*.png'))]; I=[m.crop((0,56,1200,715)) for m in I]; w,h=I[0].size; n=len(I); o=Image.new('RGB',(2*w,(n+1)//2*h)); [o.paste(m,(i%2*w,i//2*h)) for i,m in enumerate(I)]; o.resize((1600,int(1600*o.size[1]/o.size[0]))).save('sheet.png')
P
