"""geo.bin with changed arm stops: variant.py out rest tip [damping]"""
import sys,struct,numpy as np
def make(out,rest,tip,damp=300.,src='geo.bin'):
    b=bytearray(open(src,'rb').read()); i=0
    while i<len(b):
        ty,n=struct.unpack('<ii',b[i:i+8])
        if ty==3: p=np.frombuffer(b[i+8:i+136],'<f8').copy(); p[11]=damp; p[12],p[13]=np.radians(rest),np.radians(tip); b[i+8:i+136]=p.tobytes()
        i+=136+72*n
    open(out,'wb').write(b)
