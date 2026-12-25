"""stop castle4 right after the wheel house and keep its pieces for quick looks"""
s=open('castle4.py').read(); i=s.index("# tipping tower: forks for the dowels"); exec(compile(s[:i],'castle4a','exec'))
