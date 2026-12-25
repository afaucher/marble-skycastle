s=open('style_page.html').read(); open('../style/index.html','w').write(s.replace('__DATA__',open('../style/scene.json').read()))
