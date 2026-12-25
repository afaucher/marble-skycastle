const {chromium}=require('playwright'),fs=require('fs');(async()=>{const b=await chromium.launch({args:['--use-gl=swiftshader','--enable-unsafe-swiftshader']}),W=+process.argv[2]||1000,p=await b.newPage({viewport:{width:W,height:900}});
p.on('pageerror',e=>console.log('ERR',e.message));const T='../view/package/';
await p.route('**/*',r=>{const u=r.request().url();if(u.endsWith('three.min.js'))return r.fulfill({path:T+'build/three.min.js'});if(u.endsWith('OrbitControls.js'))return r.fulfill({path:T+'examples/js/controls/OrbitControls.js'});if(u.startsWith('file:'))return r.continue();r.abort()});
await p.goto('file:///home/user/marble/style/index.html');await p.waitForSelector('canvas');
for(const i of process.argv.slice(3)){await p.evaluate(i=>go(+i),i);await p.waitForTimeout(300);if(W<600)await p.screenshot({path:`../style/m${i}.png`,fullPage:true});else await p.locator('#v').screenshot({path:`../style/s${i}.png`})}await b.close()})()
