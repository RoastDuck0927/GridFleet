"""Render and navigate a validated real 100x100 map, without simulated metrics."""
import json,os,time
from playwright.sync_api import sync_playwright
base=os.environ['GRIDFLEET_BASE_URL'];rows=cols=100
grid=[['A' if r in (0,rows-1) or c in (0,cols-1) or r%5==0 or c%5==0 else 'S' for c in range(cols)] for r in range(rows)]
grid[0][0]='I';grid[0][-1]='O';grid[-1][0]='C'
warehouse={'schemaVersion':1,'rows':rows,'cols':cols,'cellSizeMeters':1,'grid':[''.join(row) for row in grid],
 'facilities':[{'id':'in','row':0,'col':0,'type':'INBOUND'},{'id':'out','row':0,'col':cols-1,'type':'OUTBOUND'},{'id':'charge','row':rows-1,'col':0,'type':'CHARGING'}]}
with sync_playwright() as p:
 browser=p.chromium.launch(headless=True,args=['--enable-webgl','--ignore-gpu-blocklist']);page=browser.new_page(viewport={'width':1440,'height':960});errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
 page.goto(base,wait_until='networkidle');start=time.monotonic()
 page.locator('input[type=file]').first.set_input_files({'name':'100x100.json','mimeType':'application/json','buffer':json.dumps(warehouse).encode()});page.get_by_text('地图已校验。').wait_for(timeout=30000)
 page.locator('canvas').wait_for(timeout=30000);page.wait_for_timeout(1000);page.screenshot(path='/tmp/gridfleet-100x100-3d.png')
 page.get_by_role('button',name='俯视').click();page.locator('svg.map-2d').wait_for();assert page.locator('svg.map-2d > rect').count()==10001
 assert not page.evaluate('document.documentElement.scrollWidth > innerWidth');assert not errors,errors
 print('validated 100x100 map rendered in 3D and 2D; grid cells',10000,'elapsed seconds',round(time.monotonic()-start,2),'browser errors',errors);browser.close()
