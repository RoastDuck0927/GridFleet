"""Verify no-sample report displays missing values using a real empty run."""
import os,time
from playwright.sync_api import sync_playwright
base=os.environ.get('GRIDFLEET_BASE_URL')
if not base or os.environ.get('GRIDFLEET_ALLOW_TEST_RUNS')!='1':raise SystemExit('Use an isolated service and set GRIDFLEET_ALLOW_TEST_RUNS=1')
with sync_playwright() as p:
 b=p.chromium.launch(headless=True,args=['--enable-webgl','--ignore-gpu-blocklist']);page=b.new_page();errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
 warehouse=page.request.get(base+'/api/maps/default').json();created=page.request.post(base+'/api/runs',data={'map':warehouse,'workload':{'initial':[],'inbound':[],'outbound':[]},'config':{'robot_count':1,'seed':1}});assert created.ok,created.text();run=created.json()['runId']
 for command in ('headless','start'):
  response=page.request.post(base+f'/api/runs/{run}/commands',data={'commandId':command,'command':command});assert response.ok,response.text()
 deadline=time.monotonic()+20
 while time.monotonic()<deadline:
  response=page.request.get(base+f'/api/runs/{run}/report')
  if response.ok:break
  time.sleep(.2)
 assert response.ok and response.json()['status']['cargo']['planned_outbound']==0
 page.goto(base,wait_until='networkidle');page.get_by_role('button',name=run[:8]).click();panel=page.locator('.report-panel');panel.get_by_text('运行统计').wait_for(timeout=15000)
 cards=panel.locator('.report-metrics > div');assert cards.nth(0).locator('strong').inner_text()=='—';assert cards.nth(0).locator('small').last.inner_text()=='0 / 0'
 assert cards.nth(2).locator('strong').inner_text().startswith('— / —');panel.get_by_text('没有出库计划').wait_for();assert not errors,errors
 print('real empty run: zero denominator and no samples displayed as unavailable; errors',errors);b.close()
