"""Exercise actual scenario persistence and rerun against an isolated service."""
import base64,json,os,time
from playwright.sync_api import sync_playwright
base=os.environ.get('GRIDFLEET_BASE_URL')
if not base or os.environ.get('GRIDFLEET_ALLOW_TEST_RUNS')!='1':raise SystemExit('Use an isolated service and set GRIDFLEET_ALLOW_TEST_RUNS=1')
warehouse={'schemaVersion':1,'rows':5,'cols':7,'cellSizeMeters':1,'grid':['IAAAAAO','ASSSSSA','AAAAAAA','ASSSSSA','IAACAAO'],'facilities':[{'id':'in1','row':0,'col':0,'type':'INBOUND'},{'id':'in2','row':4,'col':0,'type':'INBOUND'},{'id':'out1','row':0,'col':6,'type':'OUTBOUND'},{'id':'out2','row':4,'col':6,'type':'OUTBOUND'},{'id':'ch','row':4,'col':3,'type':'CHARGING'}]}
with sync_playwright() as p:
 browser=p.chromium.launch(headless=True,args=['--enable-webgl','--ignore-gpu-blocklist']);page=browser.new_page(viewport={'width':1440,'height':960});errors=[];page.on('pageerror',lambda e:errors.append(str(e)))
 page.goto(base,wait_until='networkidle');page.locator('input[type=file]').first.set_input_files({'name':'map.json','mimeType':'application/json','buffer':json.dumps(warehouse).encode()});page.get_by_text('地图已校验。').wait_for()
 generated=page.request.post(base+'/api/workloads/generate',data={'map':warehouse,'options':{'seed':1,'initial_count':1,'inbound_count':1}}).json()
 page.locator('input[type=file]').nth(1).set_input_files({'name':'work.xlsx','mimeType':'application/vnd.openxmlformats-officedocument.spreadsheetml.sheet','buffer':base64.b64decode(generated['workbookBase64'])});page.get_by_text('工作计划校验通过。').wait_for()
 page.get_by_label('车辆数量').fill('2');page.get_by_label('随机种子').fill('1');page.get_by_label('任务分配策略').select_option('nearest')
 page.get_by_text('高级仿真参数（JSON）').click();page.get_by_label('高级仿真参数',exact=True).fill('{"max_speed":1.5,"robot_width":0.5,"robot_length":0.6,"pallet_width":0.8,"pallet_length":0.75}')
 page.get_by_text('高级算法参数（JSON）').click();algorithm=page.get_by_label('高级算法参数',exact=True);algorithm.fill('{"initial_beam_width":0}')
 page.get_by_label('场景名称').fill('真实验证场景');page.get_by_role('button',name='保存场景').click();page.get_by_text('algorithm limits must be positive integers').wait_for()
 algorithm.fill('{"initial_beam_width":3,"initial_weights":{"outbound":0.5}}');page.get_by_role('button',name='保存场景').click();page.get_by_text('场景已保存。').wait_for()
 saved=page.request.get(base+'/api/scenarios').json()['scenarios'][-1];scenario=page.request.get(base+'/api/scenarios/'+saved['id']).json()['scenario'];assert scenario['algorithms']['initial_beam_width']==3 and scenario['algorithms']['initial_weights']['outbound']==.5
 page.reload(wait_until='networkidle');page.get_by_label('选择场景').select_option(saved['id']);page.get_by_role('button',name='加载场景').click();page.get_by_text('场景已加载。').wait_for()
 assert page.get_by_label('车辆数量').input_value()=='2' and page.get_by_label('任务分配策略').input_value()=='nearest'
 page.get_by_text('高级算法参数（JSON）').click();assert json.loads(page.get_by_label('高级算法参数',exact=True).input_value())['initial_beam_width']==3
 page.get_by_role('button',name='创建运行').click();page.get_by_role('button',name='开始',exact=True).wait_for(timeout=30000)
 page.wait_for_function("() => ![...document.querySelectorAll('button')].find(x=>x.textContent.trim()==='开始')?.disabled",timeout=30000)
 run=page.request.get(base+'/api/live').json()['run'];assert run['scenarioHash']==saved['scenario_hash']
 page.get_by_role('button',name='俯视').click();robot=page.locator('svg [role=button][aria-label^="车辆 "] rect').first
 assert abs(float(robot.get_attribute('width'))-.5)<1e-9 and abs(float(robot.get_attribute('height'))-.6)<1e-9
 cargo=page.locator('svg [role=button][aria-label^="货物 "] rect').first
 assert abs(float(cargo.get_attribute('width'))-.8)<1e-9 and abs(float(cargo.get_attribute('height'))-.75)<1e-9
 page.get_by_role('button',name='三维',exact=True).click();page.locator('.robot-label').first.focus();page.keyboard.press('Enter');page.locator('.detail-content .object-type').filter(has_text='车辆').wait_for()
 page.get_by_label('运行速度').select_option('headless');page.get_by_role('button',name='开始',exact=True).click()
 deadline=time.monotonic()+90
 while time.monotonic()<deadline:
  report=page.request.get(base+f"/api/runs/{run['runId']}/report")
  if report.ok:break
  time.sleep(.2)
 assert report.ok and report.json()['status']['cargo']['completed_outbound']==2;assert not errors,errors
 print('saved scenario restored after reload, real optimized run completed 2/2, same scenario hash; errors',errors);browser.close()
